#!/usr/bin/env python3
"""Lock deployed files by SHA-256 and record one planned trial without sending robot commands."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import sys

import yaml


REQUIRED = ("/camera/image_raw", "/scan", "/cmd_vel", "/odom", "/joint_states",
            "/tf", "/tf_static", "/local_costmap/costmap")
EXTRA = ("/camera/camera_info", "/plan", "/local_plan", "/local_costmap/costmap_updates",
         "/navigate_to_pose/_action/status", "/navigate_to_pose/_action/feedback",
         "/parameter_events", "/rosout")


def fingerprint(path):
    with Path(path).open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        return digest.hexdigest()


def write_json(path, obj, mode="w"):
    with path.open(mode) as stream:
        json.dump(obj, stream, indent=2, sort_keys=True)
        stream.write("\n")


def capture(*args):
    return subprocess.check_output(["ros2", *args], text=True, timeout=20)


def lock(args):
    common = {str(p.absolute()): fingerprint(p) for p in args.common}
    arm_hashes = {k: fingerprint(v) for k, v in (("A", args.reference_a), ("B", args.reference_b))}
    if arm_hashes["A"] == arm_hashes["B"]:
        raise ValueError("A and B reference files must encode different filter settings.")
    if any(Path(p).resolve() == args.active_file.resolve() for p in common):
        raise ValueError("The changing arm file must be separate from the common files.")
    write_json(args.lock, dict(common=common, active_file=str(args.active_file.absolute()),
                               arm_hashes=arm_hashes), "x")


def verify_files(manifest, arm):
    for path, expected in {**manifest["common"], manifest["active_file"]: manifest["arm_hashes"][arm]}.items():
        if fingerprint(path) != expected:
            raise ValueError(f"SHA-256 mismatch for {path} (expected arm {arm})")


def audit_bag(bag):
    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {t["topic_metadata"]["name"]: t["message_count"] for t in info["topics_with_message_count"]}
    return {topic: counts.get(topic, 0) for topic in REQUIRED + EXTRA}


def record(args):
    with args.sheet.open() as stream:
        runs = [row for row in csv.DictReader(stream) if row["trial_id"] == args.trial]
    if len(runs) != 1 or Path(args.trial).name != args.trial or args.trial in {".", ".."}:
        raise ValueError("Expected one trial ID in the field sheet")
    arm = runs[0]["planned_arm"]
    manifest = json.loads(args.lock.read_text())
    verify_files(manifest, arm)
    if args.command == "check":
        print(f"{args.trial}: arm {arm} files match lock"); return

    topics = capture("topic", "list").splitlines()
    missing = set(REQUIRED) - set(topics)
    if missing:
        raise ValueError("Topics missing from ROS graph: " + ", ".join(sorted(missing)))
    for topic in REQUIRED:
        info = capture("topic", "info", topic)
        count = next((int(line.split(":", 1)[1]) for line in info.splitlines()
                      if line.startswith("Publisher count:")), 0)
        if count < 1 or (topic == "/scan" and count != 1):
            raise ValueError(f"Unexpected publisher count {count} for {topic}")
    params = {}
    for node in ("/floor_detector_node", "/controller_server", "/local_costmap/local_costmap",
                 "/planner_server"):
        params[node] = yaml.safe_load(capture("param", "dump", node))[node]["ros__parameters"]
    if any(v.get("use_sim_time") for v in params.values()):
        raise ValueError("Field protocol uses wall time; use_sim_time is active")
    if args.arm_param:
        actual = params["/floor_detector_node"].get(args.arm_param)
        if not isinstance(actual, bool) or actual != (arm == "B"):
            raise ValueError(f"Detector readback disagrees with arm {arm}: {args.arm_param}={actual}")

    args.output.mkdir(parents=True, exist_ok=True)
    out = args.output / args.trial
    out.mkdir(exist_ok=False)
    write_json(out / "setup.json", dict(trial=args.trial, arm=arm, verified_files=manifest,
               utc=datetime.now(timezone.utc).isoformat(), ros_parameters=params,
               arm_readback=args.arm_param or None))
    bag = out / "bag"
    proc = subprocess.Popen(["ros2", "bag", "record", "--include-hidden-topics",
                             "-o", str(bag), "--compression-mode", "file",
                             "--compression-format", "zstd", *REQUIRED, *EXTRA],
                            start_new_session=True)
    def stop(signum, frame):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        code = proc.wait()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    print(f"{args.trial} (arm {arm}): {bag}", flush=True)
    counts = audit_bag(bag)
    write_json(out / "message_counts.json", counts)
    verify_files(manifest, arm)
    empty = [topic for topic in REQUIRED if not counts[topic]]
    if empty or code not in (0, 130, -signal.SIGINT):
        raise ValueError(f"Recording incomplete: recorder={code}, empty topics={empty}; keep the attempt")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    p = commands.add_parser("lock", help="freeze common files and both reference arm digests once")
    p.add_argument("--lock", type=Path, required=True)
    p.add_argument("--common", type=Path, nargs="+", required=True)
    for name in ("active-file", "reference-a", "reference-b"):
        p.add_argument("--" + name, type=Path, required=True)
    for name in ("check", "record"):
        p = commands.add_parser(name)
        p.add_argument("trial")
        p.add_argument("--sheet", type=Path, default=Path(__file__).with_name("field_log.csv"))
        p.add_argument("--lock", type=Path, required=True)
        if name == "record":
            p.add_argument("--output", type=Path, required=True)
            p.add_argument("--arm-param", help="boolean detector startup setting to cross-check when exposed")
    args = parser.parse_args()
    if args.command == "lock":
        lock(args)
    else:
        record(args)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.SubprocessError, yaml.YAMLError) as error:
        sys.exit(str(error))
