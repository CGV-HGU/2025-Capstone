"""Rebuild Palgakjeong evidence from retained November 29 and 30 recordings."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageOps
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from bag_sqlite import bag_metadata, bag_messages
from chair_session_results import PUBLIC, read_runs
from recompute_numeric_supplement import write_rows
from render_archive_figures import METADATA, bag_frame
from static_range_results import summarize

JINT = Path(__file__).resolve().parents[1]
EVIDENCE = JINT / "analysis/evidence"


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def goal_record(bag, result, model):
    goal = json.loads(result.read_text())
    info = bag_metadata(bag)
    start = info["starting_time"]["nanoseconds_since_epoch"]
    accepted, end = goal["goal_accepted_time_ns"], goal["result_or_cancel_time_ns"]
    if not start <= accepted < end <= start + info["duration"]["nanoseconds"]:
        raise ValueError(f"{bag}: goal outside recording")
    if bag.name != "nav_" + goal["trial_id"]:
        raise ValueError(f"{bag}: goal ID mismatch")
    return dict(trial_id=goal["trial_id"], bag_start_ns=start, model_directory=model,
                target_forward_m=goal["goal_rel_x_m"], target_left_m=goal["goal_rel_y_m"],
                deadline_s=goal["timeout_sec"], nav2_status=goal["nav_status"],
                goal_accepted_ns=accepted, terminal_ns=end, goal_interval_s=(end-accepted)/1e9)


def odometry(bag, goal):
    start, end = goal["goal_accepted_ns"], goal["terminal_ns"]
    samples = []
    for stamp, _, payload in bag_messages(bag, bag_metadata(bag), ("/odom",), (start, end + 1)):
        pose = deserialize_message(payload, Odometry).pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        samples.append(((stamp-start)/1e9, pose.position.x, pose.position.y, yaw))
    if len(samples) < 2:
        raise ValueError(f"{bag}: insufficient odometry")
    t, x, y, yaw = np.asarray(samples).T
    # Forward displacement along the initial heading in the odometry frame.
    forward = (x-x[0])*np.cos(yaw[0]) + (y-y[0])*np.sin(yaw[0])
    goal.update(odom_samples=len(t), last_forward_m=round(forward[-1], 5),
                max_odom_step_m=round(np.hypot(np.diff(x), np.diff(y)).max(), 5),
                max_abs_yaw_step_deg=round(np.rad2deg(abs(np.diff(np.unwrap(yaw))).max()), 5))
    return t, forward


def plot(bag, traces, output):
    image, _ = bag_frame(bag, 7)
    photo_path = JINT/"planning/field/photos/2026-11-30_palgakjeong_static_range_setup.jpg"
    with Image.open(photo_path) as raw:
        upright = ImageOps.exif_transpose(raw)
        w, h = upright.size
        # Show the floor tape leading to the chassis wheel, cropping out the observer above.
        setup = upright.crop((int(.10*w), int(.545*h), int(.98*w), int(.94*h)))
        setup.thumbnail((1100, 900))
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "pdf.fonttype": 42})
    fig = plt.figure(figsize=(6.2, 1.90))
    grid = fig.add_gridspec(1, 4, width_ratios=(1, 1, .15, 1.72))
    fig.subplots_adjust(left=.01, right=.985, bottom=.25, top=.86, wspace=.10)
    for axis, frame, title in ((fig.add_subplot(grid[0]), setup, "(a)  Tape setup"),
                               (fig.add_subplot(grid[1]), image, "(b)  Camera view")):
        axis.imshow(frame, aspect="equal")
        axis.axis("off")
        axis.set_title(title, loc="left", fontsize=8)
    ax = fig.add_subplot(grid[3])
    ax.set_title("(c)  Two 10 m goals", loc="left", fontsize=8)
    ax.axhline(10, color=".55", linewidth=.8, linestyle=":")
    for (t, forward), (label, color, style, marker) in zip(traces, [
            ("01  Completed", "#126673", "-", "o"), ("02  Canceled", "#993e25", "--", "s")]):
        ax.plot(t, forward, color=color, lw=1.5, ls=style, label=label)
        ax.plot(t[-1], forward[-1], marker, color=color, ms=4)
    ax.set(xlim=(-2, 135), ylim=(-.4, 11), xticks=[0, 30, 60, 90, 120], yticks=[0, 5, 10],
           xlabel="Time after goal acceptance (s)", ylabel="Forward (m)")
    ax.spines[["top","right"]].set_visible(False)
    ax.legend(loc="lower right", fontsize=7.5, frameon=False)
    fig.savefig(output, metadata=METADATA)
    plt.close(fig)


def range_table(placements):
    lines = [r"\begin{tabular}{@{}rrrrrr@{}}\toprule",
             r"Bearing & Tape & Median & Median $-$ tape & IQR & Valid / total \\",
             r" & (m) & (m) & (cm) & (cm) & \\ \midrule"]
    for row in placements:
        tape = row["tape_distance_m"]
        median = row["median_scan_m"]
        bearing = row["target_bearing_deg"]
        angle = f"{bearing:+d}" if bearing else "0"
        difference_cm = (median - tape) * 100
        iqr_cm = (row["q3_scan_m"] - row["q1_scan_m"]) * 100
        lines.append(f"${angle}^\\circ$ & {tape:.2f} & {median:.3f} & ${difference_cm:+.1f}$ & {iqr_cm:.2f} & "
                     f"{row['valid_scans']}/{row['total_scans']}" + r" \\")
    lines.append(r"\bottomrule\end{tabular}")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path.home()/"data")
    args = parser.parse_args()
    data = args.data
    session = data/"jint/hallcheck_20261128"
    bags = data/"bags"
    static = summarize(session/"static_range.csv", bags)
    field = read_runs(session/"field_log.csv")
    model_audit = read_csv(EVIDENCE/"navigation_2026-11-28_29_model_log_audit.csv")
    goals = []
    for prior in model_audit:
        trial = prior["trial_id"]
        if not trial.startswith("day_light_"):
            continue
        row = goal_record(bags/("nav_"+trial), data/"trial_outcomes"/(trial+".json"), prior["loaded_model_dir"])
        if row["bag_start_ns"] != int(prior["bag_start_ns"]) or row["nav2_status"] != prior["nav2_status"]:
            raise ValueError(f"{trial}: model audit and recording disagree")
        goals.append(row)
    if [r["trial_id"] for r in field] != ["hallcheck_20261128_01", "hallcheck_20261128_02"]:
        raise ValueError("expected the two field starts used in the November 30 case study")
    traces = []
    for r in field:
        trial = r["trial_id"]
        bag = bags/("nav_"+trial)
        if r["configuration_id"] != "original-openvino-cpu-maskstab-off":
            raise ValueError(f"{trial}: verify model before rendering")
        row = goal_record(bag, data/"trial_outcomes"/(trial+".json"), "best_openvino_model")
        if row["nav2_status"] != r["nav2_status"]:
            raise ValueError(f"{trial}: field sheet and goal client disagree")
        traces.append(odometry(bag, row))
        goals.append(row)
    placements = {r["scene_id"]: r for r in read_csv(session/"static_range.csv")}
    photo = bags/placements["hall_range_02"]["bag_id"]
    plot(photo, traces, JINT/"manuscript/figures/lectern_field.pdf")
    (JINT/"manuscript/lectern_range_rows.tex").write_text(range_table(static), encoding="utf-8")
    write_rows(EVIDENCE/"lectern_ranges.csv", static)
    write_rows(EVIDENCE/"lectern_goals.csv", goals)
    write_rows(EVIDENCE/"lectern_field.csv", [{k: r[k] for k in (*PUBLIC, "obstacle_type")} for r in field])


if __name__ == "__main__":
    main()
