"""Rebuild Palgakjeong evidence from retained November 29 and 30 recordings."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageOps

from bag_sqlite import bag_metadata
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


def plot(bag, output):
    image, _ = bag_frame(bag, 7)
    photo_path = JINT/"planning/field/photos/2026-11-30_palgakjeong_static_range_setup.jpg"
    with Image.open(photo_path) as raw:
        upright = ImageOps.exif_transpose(raw)
        w, h = upright.size
        # Show the floor tape leading to the chassis wheel, cropping out the observer above.
        setup = upright.crop((int(.10*w), int(.545*h), int(.98*w), int(.94*h)))
        setup.thumbnail((1100, 900))
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 2, figsize=(6.2, 2.45), constrained_layout=True)
    for axis, frame, title in zip(axes, (setup, image), ("(a)  Tape setup", "(b)  Camera view")):
        axis.imshow(frame, aspect="equal")
        axis.axis("off")
        axis.set_title(title, loc="left", fontsize=9)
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
    baseline_ids = {f"day_light_{i:02d}" for i in range(1, 21)}
    for prior in model_audit:
        trial = prior["trial_id"]
        if trial not in baseline_ids:
            continue
        row = goal_record(bags/("nav_"+trial), data/"trial_outcomes"/(trial+".json"), prior["loaded_model_dir"])
        if row["bag_start_ns"] != int(prior["bag_start_ns"]) or row["nav2_status"] != prior["nav2_status"]:
            raise ValueError(f"{trial}: model audit and recording disagree")
        goals.append(row)
    if [r["trial_id"] for r in field] != ["hallcheck_20261128_01", "hallcheck_20261128_02"]:
        raise ValueError("expected the two field starts used in the November 30 case study")
    if {row["trial_id"] for row in goals} != baseline_ids or len(goals) != 20:
        raise ValueError("expected 20 distinct baseline daylight runs")
    if any(row["model_directory"] != "best_openvino_model" for row in goals):
        raise ValueError("daylight model directory disagrees with the baseline criterion")
    placements = {r["scene_id"]: r for r in read_csv(session/"static_range.csv")}
    photo = bags/placements["hall_range_02"]["bag_id"]
    plot(photo, JINT/"manuscript/figures/lectern_field.pdf")
    (JINT/"manuscript/lectern_range_rows.tex").write_text(range_table(static), encoding="utf-8")
    write_rows(EVIDENCE/"lectern_ranges.csv", static)
    write_rows(EVIDENCE/"lectern_goals.csv", goals)
    write_rows(EVIDENCE/"lectern_field.csv", [{k: r[k] for k in (*PUBLIC, "obstacle_type")} for r in field])


if __name__ == "__main__":
    main()
