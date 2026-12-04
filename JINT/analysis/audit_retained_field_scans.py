#!/usr/bin/env python3
"""Audit scan range distributions, TF identity, zero-command drift, and bridge contact forensics across the 57 selected field bags."""

import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np

from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from bag_sqlite import bag_messages, bag_metadata


COHORTS = {
    **{f"nav_class5_{n:02d}": "corridor_2026_11_27" for n in
       (1, 2, 3, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20)},
    **{f"nav_c_bridge_{n:02d}": "bridge_2026_11_28_29" for n in range(1, 21)},
    **{f"nav_day_light_{n:02d}": "hall_2026_11_29" for n in range(1, 21)},
}
OUTCOME_DIR = Path.home() / "data/trial_outcomes"
ROOT = Path(__file__).resolve().parent
MODEL_DIR = ROOT.parents[1] / "src/freespace_detection/scripts"


def cohort_of(bag_name):
    return COHORTS.get(bag_name)


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def summarize_bag(bag_path):
    info = bag_metadata(bag_path)
    scans = []
    cmds = []
    odoms = []
    tf_total = 0
    tf_nonidentity = 0

    for ts, topic, payload in bag_messages(bag_path, info, ("/scan", "/cmd_vel", "/odom", "/tf")):
        if topic == "/scan":
            msg = deserialize_message(payload, LaserScan)
            arr = np.asarray(msg.ranges, dtype=np.float32)
            scans.append((arr, float(msg.range_min), float(msg.range_max)))
        elif topic == "/cmd_vel":
            msg = deserialize_message(payload, Twist)
            cmds.append((ts, float(msg.linear.x), float(msg.angular.z)))
        elif topic == "/odom":
            msg = deserialize_message(payload, Odometry)
            p = msg.pose.pose.position
            y = yaw_from_quat(msg.pose.pose.orientation)
            odoms.append((ts, float(p.x), float(p.y), float(y)))
        elif topic == "/tf":
            for entry in deserialize_message(payload, TFMessage).transforms:
                if entry.header.frame_id == "map" and entry.child_frame_id == "odom":
                    tf_total += 1
                    tr = entry.transform
                    t = tr.translation
                    r = tr.rotation
                    if (t.x, t.y, t.z, r.x, r.y, r.z, abs(r.w)) != (0, 0, 0, 0, 0, 0, 1):
                        tf_nonidentity += 1

    frames_gt_10m = 0
    finite_returns = 0
    le_5m = 0
    gt5_le10m = 0
    gt_10m = 0
    min_finite = math.inf
    max_finite = -math.inf
    rmins = set()
    rmaxs = set()

    for arr, rmin, rmax in scans:
        rmins.add(round(rmin, 4))
        rmaxs.add(round(rmax, 4))
        fin = arr[np.isfinite(arr)]
        if fin.size == 0:
            continue
        finite_returns += int(fin.size)
        fmin = float(fin.min())
        fmax = float(fin.max())
        if fmin < min_finite:
            min_finite = fmin
        if fmax > max_finite:
            max_finite = fmax
        n_gt10 = int((fin > 10.0).sum())
        if n_gt10 > 0:
            frames_gt_10m += 1
        le_5m += int((fin <= 5.0).sum())
        gt5_le10m += int(((fin > 5.0) & (fin <= 10.0)).sum())
        gt_10m += n_gt10

    zero_runs = []
    cur = []
    for ts, vx, wz in cmds:
        if abs(vx) < 0.005 and abs(wz) < 0.005:
            cur.append(ts)
        else:
            if cur and (cur[-1] - cur[0]) >= 1_000_000_000:
                zero_runs.append((cur[0], cur[-1]))
            cur = []
    if cur and (cur[-1] - cur[0]) >= 1_000_000_000:
        zero_runs.append((cur[0], cur[-1]))

    odom_ts = np.array([o[0] for o in odoms], dtype=np.int64)
    odom_xy = np.array([[o[1], o[2]] for o in odoms], dtype=np.float64)
    odom_yaws = np.unwrap([o[3] for o in odoms]) if odoms else np.array([])
    displacements = []
    yaw_spans = []
    drift_events = 0
    for t0, t1 in zero_runs:
        if odom_ts.size < 2:
            continue
        mask = (odom_ts >= t0) & (odom_ts <= t1)
        if mask.sum() >= 2:
            disp = float(np.max(np.linalg.norm(odom_xy[mask] - odom_xy[mask][0], axis=1)))
            yaw_deg = float(np.degrees(np.max(odom_yaws[mask]) - np.min(odom_yaws[mask])))
            displacements.append(disp)
            yaw_spans.append(yaw_deg)
            if disp >= 0.05 or yaw_deg >= 3.0:
                drift_events += 1

    return {
        "cohort": cohort_of(bag_path.name),
        "bag_id": bag_path.name,
        "scan_frames": len(scans),
        "frames_gt_10m": frames_gt_10m,
        "finite_returns": finite_returns,
        "in_marking_band_le_5m": le_5m,
        "over_5_to_10m": gt5_le10m,
        "over_10m": gt_10m,
        "min_finite_m": f"{min_finite:.6f}" if math.isfinite(min_finite) else "",
        "max_finite_m": f"{max_finite:.6f}" if math.isfinite(max_finite) else "",
        "range_min_m": ";".join(str(v) for v in sorted(rmins)),
        "range_max_m": ";".join(str(v) for v in sorted(rmaxs)),
        "map_to_odom_transforms": tf_total,
        "nonidentity_tf_count": tf_nonidentity,
        "zero_cmd_ge1s_runs": len(zero_runs),
        "zero_cmd_ge1s_drift_events": drift_events,
        "zero_cmd_evaluable_intervals": len(displacements),
        "zero_cmd_max_displacement_m": f"{max(displacements):.8f}" if displacements else "",
        "zero_cmd_max_yaw_span_deg": f"{max(yaw_spans):.8f}" if yaw_spans else "",
    }


def bridge_contact_row(trial_id, bag_path, d_lut2d, col2ch):
    outcome = json.loads((OUTCOME_DIR / f"{trial_id}.json").read_text(encoding="utf-8"))
    end_ns = outcome["result_or_cancel_time_ns"]
    start_ns = outcome["goal_accepted_time_ns"]
    info = bag_metadata(bag_path)
    window = (end_ns - 10_500_000_000, end_ns + 500_000_000)

    scans, odoms, grids = [], [], []
    for ts, topic, payload in bag_messages(
        bag_path, info, ("/scan", "/odom", "/local_costmap/costmap"), window=window
    ):
        dt = (ts - end_ns) / 1e9
        if topic == "/scan":
            msg = deserialize_message(payload, LaserScan)
            arr = np.asarray(msg.ranges, dtype=np.float32)
            scans.append((dt, arr))
        elif topic == "/odom":
            msg = deserialize_message(payload, Odometry)
            p = msg.pose.pose.position
            odoms.append((dt, float(p.x), float(p.y)))
        elif topic == "/local_costmap/costmap":
            msg = deserialize_message(payload, OccupancyGrid)
            data = np.asarray(msg.data, dtype=np.int16)
            grids.append((dt, int((data == 99).sum()), int((data == 100).sum())))

    # Last 8 s pre-cancellation scan statistics across the 127 active camera bins (channels 7..133)
    scans_8s = [(dt, arr[7:134]) for dt, arr in scans if -8.0 <= dt <= 0.0]
    gt10_counts = [int((np.isfinite(sub) & (sub > 10.0)).sum()) for _, sub in scans_8s]
    scans_with_gt10 = sum(c > 0 for c in gt10_counts)

    # Check direct >10m to <=5m transitions per channel in the pre-cancellation 10 s
    scans_10s = [(dt, arr[7:134]) for dt, arr in scans if -10.0 <= dt <= 0.0]
    transitions = 0
    for (_, prev_sub), (_, curr_sub) in zip(scans_10s, scans_10s[1:]):
        both = np.isfinite(prev_sub) & np.isfinite(curr_sub)
        transitions += int((both & (prev_sub > 10.0) & (curr_sub <= 5.0)).sum())

    if trial_id == "c_bridge_04":
        win_start, win_end = -4.51, -0.01
    else:
        win_start, win_end = -3.37, -0.07

    win_odom = [(dt, x, y) for dt, x, y in odoms if win_start - 0.03 <= dt <= win_end + 0.03]
    dx_forward = win_odom[-1][1] - win_odom[0][1]
    disp_euclid = math.hypot(win_odom[-1][1] - win_odom[0][1], win_odom[-1][2] - win_odom[0][2])

    min_vals = []
    active_chs = set()
    for dt, arr in scans:
        if win_start - 0.05 <= dt <= win_end + 0.05:
            sub = arr[7:134]
            m = np.isfinite(sub) & (sub <= 5.0)
            if m.any():
                idx = int(np.flatnonzero(m)[np.argmin(sub[m])])
                min_vals.append(float(sub[idx]))
                if trial_id == "c_bridge_19":
                    active_chs.add(7 + idx)

    if active_chs:
        lut_vals = []
        for ch in sorted(active_chs):
            cols = np.flatnonzero(col2ch == ch)
            if cols.size:
                lut_vals.extend(d_lut2d[255, cols].tolist())
        lut_min = f"{min(lut_vals):.4f}"
        lut_max = f"{max(lut_vals):.4f}"
        ch_span = f"ch{min(active_chs)}..ch{max(active_chs)}"
    else:
        lut_min = lut_max = ""
        ch_span = "ch119"

    last_pre_grid = max((g for g in grids if g[0] <= 0.0), key=lambda g: g[0])

    return {
        "trial_id": trial_id,
        "bag_id": bag_path.name,
        "goal_duration_s": f"{(end_ns - start_ns) / 1e9:.3f}",
        "scans_last_8s": len(scans_8s),
        "scans_with_gt10m_last_8s": scans_with_gt10,
        "max_gt10m_channels_last_8s": max(gt10_counts, default=0),
        "prev_gt10_to_le5_transitions_last_10s": transitions,
        "final_window_start_rel_s": f"{win_start:.2f}",
        "final_window_end_rel_s": f"{win_end:.2f}",
        "final_window_odom_dx_m": f"{dx_forward:.3f}",
        "final_window_odom_euclid_m": f"{disp_euclid:.3f}",
        "final_window_min5_min_m": f"{min(min_vals):.3f}" if min_vals else "",
        "final_window_min5_max_m": f"{max(min_vals):.3f}" if min_vals else "",
        "final_window_active_channels": ch_span,
        "lut_bottom_row_min_m": lut_min,
        "lut_bottom_row_max_m": lut_max,
        "last_costmap_dt_s": f"{last_pre_grid[0]:.3f}",
        "last_costmap_inscribed_cells": last_pre_grid[1],
        "last_costmap_lethal_cells": last_pre_grid[2],
    }


def write_csv(path, rows):
    columns = list(rows[0].keys())
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags", type=Path, default=Path.home() / "data/bags")
    parser.add_argument("--ranges-output", type=Path,
                        default=ROOT / "evidence/retained_field_scan_ranges.csv")
    parser.add_argument("--forensics-output", type=Path,
                        default=ROOT / "evidence/bridge_failure_forensics.csv")
    parser.add_argument("--forensics-only", action="store_true",
                        help="regenerate only bridge_failure_forensics.csv without rescanning all 57 bags")
    args = parser.parse_args()

    if not args.forensics_only:
        bag_dirs = [args.bags / name for name in sorted(COHORTS)]
        rows = [summarize_bag(d) for d in bag_dirs]
        write_csv(args.ranges_output, rows)
        print(f"Wrote {len(rows)} rows to {args.ranges_output}")

    d_lut2d = np.load(MODEL_DIR / "distance_lut_2d.npy")
    col2ch = np.load(MODEL_DIR / "col_to_ch_lut.npy")
    forensics = [
        bridge_contact_row("c_bridge_04", args.bags / "nav_c_bridge_04", d_lut2d, col2ch),
        bridge_contact_row("c_bridge_19", args.bags / "nav_c_bridge_19", d_lut2d, col2ch),
    ]
    write_csv(args.forensics_output, forensics)
    print(f"Wrote {len(forensics)} rows to {args.forensics_output}")


if __name__ == "__main__":
    main()
