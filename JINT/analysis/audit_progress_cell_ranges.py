"""Locate previously counted corridor goal-region cells relative to the logged scan origin."""

import argparse
import csv
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

from audit_class5 import GOAL, GOAL_RADIUS
from audit_class5_recovery_costmap import GRID
from audit_near_field_costmap import planar_offset
from bag_sqlite import bag_messages, bag_metadata
from recompute_numeric_supplement import write_rows
from render_pipeline_figure import yaw


EVIDENCE = Path(__file__).resolve().parent / "evidence"


def sample_run(bag, accepted, failures):
    poses, grids, transforms = [], [], {}
    for t, topic, payload in bag_messages(
        bag, bag_metadata(bag), ("/odom", GRID, "/tf", "/tf_static")
    ):
        if topic == "/odom":
            msg = deserialize_message(payload, Odometry)
            if (msg.header.frame_id, msg.child_frame_id) != ("odom", "base_footprint"):
                raise ValueError(f"{bag}: unexpected odometry frames")
            poses.append((t, msg.pose.pose))
        elif topic == GRID:
            grids.append((t, deserialize_message(payload, OccupancyGrid)))
        else:
            for tr in deserialize_message(payload, TFMessage).transforms:
                frames = (tr.header.frame_id, tr.child_frame_id)
                if frames not in {
                    ("map", "odom"),
                    ("base_footprint", "base_link"),
                    ("base_link", "lidar_link"),
                }:
                    continue
                v, q = tr.transform.translation, tr.transform.rotation
                transforms[(*frames, v.x, v.y, v.z, q.x, q.y, q.z, q.w)] = tr
    tf = transforms.values()
    if np.any(planar_offset(tf, "map", "odom")):
        raise ValueError(f"{bag}: map and odom differ")
    offset = planar_offset(tf, "base_footprint", "base_link") + planar_offset(
        tf, "base_link", "lidar_link"
    )
    for event in failures:
        seconds = float(event["failure_from_goal_acceptance_s"])
        anchor = accepted + round(
            seconds * 1e9 + float(event["local_clear_from_failure_ms"] or 0) * 1e6
        )
        for side in ("before", "after"):
            target = anchor + round(float(event[side + "_grid_ms"]) * 1e6)
            tg, grid = min(grids, key=lambda pair: abs(pair[0] - target))
            # Archived event offsets are rounded; require the originally reported snapshot.
            if (
                abs(tg - target) > 10_000
                or grid.header.frame_id != "map"
                or abs(grid.info.origin.orientation.w) != 1
            ):
                raise ValueError(f"{bag}: grid timestamp or frame mismatch")
            tp, pose = min(poses, key=lambda pair: abs(pair[0] - tg))
            theta = yaw(pose.orientation)
            c, s = np.cos(theta), np.sin(theta)
            origin = (
                np.array([pose.position.x, pose.position.y]) + np.array([[c, -s], [s, c]]) @ offset
            )
            info = grid.info
            dx = info.origin.position.x + (np.arange(info.width) + 0.5) * info.resolution
            dy = info.origin.position.y + (np.arange(info.height) + 0.5) * info.resolution
            x, y = np.meshgrid(dx, dy)
            cost = np.array(grid.data).reshape(info.height, info.width)
            mask = (np.hypot(x - GOAL[0], y - GOAL[1]) <= GOAL_RADIUS) & (cost >= 99)
            if mask.sum() != int(event[side + "_cost_99_100"]):
                raise ValueError(f"{bag}: goal cell count differs from original audit")
            dx, dy = x[mask] - origin[0], y[mask] - origin[1]
            r = np.hypot(dx, dy)
            angles = np.arctan2(-s * dx + c * dy, c * dx + s * dy)
            yield dict(
                trial_id=event["trial_id"],
                failure_s=seconds,
                grid=side,
                full_goal_disk=event[side + "_full_disk"],
                cells_99_100=len(r),
                within_2p18_m=int((r < 2.18).sum()),
                within_2p18_and_abs_bearing_le_31p5=int(
                    ((r < 2.18) & (abs(angles) <= np.deg2rad(31.5))).sum()
                ),
                nearest_m=r.min() if r.size else None,
                farthest_m=r.max() if r.size else None,
                odom_minus_grid_ms=(tp - tg) / 1e6,
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path.home() / "data")
    parser.add_argument("--output", type=Path, default=EVIDENCE / "progress_cell_ranges.csv")
    args = parser.parse_args()
    groups = defaultdict(list)
    with (EVIDENCE / "class5_session_2026-11-27_progress.csv").open() as stream:
        for event in csv.DictReader(stream):
            groups[event["trial_id"]].append(event)
    rows = []
    for trial, events in groups.items():
        goal = json.loads((args.data / "trial_outcomes" / (trial + ".json")).read_text())
        rows.extend(
            sample_run(args.data / "bags" / ("nav_" + trial), goal["goal_accepted_time_ns"], events)
        )
    write_rows(args.output, rows)
