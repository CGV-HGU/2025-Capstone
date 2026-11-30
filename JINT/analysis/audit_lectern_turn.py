"""Sample both steering directions in the November 30 lectern run, using recorder time."""

import argparse
from bisect import bisect_left
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from bag_sqlite import bag_metadata, open_databases
from recompute_numeric_supplement import write_rows
from scan_recorder_timing import header_timestamp


TRIAL = "hallcheck_20261128_02"
KINDS = {
    "/cmd_vel": Twist,
    "/odom": Odometry,
    "/scan": LaserScan,
    "/local_costmap/costmap": OccupancyGrid,
    "/local_plan": RosPath,
    "/plan": RosPath,
}


def sustained_start(commands, sign):
    """First half-second of forward turning, with no command gap over 150 ms."""
    start = previous = None
    for t, command in commands:
        if command.linear.x <= 0.02 or sign * command.angular.z < 0.10:
            start = None
        else:
            if start is None or t - previous > 150_000_000:
                start = t
            if t - start >= 500_000_000:
                return start
        previous = t
    raise ValueError("no qualifying command sequence")


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def analyze(db, goal):
    begin, end = goal["goal_accepted_time_ns"], goal["result_or_cancel_time_ns"]
    topics = dict(db.execute("SELECT name,id FROM topics"))
    query = (
        "SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<=? "
        "ORDER BY timestamp"
    )
    series = {}
    for name, kind in KINDS.items():
        series[name] = [
            (t, deserialize_message(data, kind))
            for t, data in db.execute(query, (topics[name], begin, end))
        ]
    image_query = query.replace("timestamp,data", "timestamp,substr(data,1,12)")
    series["/camera/image_raw"] = [
        (t, header_timestamp(data))
        for t, data in db.execute(image_query, (topics["/camera/image_raw"], begin, end))
    ]
    stamps = {name: [t for t, _ in seq] for name, seq in series.items()}
    # Grid sectors below use map as the odometry frame. Verify the recorded transform.
    transforms = set()
    for _, data in db.execute(query, (topics["/tf"], begin, end)):
        for tr in deserialize_message(data, TFMessage).transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                p, q = tr.transform.translation, tr.transform.rotation
                transforms.add((p.x, p.y, p.z, q.x, q.y, q.z, abs(q.w)))
    if transforms != {(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)}:
        raise ValueError("map and odom are not coincident")

    def nearest(name, t):
        times = stamps[name]
        i = bisect_left(times, t)
        j = min(range(max(0, i - 1), min(i + 1, len(times))), key=lambda k: abs(times[k] - t))
        return series[name][j]

    rows = []
    for label, sign in (("left", 1), ("right", -1)):
        t = sustained_start(series["/cmd_vel"], sign)
        _, command = nearest("/cmd_vel", t)
        ts, scan = nearest("/scan", t)
        ti, image_stamp = nearest("/camera/image_raw", t)
        tg, grid = nearest("/local_costmap/costmap", t)
        to, odom = nearest("/odom", tg)
        if (grid.header.frame_id, odom.header.frame_id, odom.child_frame_id) != (
            "map",
            "odom",
            "base_footprint",
        ):
            raise ValueError("unexpected costmap or odometry frame")
        info = grid.info
        if abs(info.origin.orientation.w) != 1 or scan.header.frame_id != "lidar_link":
            raise ValueError("unexpected grid orientation or scan frame")
        pose = odom.pose.pose
        theta = yaw(pose.orientation)
        # Count cells in equal-size nominal wedges relative to the odometry child frame.
        dx = (
            info.origin.position.x
            + (np.arange(info.width) + 0.5) * info.resolution
            - pose.position.x
        )
        dy = (
            info.origin.position.y
            + (np.arange(info.height)[:, None] + 0.5) * info.resolution
            - pose.position.y
        )
        heading = np.arctan2(
            -math.sin(theta) * dx + math.cos(theta) * dy,
            math.cos(theta) * dx + math.sin(theta) * dy,
        )
        distance = np.hypot(dx, dy)
        costs = np.asarray(grid.data).reshape(info.height, info.width)
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        row = dict(
            turn=label,
            seconds_after_accept=(t - begin) / 1e9,
            cmd_v=command.linear.x,
            cmd_w=command.angular.z,
            scan_skew_ms=(ts - t) / 1e6,
            grid_skew_ms=(tg - t) / 1e6,
            odom_to_grid_ms=(to - tg) / 1e6,
            rgb_skew_ms=(ti - t) / 1e6,
            rgb_stamp_ns=image_stamp,
        )
        for side, sgn in (("left", 1), ("right", -1)):
            sector = (
                (sgn * heading > 0)
                & (sgn * heading <= math.radians(35))
                & (distance >= 0.5)
                & (distance <= 2.5)
            )
            selected = costs[sector]
            row[side + "_cells"] = selected.size
            row[side + "_max_cost"] = int(selected.max())
            row[side + "_positive_cost"] = int((selected > 0).sum())
            row[side + "_cost99plus"] = int((selected >= 99).sum())
            row[side + "_unknown"] = int((selected < 0).sum())
            visible = ranges[
                (sgn * angles > 1e-6)
                & (sgn * angles <= math.radians(35) + 1e-6)
                & np.isfinite(ranges)
                & (ranges >= scan.range_min)
                & (ranges <= scan.range_max)
            ]
            row[side + "_nearest_scan_m"] = float(visible.min()) if visible.size else None
        for name in ("/local_plan", "/plan"):
            tp, plan = nearest(name, t)
            row[name[1:] + "_skew_ms"] = (tp - t) / 1e6
            row[name[1:] + "_poses"] = len(plan.poses)
        rows.append(row)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path.home() / "data")
    parser.add_argument(
        "--database", type=Path, help="optional unpacked SQLite file from this recording"
    )
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).parent / "evidence/lectern_turn_samples.csv"
    )
    args = parser.parse_args()
    goal = json.loads((args.data / "trial_outcomes" / (TRIAL + ".json")).read_text())
    bag = args.data / "bags" / ("nav_" + TRIAL)
    meta = bag_metadata(bag)
    if len(meta["relative_file_paths"]) != 1:
        parser.error("expected the original single-file hall recording")
    if args.database:
        with closing(
            sqlite3.connect(args.database.resolve().as_uri() + "?mode=ro", uri=True)
        ) as db:
            rows = analyze(db, goal)
    else:
        with closing(open_databases(bag, meta)) as sources:
            rows = analyze(next(sources), goal)
    write_rows(args.output, rows)
