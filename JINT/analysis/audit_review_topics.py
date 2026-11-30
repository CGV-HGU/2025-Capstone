"""Count recorded topics in the retained sessions discussed in the reviewer response."""

import argparse
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

from bag_sqlite import bag_metadata
from recompute_numeric_supplement import write_rows


SESSIONS = {
    "September hall": "minimal_A_scen1_run[0-9][0-9]",
    "November 27 corridor": "nav_class5_[0-9][0-9]",
    "November 28-29 bridge": "nav_c_bridge_[0-9][0-9]",
    "November 29 hall": "nav_day_light_[0-9][0-9]",
    "November 30 hall": "nav_hallcheck_20261128_[0-9][0-9]",
}
TOPICS = (
    "/camera/image_raw",
    "/scan",
    "/odom",
    "/joint_states",
    "/local_costmap/costmap",
    "/plan",
    "/local_plan",
    "/cmd_vel",
)


def inventory(root):
    for session, pattern in SESSIONS.items():
        for bag in sorted(root.glob(pattern)):
            info = bag_metadata(bag)
            start = info["starting_time"]["nanoseconds_since_epoch"]
            date = datetime.fromtimestamp(start / 1e9, ZoneInfo("Asia/Seoul")).date()
            counts = {
                entry["topic_metadata"]["name"]: entry["message_count"]
                for entry in info["topics_with_message_count"]
            }
            yield {
                "session": session,
                "date_kst": date,
                "bag": bag.name,
                "start_ns": start,
                **{name: counts.get(name, 0) for name in TOPICS},
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags", type=Path, default=Path.home() / "data/bags")
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).parent / "evidence/review_topic_counts.csv"
    )
    args = parser.parse_args()
    write_rows(args.output, list(inventory(args.bags)))
