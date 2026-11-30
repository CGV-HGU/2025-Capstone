"""Compare first same-channel output in the reference marking range on two moving replays.

Run from a directory containing the extracted Online Resource 2 scripts and arrays.
"""
import argparse
import csv
from pathlib import Path

import numpy as np

from audit_filter_settings import WARMUP, complete_episodes, range_gated_replay
from scan_filter_metrics import valid_ranges
from screening_onsets import MARKING_MAX_M


def near(ranges):
    return valid_ranges(ranges) & (ranges <= MARKING_MAX_M)


def episodes(clip, arrays):
    raw = arrays["bypass_m"]
    stamps = arrays["acquisition_elapsed_ns"][WARMUP:]
    deployed = near(arrays["enabled_m"][WARMUP:])
    screened = near(range_gated_replay(raw)[WARMUP:])
    for channel, start, stop in complete_episodes(near(raw[WARMUP:])):
        def first_ms(output):
            offsets = np.flatnonzero(output[start:stop, channel])
            if offsets.size:
                return (int(stamps[start + offsets[0]]) - int(stamps[start])) / 1e6
            return None

        yield dict(clip=clip, channel=channel, start_frame=start + WARMUP,
                   frames=stop - start, deployed_ms=first_ms(deployed),
                   screened_ms=first_ms(screened))


def summarize(clip, duration, rows):
    result = dict(clip=clip, duration=duration, episodes=len(rows), both=0,
                  deployed_only=0, screened_only=0, neither=0,
                  screened_earlier=0, same=0, screened_later=0)
    differences = []
    for row in rows:
        a, b = row["deployed_ms"], row["screened_ms"]
        if a is None or b is None:
            group = "neither" if a is None and b is None else (
                "screened_only" if a is None else "deployed_only")
            result[group] += 1
        else:
            result["both"] += 1
            differences.append(b - a)
            result["screened_earlier" if b < a else "screened_later" if b > a else "same"] += 1
    for label, q in (("q1", 25), ("median", 50), ("q3", 75)):
        result[f"paired_B_minus_A_ms_{label}"] = (
            round(float(np.percentile(differences, q)), 3) if differences else None)
    return result


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    samples, summaries = [], []
    for clip in ("bridge_pilot_1", "bridge_pilot_2"):
        with np.load(args.inputs / (clip + ".npz"), allow_pickle=False) as arrays:
            rows = list(episodes(clip, arrays))
        samples.extend(rows)
        for duration, group in (("one", [r for r in rows if r["frames"] == 1]),
                                ("two_or_more", [r for r in rows if r["frames"] >= 2])):
            summaries.append(summarize(clip, duration, group))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(args.output_dir / "marking_range_episodes.csv", samples)
    write_csv(args.output_dir / "marking_range_summary.csv", summaries)
