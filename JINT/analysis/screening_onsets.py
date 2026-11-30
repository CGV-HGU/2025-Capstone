"""Describe the onset range and immediately adjacent channels in paired moving-clip replays."""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np

from audit_filter_settings import CLIPS, range_gate_episodes, range_gated_replay
from recompute_numeric_supplement import write_rows
from scan_filter_metrics import valid_ranges


MARKING_MAX_M = 5.0


def onset_samples(arrays, episodes):
    if not arrays["acquisition_elapsed_ns"].size:
        return
    raw = arrays["bypass_m"]
    deployed = arrays["enabled_m"]
    screened = range_gated_replay(raw)
    for row in episodes:
        if row["raw_frames"] < 2:
            continue
        start, channel = row["start_frame"], row["channel"]
        deployed_offset = row["deployed_first_frame_offset"]
        screened_offset = row["range_gated_first_frame_offset"]
        if screened_offset is None:
            raise ValueError("Two consecutive in-range inputs must confirm a screened track")
        if deployed_offset is None:
            group = "screened_only"
        elif screened_offset > deployed_offset:
            group = "delayed"
        elif screened_offset < deployed_offset:
            group = "advanced"
        else:
            group = "unchanged"

        adjacent = [i for i in (channel - 1, channel + 1) if 0 <= i < raw.shape[1]]
        neighbors = screened[start, adjacent]
        valid = neighbors[valid_ranges(neighbors)]
        yield {
            **row, "group": group, "raw_onset_m": float(raw[start, channel]),
            "previous_raw_m": float(raw[start - 1, channel]),
            "previous_deployed_m": float(deployed[start - 1, channel]),
            "neighbor_screened_min_valid_m": float(valid.min()) if valid.size else None,
        }


def write_onset_tables(samples, directory):
    groups = defaultdict(list)
    for row in samples:
        groups[row["clip"], row["group"]].append(row)
    summary = []
    for (clip, group), rows in sorted(groups.items()):
        ranges = np.array([row["raw_onset_m"] for row in rows])
        neighbor = np.array([row["neighbor_screened_min_valid_m"] for row in rows], dtype=float)
        near = ranges <= MARKING_MAX_M
        q1, median, q3 = np.percentile(ranges, (25, 50, 75))
        summary.append({
            "clip": clip, "group": group, "episodes": len(rows),
            "raw_le5": int(near.sum()), "raw_gt5": int((~near).sum()),
            "raw_q1_m": q1, "raw_median_m": median, "raw_q3_m": q3,
            "neighbor_valid": int(np.isfinite(neighbor).sum()),
            "neighbor_le5": int((neighbor <= MARKING_MAX_M).sum()),
            "raw_le5_neighbor_valid": int(np.isfinite(neighbor[near]).sum()),
            "raw_le5_neighbor_le5": int((neighbor[near] <= MARKING_MAX_M).sum()),
        })
    write_rows(directory / "filter_onset_samples.csv", samples)
    write_rows(directory / "filter_onset_summary.csv", summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, default=Path(__file__).resolve().parent,
                        help="extracted Online Resource 2 directory")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    samples = []
    for clip in CLIPS:
        with np.load(args.inputs / (clip + ".npz"), allow_pickle=False) as data:
            samples.extend(onset_samples(data, range_gate_episodes(clip, data)))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_onset_tables(samples, args.output_dir)
