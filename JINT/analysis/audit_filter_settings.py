"""Compare confirmation and smoothing settings on the identical archived range inputs."""

import argparse
from contextlib import ExitStack
from io import BytesIO
from itertools import product
from pathlib import Path
from zipfile import Path as ZipPath, ZipFile

import numpy as np

from recompute_numeric_supplement import write_rows
from replay_scan_filter import ReplayScan
from scan_filter_metrics import onset_timing, valid_ranges


EVIDENCE = Path(__file__).resolve().parent / "evidence"
CLIPS = ("bridge_precheck", "reflective_hall", "bridge_pilot_1", "bridge_pilot_2")
SETTINGS = tuple(product((1, 2, 3), (0.3, 0.6, 0.8, 1.0)))
WARMUP = 30


def complete_episodes(raw_valid):
    """Yield single-channel in-range runs with both boundaries observed."""
    for channel, sequence in enumerate(raw_valid.T):
        edges = np.diff(sequence.astype(int), prepend=0, append=0)
        for start, stop in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1), strict=True):
            if start > 0 and stop < len(raw_valid):
                yield channel, start, stop


def compare_clip(clip, arrays):
    inputs = arrays["bypass_m"]
    outputs = {}
    for n, alpha in SETTINGS:
        replay = ReplayScan()
        replay.obs_persist_frames = n
        replay.alpha = alpha
        outputs[n, alpha] = np.stack([replay.apply_temporal_filter(frame) for frame in inputs])[
            WARMUP:
        ]
    # The archived arrays omit the original initialization. Check convergence on the scored segment.
    if not np.allclose(outputs[2, 0.6], arrays["enabled_m"][WARMUP:], atol=1e-5, rtol=0):
        raise ValueError(f"{clip}: deployed filter failed to reproduce the scored segment")

    raw = inputs[WARMUP:]
    raw_valid = valid_ranges(raw)
    stamps = arrays["acquisition_elapsed_ns"][WARMUP:]
    common = raw_valid.copy()
    for output in outputs.values():
        common &= valid_ranges(output)
    steps = common[1:] & common[:-1]
    if not steps.any():
        raise ValueError(f"{clip}: no common valid frame pairs")

    # Use the same fully observed raw in-range episodes for every setting.
    # Boundaries cut by the scoring window are excluded; one channel is one observation.
    episodes = list(complete_episodes(raw_valid)) if stamps.size else []

    rows = []
    for (n, alpha), filtered in outputs.items():
        valid = valid_ranges(filtered)
        delta = np.abs(filtered[1:][steps] - filtered[:-1][steps])
        row = dict(
            clip=clip,
            confirm_frames=n,
            alpha=alpha,
            clear_frames=2,
            scored_frames=len(raw),
            common_step_pairs=int(steps.sum()),
            mean_abs_step_cm=float(delta.mean(dtype=np.float64) * 100),
            complete_raw_episodes=None,
            never_valid=None,
            in_range_at_onset=None,
            first_in_range_p95_ms=None,
            withheld=None,
            lost_before_confirmation=None,
            confirmed_median_ms=None,
            confirmed_p95_ms=None,
            nondominated=None,
        )
        if stamps.size:
            delays = []
            for ch, start, stop in episodes:
                matches = np.flatnonzero(valid[start:stop, ch])
                if matches.size:
                    delays.append((stamps[start + matches[0]] - stamps[start]) / 1e6)
            timing = onset_timing(raw, filtered, stamps)
            row.update(
                complete_raw_episodes=len(episodes),
                never_valid=len(episodes) - len(delays),
                in_range_at_onset=delays.count(0),
                first_in_range_p95_ms=np.percentile(delays, 95),
                withheld=timing["withheld_onsets"],
                lost_before_confirmation=timing["raw_episode_ended_unconfirmed"],
                confirmed_median_ms=timing["episode_confirmation_median_ms"],
                confirmed_p95_ms=timing["episode_confirmation_p95_ms"],
            )
        rows.append(row)
    if stamps.size:
        # Descriptive per-clip front; delay is conditional on an in-range output.
        objectives = ("mean_abs_step_cm", "never_valid", "first_in_range_p95_ms")
        values = np.array([[r[k] for k in objectives] for r in rows])
        for row, v in zip(rows, values):
            dominated = np.all(values <= v, axis=1) & np.any(values < v, axis=1)
            row["nondominated"] = int(not dominated.any())
    return rows


def range_gated_replay(inputs):
    """Treat out-of-range inputs as missing; retain the deployed EMA and clearing rule."""
    replay = ReplayScan()
    gated = np.where(valid_ranges(inputs), inputs, np.inf)
    return np.stack([replay.apply_temporal_filter(frame) for frame in gated])


def range_gate_episodes(clip, arrays):
    """Pair the first in-range output under each rule on the identical raw episode."""
    if not arrays["acquisition_elapsed_ns"].size:
        return
    raw = arrays["bypass_m"]
    deployed = valid_ranges(arrays["enabled_m"][WARMUP:])
    gated = valid_ranges(range_gated_replay(raw)[WARMUP:])
    for channel, start, stop in complete_episodes(valid_ranges(raw[WARMUP:])):
        row = dict(clip=clip, channel=channel, start_frame=WARMUP + start,
                   raw_frames=stop - start)
        for name, output in (("deployed", deployed), ("range_gated", gated)):
            valid = np.flatnonzero(output[start:stop, channel])
            row[name + "_first_frame_offset"] = int(valid[0]) if valid.size else None
        yield row


def delayed_example(arrays):
    """Fig. 9(a): compare recorded and range-gated channel output."""
    raw = arrays["bypass_m"]
    archived = arrays["enabled_m"]
    stamps = arrays["acquisition_elapsed_ns"]
    onset, ch = 205, 28  # Indices in the distributed arrays, before ROS channel reversal.
    filtered = ReplayScan()
    bottom_row_min = filtered.distance_lut[-1, filtered.col_to_ch_lut == ch].min()
    bearing = (len(filtered.filtered_dist) // 2 - ch) * 0.5
    gated = range_gated_replay(raw[: onset + 9])
    rows = []
    for i in range(onset - 2, len(gated)):
        region = archived[i, ch - 5 : ch + 6]
        nearby_channels = ch - 5 + np.flatnonzero((region >= 0.1) & (region <= 5))
        rows.append(
            dict(
                frame=i,
                channel=ch,
                ms_from_onset=(stamps[i] - stamps[onset]) / 1e6,
                nominal_ros_bearing_deg=bearing,
                bottom_row_min_m=bottom_row_min,
                bypass_m=raw[i, ch],
                deployed_m=archived[i, ch],
                range_gated_before_filter_m=gated[i, ch],
                deployed_bins_within_5m_in_11_bins=len(nearby_channels),
                nearby_channel_indices=" ".join(str(j) for j in nearby_channels),
            )
        )
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supplement", type=Path, default=EVIDENCE / "ESM_2.zip",
                        help="Online Resource 2 ZIP or its extracted directory")
    parser.add_argument("--output", type=Path, default=EVIDENCE / "filter_setting_sensitivity.csv")
    parser.add_argument("--example", type=Path, default=EVIDENCE / "filter_case_trace.csv")
    parser.add_argument("--episodes", type=Path, help="write paired moving-clip range-screening outcomes")
    args = parser.parse_args()
    rows = []
    episodes = []
    with ExitStack() as stack:
        inputs = args.supplement
        if not inputs.is_dir():
            inputs = ZipPath(stack.enter_context(ZipFile(inputs)))
        for clip in CLIPS:
            with np.load(BytesIO((inputs / (clip + ".npz")).read_bytes())) as data:
                rows.extend(compare_clip(clip, data))
                if args.episodes:
                    episodes.extend(range_gate_episodes(clip, data))
                if clip == "bridge_pilot_1":
                    example = delayed_example(data)
    write_rows(args.output, rows)
    write_rows(args.example, example)
    if args.episodes:
        write_rows(args.episodes, episodes)
