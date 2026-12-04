#!/usr/bin/env python3
"""Recompute numerical results in Online Resource 2 with NumPy."""

from collections import defaultdict
import csv
from itertools import combinations
from pathlib import Path

import numpy as np

from scan_filter_metrics import flicker_and_delta, onset_timing
from scan_recorder_timing import IMAGE, SCAN, summarize_timestamps
from audit_projection_sensitivity import build_braking_rows, build_pitch_redesign_rows, build_pose_sensitivity_rows


def csv_rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        yield from csv.DictReader(stream)


def write_rows(path, rows):
    columns = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def cpu_timing(path):
    values = defaultdict(list)
    for row in csv_rows(path):
        values[row["method"]].append(float(row["latency_ms"]))
    return [{"method": method, "frames": len(samples), "mean_ms": np.mean(samples),
             "p95_ms": np.percentile(samples, 95),
             "frames_over_100_ms": sum(ms > 100 for ms in samples)} for method, samples in values.items()]


def cpu_openvino_e2e(path):
    """Aggregate matched PyTorch vs OpenVINO FP16 + 141-ch LaserScan E2E benchmark frames."""
    grouped = defaultdict(lambda: {"infer": [], "e2e": []})
    for row in csv_rows(path):
        key = (row["model"], row["backend"], row["input_hw"])
        grouped[key]["infer"].append(float(row["infer_ms"]))
        grouped[key]["e2e"].append(float(row["e2e_141ch_ms"]))
    results = []
    for (model, backend, input_hw), data in grouped.items():
        infer = np.asarray(data["infer"], dtype=np.float64)
        e2e = np.asarray(data["e2e"], dtype=np.float64)
        results.append({
            "model": model,
            "backend": backend,
            "input_hw": input_hw,
            "n_steady_frames": len(infer),
            "infer_mean_ms": round(float(np.mean(infer)), 2),
            "infer_std_ms": round(float(np.std(infer)), 2),
            "infer_p50_ms": round(float(np.percentile(infer, 50)), 2),
            "infer_p95_ms": round(float(np.percentile(infer, 95)), 2),
            "infer_gt_100ms_frames": int(np.sum(infer > 100.0)),
            "e2e_141ch_mean_ms": round(float(np.mean(e2e)), 2),
            "e2e_141ch_std_ms": round(float(np.std(e2e)), 2),
            "e2e_141ch_p50_ms": round(float(np.percentile(e2e, 50)), 2),
            "e2e_141ch_p95_ms": round(float(np.percentile(e2e, 95)), 2),
            "e2e_gt_100ms_frames": int(np.sum(e2e > 100.0)),
        })
    return results


def scan_timing(path):
    data = defaultdict(lambda: {IMAGE: [], SCAN: []})
    for row in csv_rows(path):
        data[row["bag_id"]][row["topic"]].append((int(row["source_ns"] or 0), int(row["recorder_ns"])))
    return [summarize_timestamps(bag, topics) for bag, topics in data.items()]


def bridge_subset_counts(directory):
    runs = list(csv_rows(directory / "c_bridge_2026-11-28_29_field_adjudication.csv"))
    reused = {row["trial_id"] for row in csv_rows(directory / "c_bridge_sunlight_v2_overlap.csv")}
    groups = {
        "all_retained": runs,
        "excluding_v2_source_runs": [run for run in runs if run["trial_id"] not in reused],
        "original_model_directory": [run for run in runs if run["loaded_model_dir"] == "best_openvino_model"],
    }
    return [
        {"subset": name, "retained_runs": len(group),
         "reported_passages": sum(run["obstacle_clearance_outcome"] == "PASSED" for run in group),
         "nav2_completions": sum(run["nav2_status"] == "SUCCEEDED" for run in group)}
        for name, group in groups.items()
    ]


def filter_timing(directory):
    results = []
    for row in csv_rows(directory / "filter_windows.csv"):
        with np.load(directory / row["samples"], allow_pickle=False) as arrays:
            raw = arrays["bypass_m"]
            filtered = arrays["enabled_m"]
            stamps = arrays["acquisition_elapsed_ns"]
        result = {"clip": row["clip"], "replay_frames": len(raw), **flicker_and_delta(raw, filtered)}
        if stamps.size:
            result.update(onset_timing(raw, filtered, stamps))
        results.append(result)
    return results


def screening_by_duration(path):
    groups = defaultdict(list)
    for episode in csv_rows(path):
        duration = "one" if int(episode["raw_frames"]) == 1 else "two_or_more"
        groups[episode["clip"], duration].append(episode)
    results = []
    for (clip, duration), episodes in sorted(groups.items()):
        deployed_only = screened_only = neither = 0
        offsets = []
        for episode in episodes:
            deployed = episode["deployed_first_frame_offset"]
            screened = episode["range_gated_first_frame_offset"]
            # CSV offset "0" is a valid onset. Only an empty field means no output.
            if deployed != "" and screened != "":
                offsets.append((int(deployed), int(screened)))
            elif deployed != "":
                deployed_only += 1
            elif screened != "":
                screened_only += 1
            else:
                neither += 1
        results.append({
            "clip": clip, "raw_frames": duration, "episodes": len(episodes),
            "both": len(offsets), "deployed_only": deployed_only,
            "screened_only": screened_only, "neither": neither,
            "screened_earlier": sum(s < d for d, s in offsets),
            "same_frame": sum(s == d for d, s in offsets),
            "screened_later": sum(s > d for d, s in offsets),
            "first_to_second_frame": offsets.count((0, 1)),
        })
    return results


def box_approach_order(path):
    clips = defaultdict(list)
    for row in csv_rows(path):
        clips[row["clip"]].append(row)
    results = []
    for clip, rows in clips.items():
        for margin in (0, 4, 8):
            pairs = [(a, b) for a, b in combinations(rows, 2)
                     if abs(int(b["width_px"]) - int(a["width_px"])) > margin]
            for cue in ("vl_inverse_range", "midas_disparity", "da_disparity"):
                signs = [(int(b["width_px"]) - int(a["width_px"])) * (float(b[cue]) - float(a[cue]))
                         for a, b in pairs if a[cue] and b[cue]]
                results.append({"clip": clip, "frames": len(rows), "width_margin_px": margin,
                                "cue": cue, "eligible_pairs": len(pairs), "finite_pairs": len(signs),
                                "matched_order": sum(value > 0 for value in signs),
                                "tied_output": sum(value == 0 for value in signs)})
    return results


def summarize_group(rows: list[dict], prefix: str) -> dict[str, float]:
    """Compute macro mean/std/median/IQR and pooled micro IoU/P/R for a cohort or all frames."""
    tp, fp, fn = (np.asarray([int(r[f"{prefix}_{k}"]) for r in rows]) for k in ("tp", "fp", "fn"))
    union = tp + fp + fn
    vals_iou = np.divide(tp, union, out=np.ones(len(rows)), where=union > 0)
    vals_p = np.divide(tp, tp + fp, out=(union == 0).astype(float), where=(tp + fp) > 0)
    vals_r = np.divide(tp, tp + fn, out=(union == 0).astype(float), where=(tp + fn) > 0)
    tp_sum, fp_sum, fn_sum = tp.sum(), fp.sum(), fn.sum()
    micro_iou = tp_sum / (tp_sum + fp_sum + fn_sum) if (tp_sum + fp_sum + fn_sum) > 0 else 1.0
    micro_p = tp_sum / (tp_sum + fp_sum) if (tp_sum + fp_sum) > 0 else 0.0
    micro_r = tp_sum / (tp_sum + fn_sum) if (tp_sum + fn_sum) > 0 else 0.0

    def iqr(arr: np.ndarray) -> float:
        return float(np.percentile(arr, 75) - np.percentile(arr, 25))

    return {
        f"{prefix}_iou_mean": round(float(vals_iou.mean()), 6),
        f"{prefix}_iou_std": round(float(vals_iou.std(ddof=1)) if len(vals_iou) > 1 else 0.0, 6),
        f"{prefix}_iou_median": round(float(np.median(vals_iou)), 6),
        f"{prefix}_iou_iqr": round(iqr(vals_iou), 6),
        f"{prefix}_precision_mean": round(float(vals_p.mean()), 6),
        f"{prefix}_precision_std": round(float(vals_p.std(ddof=1)) if len(vals_p) > 1 else 0.0, 6),
        f"{prefix}_recall_mean": round(float(vals_r.mean()), 6),
        f"{prefix}_recall_std": round(float(vals_r.std(ddof=1)) if len(vals_r) > 1 else 0.0, 6),
        f"{prefix}_micro_iou": round(float(micro_iou), 6),
        f"{prefix}_micro_precision": round(float(micro_p), 6),
        f"{prefix}_micro_recall": round(float(micro_r), 6),
    }


def floor_segmentation_summary(frame_results):
    cohorts = []
    seen = set()
    for r in frame_results:
        if r["cohort_id"] not in seen:
            seen.add(r["cohort_id"])
            cohorts.append(r["cohort_id"])

    summary_rows = []
    for cid in cohorts + ["ALL"]:
        subset = frame_results if cid == "ALL" else [r for r in frame_results if r["cohort_id"] == cid]
        srow = {"cohort_id": cid, "n_frames": len(subset)}
        srow.update(summarize_group(subset, "raw_full"))
        srow.update(summarize_group(subset, "deployed_band"))
        summary_rows.append(srow)

    return summary_rows


def retained_field_scan_summary(path):
    cohorts = ("corridor_2026_11_27", "bridge_2026_11_28_29", "hall_2026_11_29")
    rows = list(csv_rows(path))
    groups = [(c, [r for r in rows if r["cohort"] == c]) for c in cohorts]
    groups.append((f"all_{len(rows)}", rows))
    results = []
    for name, group in groups:
        frames = sum(int(r["scan_frames"]) for r in group)
        frames_gt10 = sum(int(r["frames_gt_10m"]) for r in group)
        fin = sum(int(r["finite_returns"]) for r in group)
        le5 = sum(int(r["in_marking_band_le_5m"]) for r in group)
        mid = sum(int(r["over_5_to_10m"]) for r in group)
        gt10 = sum(int(r["over_10m"]) for r in group)
        results.append({
            "cohort": name,
            "bags": len(group),
            "bags_with_gt_10m": sum(int(r["frames_gt_10m"]) > 0 for r in group),
            "scan_frames": frames,
            "frames_gt_10m": frames_gt10,
            "frames_gt_10m_pct": 100.0 * frames_gt10 / frames if frames else 0.0,
            "finite_returns": fin,
            "in_marking_band_le_5m": le5,
            "in_marking_band_pct": 100.0 * le5 / fin if fin else 0.0,
            "over_5_to_10m": mid,
            "over_5_to_10m_pct": 100.0 * mid / fin if fin else 0.0,
            "over_10m": gt10,
            "over_10m_pct": 100.0 * gt10 / fin if fin else 0.0,
            "min_finite_m": min(float(r["min_finite_m"]) for r in group if r["min_finite_m"]),
            "max_finite_m": max(float(r["max_finite_m"]) for r in group if r["max_finite_m"]),
            "nonidentity_tf_count": sum(int(r["nonidentity_tf_count"]) for r in group),
            "bags_with_evaluable_stops": sum(int(r["zero_cmd_evaluable_intervals"]) > 0 for r in group),
            "evaluable_stops": sum(int(r["zero_cmd_evaluable_intervals"]) for r in group),
            "max_displacement_m": max((float(r["zero_cmd_max_displacement_m"]) for r in group if r["zero_cmd_max_displacement_m"]), default=""),
            "max_yaw_span_deg": max((float(r["zero_cmd_max_yaw_span_deg"]) for r in group if r["zero_cmd_max_yaw_span_deg"]), default=""),
            "zero_cmd_ge1s_runs": sum(int(r["zero_cmd_ge1s_runs"]) for r in group),
            "zero_cmd_ge1s_drift_events": sum(int(r["zero_cmd_ge1s_drift_events"]) for r in group),
        })
    return results


def active_goal_filter_audit(directory):
    withheld_rows = list(csv_rows(directory / "active_goal_withheld_episodes.csv"))
    marking_rows = list(csv_rows(directory / "active_goal_marking_band_missed.csv"))
    results = []
    for trial_id in ("c_bridge_14", "class5_20"):
        w = [r for r in withheld_rows if r["trial_id"] == trial_id]
        m = [r for r in marking_rows if r["trial_id"] == trial_id]
        m_2plus = [r for r in m if int(r["duration_frames"]) >= 2]
        results.append({
            "trial_id": trial_id,
            "withheld_10m_episodes": len(w),
            "withheld_10m_1frame": sum(int(r["duration_frames"]) == 1 for r in w),
            "withheld_10m_2plus": sum(int(r["duration_frames"]) >= 2 for r in w),
            "withheld_10m_le_5m": sum(r["in_5m_marking_band"] == "yes" for r in w),
            "withheld_10m_min_raw_m": min(float(r["raw_min_m"]) for r in w),
            "marking_5m_missed": len(m),
            "marking_5m_1frame": sum(int(r["duration_frames"]) == 1 for r in m),
            "marking_5m_2frame": len(m_2plus),
            "marking_5m_3plus": sum(int(r["duration_frames"]) >= 3 for r in m),
            "marking_5m_track_withheld": sum(r["mechanism"] == "track_withheld" for r in m),
            "marking_5m_ema_lag": sum(r["mechanism"] == "ema_lag_above_5m" for r in m),
            "marking_5m_2f_min_raw_m": min(float(r["raw_min_m"]) for r in m_2plus),
            "marking_5m_2f_max_raw_m": max(float(r["raw_min_m"]) for r in m_2plus),
            "marking_5m_2f_min_filt_m": min(float(r["filt_min_m"]) for r in m_2plus),
            "marking_5m_2f_max_filt_m": max(float(r["filt_min_m"]) for r in m_2plus),
            "marking_5m_2f_floor_glare": sum(r["two_frame_visual_class"] == "sunlit_floor_glare" for r in m_2plus),
            "marking_5m_2f_wall_corner": sum(r["two_frame_visual_class"] == "wall_doorframe_corner" for r in m_2plus),
            "marking_5m_2f_bin_base": sum(r["two_frame_visual_class"] == "wheeled_blue_bin_base" for r in m_2plus),
            "marking_5m_2f_unique_stamps": len({r["acq_stamp_ns"] for r in m_2plus}),
            "marking_5m_pub_in_5m": sum(r["pub_in_5m_band"] == "yes" for r in m),
            "marking_5m_2f_pub_in_5m": sum(r["pub_in_5m_band"] == "yes" for r in m_2plus),
        })
    return results


def main():
    directory = Path(__file__).resolve().parent
    write_rows(directory / "recomputed_floor_segmentation_gt_summary.csv",
               floor_segmentation_summary(list(csv_rows(directory / "floor_segmentation_gt_frames.csv"))))
    write_rows(directory / "recomputed_bridge_subsets.csv", bridge_subset_counts(directory))
    write_rows(directory / "recomputed_box_approach.csv", box_approach_order(directory / "box_approach_cues.csv"))
    write_rows(directory / "recomputed_cpu_timing.csv", cpu_timing(directory / "cpu_frames.csv"))
    write_rows(directory / "recomputed_cpu_openvino_e2e.csv",
               cpu_openvino_e2e(directory / "bench_jint_cpu_openvino_e2e_frames.csv"))
    write_rows(directory / "recomputed_scan_timing.csv", scan_timing(directory / "scan_messages.csv"))
    write_rows(directory / "recomputed_filter_timing.csv", filter_timing(directory))
    write_rows(directory / "recomputed_screening_duration.csv",
               screening_by_duration(directory / "filter_range_gate_episodes.csv"))
    write_rows(directory / "recomputed_retained_field_scans.csv",
               retained_field_scan_summary(directory / "retained_field_scan_ranges.csv"))
    write_rows(directory / "recomputed_projection_sensitivity.csv", build_pose_sensitivity_rows())
    write_rows(directory / "recomputed_pitch_tradeoff.csv", build_pitch_redesign_rows())
    write_rows(directory / "recomputed_kinematic_braking.csv", build_braking_rows())
    write_rows(directory / "recomputed_active_goal_filter_audit.csv", active_goal_filter_audit(directory))


if __name__ == "__main__":
    main()
