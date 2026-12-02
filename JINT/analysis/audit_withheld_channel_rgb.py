#!/usr/bin/env python3
"""Extract withheld-and-unconfirmed channel episodes across full active goals and render RGB contact sheets."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
from ultralytics import YOLO

ANALYSIS = Path(__file__).resolve().parent
ROOT = ANALYSIS.parents[1]
sys.path.insert(0, str(ROOT / "src/freespace_detection"))

from bag_sqlite import bag_messages, bag_metadata
from replay_scan_filter import MODEL_DIR, ReplayScan
from scan_recorder_timing import IMAGE as RGB_TOPIC, SCAN as SCAN_TOPIC, header_timestamp

RANGE_MIN = 0.1
RANGE_MAX = 10.0
MARKING_MAX = 5.0


def _scan_missed_episodes(
    raw: np.ndarray,
    filtered: np.ndarray,
    range_max: float,
    *,
    include_filter_stats: bool = False,
) -> list[dict]:
    """Identify [RANGE_MIN, range_max] bypass episodes where filtered never entered the band."""
    in_raw = np.isfinite(raw) & (raw >= RANGE_MIN) & (raw <= range_max)
    in_filt = np.isfinite(filtered) & (filtered >= RANGE_MIN) & (filtered <= range_max)
    episodes = []
    num_frames, num_ch = raw.shape
    for ch in range(num_ch):
        t = 0
        while t < num_frames:
            if not in_raw[t, ch]:
                t += 1
                continue
            start = t
            while t < num_frames and in_raw[t, ch]:
                t += 1
            stop = t  # exclusive
            # Right-censored or active at warmup start -> match scan_filter_metrics onset exclusion
            if stop == num_frames or start == 0 or in_filt[start, ch]:
                continue
            if not np.any(in_filt[start:stop, ch]):
                ep = {
                    "channel": ch,
                    "start_frame": start,
                    "stop_frame": stop,
                    "duration_frames": stop - start,
                    "raw_onset_m": float(raw[start, ch]),
                    "raw_min_m": float(np.min(raw[start:stop, ch])),
                }
                if include_filter_stats:
                    filt_slice = filtered[start:stop, ch]
                    finite_filt = filt_slice[np.isfinite(filt_slice)]
                    filt_min = float(np.min(finite_filt)) if finite_filt.size else float("inf")
                    ep["filt_min_m"] = filt_min
                    ep["prev_filt_m"] = float(filtered[start - 1, ch])
                    ep["mechanism"] = "track_withheld" if not np.isfinite(filt_min) else "ema_lag_above_5m"
                episodes.append(ep)
    return episodes


def find_unconfirmed_withheld_episodes(raw: np.ndarray, filtered: np.ndarray) -> list[dict]:
    """Identify every 0.1-10 m bypass episode that started withheld and ended without filter confirmation."""
    return _scan_missed_episodes(raw, filtered, RANGE_MAX)


def find_marking_band_missed_episodes(raw: np.ndarray, filtered: np.ndarray) -> list[dict]:
    """Identify raw 0.1-5.0 m episodes where filtered output never entered <=5.0 m before exit."""
    return _scan_missed_episodes(raw, filtered, MARKING_MAX, include_filter_stats=True)


def pixel_for_channel_min(floor_mask: np.ndarray, lut_col_to_ch: np.ndarray, lut_dist_2d: np.ndarray, ch: int) -> tuple[int, int]:
    """Find the (u_lut, v_lut) lowest non-floor pixel inside y >= 120 yielding minimum range in channel ch."""
    cols = np.where(lut_col_to_ch == ch)[0]
    best_u, best_v, best_r = int(cols[0]) if cols.size else 160, 120, float("inf")
    for u in cols:
        nonfloor = np.where(floor_mask[120:, u] == 0)[0]
        if not nonfloor.size:
            continue
        v = int(nonfloor.max() + 120)
        r = float(lut_dist_2d[v, u])
        if math.isfinite(r) and r < best_r:
            best_r, best_u, best_v = r, int(u), v
    return best_u, best_v


def _episode_rows_and_tiles(
    episodes: list[dict],
    kept_frames: list,
    col_to_ch: np.ndarray,
    dist_2d: np.ndarray,
    trial_id: str,
    bag_name: str,
    goal_start_ns: int,
    bag_start_ns: int,
    published_scan_by_stamp: dict[int, np.ndarray],
    *,
    prefix: str,
    tile_min_frames: int = 1,
    include_filter_cols: bool = False,
) -> tuple[list[dict], list[tuple[dict, np.ndarray]]]:
    """Format episode metadata rows, published /scan cross-check values, and RGB contact-sheet tiles."""
    rows = []
    tiles = []
    for idx, ep in enumerate(episodes, 1):
        sf = ep["start_frame"]
        stop_f = ep["stop_frame"]
        ch = ep["channel"]
        ros_idx = 140 - ch
        acq_ns, bgr, mask, _, _ = kept_frames[sf]
        u_lut, v_lut = pixel_for_channel_min(mask, col_to_ch, dist_2d, ch)
        h_orig, w_orig = bgr.shape[:2]
        u_px = u_lut * (w_orig / 320.0)
        v_px = v_lut * (h_orig / 256.0)
        ros_bearing_deg = 35.0 - 0.5 * ch
        pub_vals = [float(published_scan_by_stamp[kept_frames[f][0]][ros_idx]) for f in range(sf, stop_f)]
        finite_pub = [v for v in pub_vals if math.isfinite(v)]
        pub_min = min(finite_pub) if finite_pub else float("inf")
        pub_in_5m = any(math.isfinite(v) and RANGE_MIN <= v <= MARKING_MAX for v in pub_vals)
        row = {
            "sample_id": f"{trial_id}_{prefix}{idx:02d}",
            "trial_id": trial_id,
            "bag_id": bag_name,
            "goal_elapsed_s": f"{(acq_ns - goal_start_ns) / 1e9:.3f}",
            "bag_elapsed_s": f"{(acq_ns - bag_start_ns) / 1e9:.3f}",
            "acq_stamp_ns": acq_ns,
            "duration_frames": ep["duration_frames"],
            "raw_onset_m": f"{ep['raw_onset_m']:.3f}",
            "raw_min_m": f"{ep['raw_min_m']:.3f}",
        }
        if include_filter_cols:
            filt_min = ep["filt_min_m"]
            row["filt_min_m"] = f"{filt_min:.3f}" if math.isfinite(filt_min) else "inf"
            row["prev_filt_m"] = f"{ep['prev_filt_m']:.3f}" if math.isfinite(ep["prev_filt_m"]) else "inf"
            row["mechanism"] = ep["mechanism"]
        else:
            row["in_5m_marking_band"] = "yes" if ep["raw_min_m"] <= MARKING_MAX else "no"
        row.update({
            "lut_channel": ch,
            "ros_scan_index": ros_idx,
            "ros_bearing_deg": f"{ros_bearing_deg:+.1f}",
            "pub_onset_m": f"{pub_vals[0]:.4f}" if math.isfinite(pub_vals[0]) else "inf",
            "pub_second_m": (f"{pub_vals[1]:.4f}" if math.isfinite(pub_vals[1]) else "inf") if len(pub_vals) >= 2 else "",
            "pub_min_m": f"{pub_min:.4f}" if math.isfinite(pub_min) else "inf",
            "pub_in_5m_band": "yes" if pub_in_5m else "no",
            "pixel_u_640": f"{u_px:.1f}",
            "pixel_v_480": f"{v_px:.1f}",
            "human_visual_class": "",
            "notes": "",
        })
        rows.append(row)
        if ep["duration_frames"] >= tile_min_frames:
            tiles.append((row, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)))
    return rows, tiles


def process_trial(trial_id: str, bag_dir: Path, outcome_json: Path, model: YOLO) -> tuple[list[dict], list[tuple[dict, np.ndarray]], list[dict], list[tuple[dict, np.ndarray]]]:
    """Replay active goal interval [goal_accepted, goal_end], score after 1.0 s warmup, extract crops."""
    outcome = json.loads(outcome_json.read_text(encoding="utf-8"))
    goal_start_ns = int(outcome["goal_accepted_time_ns"])
    goal_end_ns = int(outcome["result_or_cancel_time_ns"])
    warmup_end_ns = goal_start_ns + 1_000_000_000

    info = bag_metadata(bag_dir)
    bag_start_ns = int(info["starting_time"]["nanoseconds_since_epoch"])
    published_scan_by_stamp: dict[int, np.ndarray] = {}
    for _, _, payload in bag_messages(bag_dir, info, (SCAN_TOPIC,), (goal_start_ns, goal_end_ns)):
        acq_ns = header_timestamp(payload[:12])
        if acq_ns and acq_ns not in published_scan_by_stamp:
            scan_msg = deserialize_message(payload, LaserScan)
            published_scan_by_stamp[acq_ns] = np.asarray(scan_msg.ranges, dtype=float)
    pub_post1s = sum(1 for st in published_scan_by_stamp if st >= warmup_end_ns)

    session = ReplayScan(floor_class_id=0)
    col_to_ch = session.col_to_ch_lut
    dist_2d = session.distance_lut

    seen_stamps = set()
    kept_frames = []  # tuples of (acq_ns, bgr_orig, floor_mask, raw_vec, filt_vec)
    for _, topic, payload in bag_messages(bag_dir, info, (RGB_TOPIC,), (goal_start_ns, goal_end_ns)):
        acq_ns = header_timestamp(payload[:12])
        if acq_ns not in published_scan_by_stamp or acq_ns in seen_stamps:
            continue
        seen_stamps.add(acq_ns)
        msg = deserialize_message(payload, Image)
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding.lower() == "rgb8" else arr.copy()
        res = session.infer(model, bgr)
        mask = session.floor_mask(res)
        raw_vec, filt_vec = session.project(res, msg.header.stamp)
        if acq_ns >= warmup_end_ns:
            kept_frames.append((acq_ns, bgr, mask, raw_vec.copy(), filt_vec.copy()))

    if len(kept_frames) < 3:
        raise RuntimeError(f"{trial_id}: insufficient matched frames after 1 s warmup")

    raw_arr = np.asarray([f[3] for f in kept_frames])
    filt_arr = np.asarray([f[4] for f in kept_frames])

    # Check exact published vs replayed 0.1-5.0 m marking-band parity per matched frame
    pub_matched = np.asarray([published_scan_by_stamp[f[0]][::-1] for f in kept_frames])
    same_band_frames = int(np.sum(np.all(
        (np.isfinite(pub_matched) & (pub_matched >= RANGE_MIN) & (pub_matched <= MARKING_MAX))
        == (np.isfinite(filt_arr) & (filt_arr >= RANGE_MIN) & (filt_arr <= MARKING_MAX)),
        axis=1,
    )))

    withheld_eps = find_unconfirmed_withheld_episodes(raw_arr, filt_arr)
    marking_eps = find_marking_band_missed_episodes(raw_arr, filt_arr)

    rows_w, tiles_w = _episode_rows_and_tiles(
        withheld_eps, kept_frames, col_to_ch, dist_2d, trial_id, bag_dir.name,
        goal_start_ns, bag_start_ns, published_scan_by_stamp,
        prefix="w", tile_min_frames=1, include_filter_cols=False,
    )
    rows_m, tiles_m2 = _episode_rows_and_tiles(
        marking_eps, kept_frames, col_to_ch, dist_2d, trial_id, bag_dir.name,
        goal_start_ns, bag_start_ns, published_scan_by_stamp,
        prefix="m", tile_min_frames=2, include_filter_cols=True,
    )

    two_f_m = [r for r in rows_m if int(r["duration_frames"]) >= 2]
    pub_2f_hit = [r["sample_id"] for r in two_f_m if r["pub_in_5m_band"] == "yes"]
    print(
        f"{trial_id}: pub_post1s={pub_post1s}, matched_post1s={len(kept_frames)}, "
        f"same_5m_band_frames={same_band_frames} | "
        f"10m_withheld={len(withheld_eps)} (1f={sum(e['duration_frames']==1 for e in withheld_eps)}, "
        f"2+={sum(e['duration_frames']>=2 for e in withheld_eps)}) | "
        f"5m_marking_missed={len(marking_eps)} (1f={sum(e['duration_frames']==1 for e in marking_eps)}, "
        f"2+={len(two_f_m)}, pub_2f_in_5m={len(pub_2f_hit)} {pub_2f_hit}, "
        f"track_withheld={sum(e['mechanism']=='track_withheld' for e in marking_eps)}, "
        f"ema_lag={sum(e['mechanism']=='ema_lag_above_5m' for e in marking_eps)})"
    )
    return rows_w, tiles_w, rows_m, tiles_m2


def render_contact_sheet(tiles: list[tuple[dict, np.ndarray]], out_path: Path, title: str) -> None:
    """Render annotated RGB crop/frame grid with projected boundary marker for visual adjudication."""
    if not tiles:
        return
    cols = 4
    n = len(tiles)
    rows_grid = math.ceil(n / cols)
    fig, axes = plt.subplots(rows_grid, cols, figsize=(cols * 3.4, rows_grid * 2.8), layout="constrained")
    axes_flat = np.atleast_1d(axes).ravel()
    for ax in axes_flat[n:]:
        ax.set_axis_off()
    for ax, (meta, rgb) in zip(axes_flat, tiles):
        h, w = rgb.shape[:2]
        u, v = float(meta["pixel_u_640"]), float(meta["pixel_v_480"])
        # Crop zoomed view centered slightly above boundary pixel to show both floor boundary & obstacle context
        cx = int(np.clip(u, 110, w - 110))
        cy = int(np.clip(v - 40, 85, h - 85))
        x0, x1 = max(0, cx - 110), min(w, cx + 110)
        y0, y1 = max(0, cy - 85), min(h, cy + 85)
        crop = rgb[y0:y1, x0:x1]
        ax.imshow(crop)
        ax.scatter([u - x0], [v - y0], s=80, facecolors="none", edgecolors="#ff6b00", linewidths=2.0)
        ax.plot([u - x0, u - x0], [0, v - y0], color="#ff6b00", linestyle=":", linewidth=0.9, alpha=0.8)
        ax.axhline((120.0 * h / 256.0) - y0, color="#00b4d8", linestyle="--", linewidth=0.8, alpha=0.7)
        filt_note = f" (filt={meta['filt_min_m']}m)" if "filt_min_m" in meta else ""
        ax.set_title(
            f"{meta['sample_id']} | t={meta['goal_elapsed_s']}s | {meta['duration_frames']}f\n"
            f"r={meta['raw_min_m']}m{filt_note} @ {meta['ros_bearing_deg']}deg",
            fontsize=8,
        )
        ax.set_axis_off()
    fig.suptitle(title, fontsize=11, fontweight="bold")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {len(rows)} rows to {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags-root", type=Path, default=Path("/home/cgv/data/bags"))
    parser.add_argument("--outcomes-root", type=Path, default=Path("/home/cgv/data/trial_outcomes"))
    parser.add_argument("--out-dir", type=Path, default=ANALYSIS / "evidence")
    args = parser.parse_args()

    model = YOLO(str(MODEL_DIR / "best_openvino_model"), task="segment")
    all_withheld_rows, all_marking_rows, all_marking_2plus_tiles = [], [], []
    trials = [
        ("c_bridge_14", args.bags_root / "nav_c_bridge_14", args.outcomes_root / "c_bridge_14.json"),
        ("class5_20", args.bags_root / "nav_class5_20", args.outcomes_root / "class5_20.json"),
    ]
    for trial_id, bag_dir, out_json in trials:
        rows_w, tiles_w, rows_m, tiles_m2 = process_trial(trial_id, bag_dir, out_json, model)
        all_withheld_rows.extend(rows_w)
        all_marking_rows.extend(rows_m)
        all_marking_2plus_tiles.extend(tiles_m2)
        render_contact_sheet(
            tiles_w,
            args.out_dir / f"withheld_lost_contact_sheet_{trial_id}.png",
            f"Unconfirmed Withheld Channel Episodes: {trial_id} (Full Active Goal, Post-1s Warmup)",
        )

    render_contact_sheet(
        all_marking_2plus_tiles,
        args.out_dir / "marking_band_2plus_contact_sheet.png",
        "0.1-5.0 m Nav2 Marking Band 2+-Frame Missed Episodes (Full Active Goal, Post-1s Warmup)",
    )
    _write_csv(args.out_dir / "withheld_lost_episodes_draft.csv", all_withheld_rows)
    _write_csv(args.out_dir / "marking_band_missed_draft.csv", all_marking_rows)


if __name__ == "__main__":
    main()
