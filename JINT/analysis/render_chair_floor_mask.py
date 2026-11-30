#!/usr/bin/env python3
"""Render chair floor-mask and LUT projection figures from preserved recordings."""

import argparse
from pathlib import Path
from types import SimpleNamespace

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Rectangle
import numpy as np
from ultralytics import YOLO

from audit_bridge_cart_scan import scan_offset, select_boundary
from audit_class5_chair_scan import CHAIR_SAMPLES, PATCH_RADIUS_M
from render_archive_figures import METADATA
from render_pipeline_figure import costmap_in_robot_frame, read_snapshot
from replay_scan_filter import MODEL_DIR, ReplayScan


JINT = Path(__file__).resolve().parents[1]
BRIDGE_VIDEO = Path.home() / "data/jint/2026-11-28_video_review/c_bridge_01.mp4"
CLASS5_BAG = Path.home() / "data/bags/nav_class5_20"
TEAL_BGR = np.array([157.0, 184.0, 18.0], dtype=np.float32)  # #12b89d
TEAL_HEX = "#12b89d"


def overlay_floor_mask(bgr: np.ndarray, mask: np.ndarray, alpha: float = 0.45) -> np.ndarray:
    """Blend a binary 320x256 floor mask onto a BGR frame in RGB order."""
    full_mask = cv2.resize(mask, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).astype(np.float32)
    teal_rgb = TEAL_BGR[::-1]
    rgb[full_mask] = (1.0 - alpha) * rgb[full_mask] + alpha * teal_rgb
    return np.clip(rgb, 0, 255).astype(np.uint8)


def lut_xy(cols: np.ndarray, ranges: np.ndarray, replay: ReplayScan):
    """Map image columns and LUT ranges to scan-frame (lateral_left_m, forward_m)."""
    ros_idx = 140 - replay.col_to_ch_lut[cols]
    angle = np.deg2rad((ros_idx - 70) * 0.5)
    return ranges * np.sin(angle), ranges * np.cos(angle)


def find_leg_contacts(bgr: np.ndarray, replay: ReplayScan):
    """Locate the two front leg-to-floor contact pads in 480x360 c_bridge_01 f00."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    contacts = []
    for label, (x0, x1, y0, y1) in (("LF", (208, 224, 290, 320)), ("RF", (266, 282, 290, 320))):
        patch = gray[y0:y1, x0:x1]
        ys, xs = np.where(patch <= patch.min() + 25)
        ymax = int(ys.max()) + y0
        xmean = float(xs[ys >= ys.max() - 2].mean() + x0)
        c320 = int(np.clip(round((xmean + 0.5) * replay.target_w / bgr.shape[1] - 0.5), 0, replay.target_w - 1))
        r256 = int(np.clip(round((ymax + 0.5) * replay.target_h / bgr.shape[0] - 0.5), 0, replay.target_h - 1))
        lut_r = float(replay.distance_lut[r256, c320])
        lat, fwd = lut_xy(np.array([c320]), np.array([lut_r]), replay)
        contacts.append({
            "label": label, "x_px": xmean, "y_px": float(ymax),
            "col": c320, "row": r256, "lut_r": lut_r,
            "lat": float(lat[0]), "fwd": float(fwd[0]),
        })
    return contacts


def render_bridge_black_chair(model: YOLO, video_path: Path, pdf_path: Path, png_path: Path, frame_idx: int = 0):
    """Render 3-panel black-chair floor-mask and LUT overestimation figure from c_bridge_01.mp4."""
    cap = cv2.VideoCapture(str(video_path))
    cap.set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError(f"Failed to read frame {frame_idx} from {video_path}")
    bgr = frame[:360, :480]  # Exclude the 28-px timestamp banner below row 360.
    replay = ReplayScan(floor_class_id=0)
    mask = replay.segment_floor(model, bgr)
    band = mask[replay.y_min_scan:, :] == 0
    has_nonfloor = band.any(axis=0)
    last_nonfloor = (replay.target_h - 1) - np.argmax(band[::-1], axis=0)
    cols = np.flatnonzero(has_nonfloor)
    rows = last_nonfloor[cols]
    r_lut = replay.distance_lut[rows, cols]
    finite = np.isfinite(r_lut) & (r_lut >= 0.1) & (r_lut <= 10.0)
    cols_v, rows_v, r_v = cols[finite], rows[finite], r_lut[finite]
    lat_v, fwd_v = lut_xy(cols_v, r_v, replay)

    chair_mask = (cols_v >= 145) & (cols_v <= 180)
    seat_med = float(np.median(r_v[chair_mask]))
    contacts = find_leg_contacts(bgr, replay)
    leg_mean = float(np.mean([c["lut_r"] for c in contacts]))

    px_scale, py_scale = bgr.shape[1] / replay.target_w, bgr.shape[0] / replay.target_h
    bx = (cols_v + 0.5) * px_scale
    by = (rows_v + 0.5) * py_scale
    overlay_rgb = overlay_floor_mask(bgr, mask, alpha=0.48)
    raw_rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    figure, axes = plt.subplots(1, 3, figsize=(8.2, 2.95),
                                gridspec_kw={"width_ratios": (1.2, 1.0, 1.05)})
    ax_rgb, ax_zoom, ax_scan = axes

    # (a) Original centered front-view RGB frame showing the black chair and zoom box.
    zoom_x0, zoom_x1, zoom_y0, zoom_y1 = 186, 304, 198, 326
    ax_rgb.imshow(raw_rgb)
    ax_rgb.add_patch(Rectangle((zoom_x0, zoom_y0), zoom_x1 - zoom_x0, zoom_y1 - zoom_y0,
                               ec="#d95f02", fc="none", lw=1.2, ls="--"))
    ax_rgb.scatter([c["x_px"] for c in contacts], [c["y_px"] for c in contacts],
                   c="#d95f02", ec="white", lw=0.7, s=34, zorder=5)
    ax_rgb.set_axis_off()
    ax_rgb.set_title(f"(a) Original RGB (t = +{frame_idx / 4:.2f} s)", fontsize=9)

    # (b) Zoomed view: teal floor mask paints over chair legs; LUT boundary jumps to raised seat.
    ax_zoom.imshow(overlay_rgb)
    ax_zoom.scatter(bx, by, s=16, c="#ffbe54", ec="#4f2906", lw=0.45, zorder=4)
    ax_zoom.scatter([c["x_px"] for c in contacts], [c["y_px"] for c in contacts],
                    c="#d95f02", ec="white", lw=0.8, s=46, marker="D", zorder=6)
    ax_zoom.annotate(f"Seat boundary\n({seat_med:.2f} m LUT)", xy=(245, 256), xytext=(204, 217),
                     fontsize=7.2, fontweight="bold", color="#fff7e6", zorder=7,
                     bbox=dict(boxstyle="round,pad=0.22", fc="#4f2906", ec="none", alpha=0.90),
                     arrowprops=dict(arrowstyle="->", color="#ffbe54", lw=1.2))
    ax_zoom.annotate(f"Front leg tips\n({leg_mean:.2f} m LUT)", xy=(271, 304), xytext=(208, 286),
                     fontsize=7.2, fontweight="bold", color="white", zorder=7,
                     bbox=dict(boxstyle="round,pad=0.22", fc="#9c3b00", ec="none", alpha=0.88),
                     arrowprops=dict(arrowstyle="->", color="white", lw=1.2))
    ax_zoom.set_xlim(zoom_x0, zoom_x1)
    ax_zoom.set_ylim(zoom_y1, zoom_y0)
    ax_zoom.set_axis_off()
    ax_zoom.set_title("(b) Floor mask over legs", fontsize=9)

    # (c) Planar LUT comparison: projected raised-seat boundary vs front-leg floor contacts.
    for radius in (2.0, 3.0, 4.0, 5.0, 6.0):
        ang = np.linspace(-np.deg2rad(35), np.deg2rad(35), 120)
        ax_scan.plot(-radius * np.sin(ang), radius * np.cos(ang), color="#d8dfe6", lw=0.7, ls=":")
    ax_scan.plot([0, 6.4 * np.sin(np.deg2rad(31.5))], [0, 6.4 * np.cos(np.deg2rad(31.5))], color="#c5cfd8", lw=0.8)
    ax_scan.plot([0, -6.4 * np.sin(np.deg2rad(31.5))], [0, 6.4 * np.cos(np.deg2rad(31.5))], color="#c5cfd8", lw=0.8)
    ax_scan.scatter(lat_v[~chair_mask], fwd_v[~chair_mask], s=8, c="#9eb0bf", alpha=0.75, zorder=2)
    ax_scan.scatter(lat_v[chair_mask], fwd_v[chair_mask], s=18, c="#ffbe54", ec="#4f2906", lw=0.45, zorder=4)
    ax_scan.plot([c["lat"] for c in contacts], [c["fwd"] for c in contacts],
                 c="#d95f02", lw=1.5, ls="--", zorder=5)
    ax_scan.scatter([c["lat"] for c in contacts], [c["fwd"] for c in contacts],
                    c="#d95f02", ec="white", lw=0.7, s=42, marker="D", zorder=6)
    ax_scan.scatter(0, 0, c="#182d42", marker="^", s=36, zorder=6)
    mid_lat = 0.5 * (contacts[0]["lat"] + contacts[1]["lat"])
    ax_scan.annotate("", xy=(mid_lat, seat_med - 0.08), xytext=(mid_lat, leg_mean + 0.10),
                     arrowprops=dict(arrowstyle="<->", color="#9c3b00", lw=1.2))
    ax_scan.text(mid_lat - 0.16, 0.5 * (seat_med + leg_mean), f"+{seat_med - leg_mean:.2f} m\nrange bias",
                 fontsize=7.2, color="#9c3b00", fontweight="bold", va="center", ha="left")
    ax_scan.set(xlim=(2.3, -2.3), ylim=(0.0, 6.1), aspect="equal")
    ax_scan.set_xlabel("Lateral (m), + left", fontsize=8)
    ax_scan.set_ylabel("LUT forward range (m)", fontsize=8)
    ax_scan.tick_params(labelsize=7)
    ax_scan.set_title("(c) Unfiltered LUT projection", fontsize=9)

    handles = [
        Patch(fc=TEAL_HEX, alpha=0.55, label="Segmented floor mask"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#ffbe54", markeredgecolor="#4f2906",
               markersize=5.5, label="LUT boundary (seat underside)"),
        Line2D([0], [0], marker="D", color="#d95f02", markerfacecolor="#d95f02", markeredgecolor="white",
               ls="--", markersize=5.5, label="Front leg floor contacts"),
    ]
    figure.subplots_adjust(left=0.02, right=0.98, top=0.90, bottom=0.23, wspace=0.20)
    figure.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.01),
                  ncol=3, frameon=False, fontsize=7.5)
    for target in (pdf_path, png_path):
        target.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(target, dpi=300, bbox_inches="tight", pad_inches=0.04,
                       metadata=METADATA if target.suffix == ".pdf" else None)
    plt.close(figure)
    return {"frame": frame_idx, "seat_median_m": seat_med, "leg_mean_m": leg_mean}


def render_class5_with_mask(model: YOLO, bag_path: Path, pdf_path: Path, png_path: Path):
    """Render Fig. 6 layout from nav_class5_20 with teal floor-mask overlay added."""
    left, forward = scan_offset(bag_path)
    replay = ReplayScan(floor_class_id=0)
    figure, axes = plt.subplots(2, 2, figsize=(6.15, 4.75),
                                gridspec_kw={"width_ratios": (1.45, 1)})
    colors = LinearSegmentedColormap.from_list("cost", ("#f8f6fb", "#bc9dd1", "#42295d"))
    for index, ((seconds, stamp, (first, last), region), (image_axis, grid_axis)) in enumerate(zip(CHAIR_SAMPLES, axes)):
        timing = {}
        rgb, scan, grid, path, odom, transform = read_snapshot(bag_path, seconds, timing)
        if timing["acquisition_ns"] != stamp:
            raise ValueError("unexpected chair acquisition stamp")
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        mask = replay.segment_floor(model, bgr)
        masked_rgb = overlay_floor_mask(bgr, mask, alpha=0.45)
        px, py, _ = select_boundary(replay, model, rgb, scan, np.arange(first, last + 1), region)

        recorded = np.asarray(scan.ranges)
        ranges = recorded[np.arange(first, last + 1)]
        angle = scan.angle_min + np.arange(first, last + 1) * scan.angle_increment
        scan_x, scan_y = left + ranges * np.sin(angle), forward + ranges * np.cos(angle)
        center_x, center_y = float(np.median(scan_x)), float(np.median(scan_y))
        x, y, costs, path_x, path_y = costmap_in_robot_frame(grid, path, odom, transform)

        image_axis.imshow(masked_rgb)
        image_axis.scatter(px, py, s=12, c="#ffbe54", ec="#4f2906", lw=0.45)
        image_axis.set_axis_off()
        image_axis.set_title(f"({chr(97 + 2 * index)}) RGB + floor mask at {timing['rgb_elapsed_s']:.3f} s", fontsize=9)
        grid_axis.pcolormesh(x, y, np.ma.masked_less(costs, 0), cmap=colors, vmin=0, vmax=100,
                             shading="flat", rasterized=True)
        grid_axis.plot(path_x, path_y, c="#00797b", lw=1.7)
        grid_axis.scatter(0, 0, color="#182d42", marker="^", s=25)
        grid_axis.scatter(scan_x, scan_y, c="#ffbe54", ec="#4f2906", lw=0.35, s=12)
        grid_axis.add_patch(Circle((center_x, center_y), PATCH_RADIUS_M, ec="#9a590b", fill=False, lw=1.0))
        grid_axis.set(xlim=(1.9, -1.9), ylim=(-0.25, 3.45), aspect="equal")
        grid_axis.set_title(f"({chr(98 + 2 * index)}) Local grid and path", fontsize=9)
        grid_axis.set_ylabel("Forward (m)", fontsize=8)
        grid_axis.tick_params(labelsize=7)
        if index == 1:
            grid_axis.set_xlabel("Lateral (m), positive to robot left", fontsize=8)

    handles = [
        Patch(fc=TEAL_HEX, alpha=0.55, label="Segmented floor mask"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#ffbe54", markeredgecolor="#4f2906",
               markersize=5.5, label="Chair-region boundary / scan"),
        Line2D([0], [0], color="#00797b", lw=1.7, label="Local path"),
        Line2D([0], [0], marker="o", color="#9a590b", markerfacecolor="none", ls="None",
               markersize=7, label="0.25 m cost patch"),
    ]
    figure.subplots_adjust(left=0.03, right=0.98, top=0.94, bottom=0.15, hspace=0.26, wspace=0.22)
    figure.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.005),
                  ncol=4, frameon=False, fontsize=7.2)
    for target in (pdf_path, png_path):
        target.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(target, dpi=300, bbox_inches="tight", pad_inches=0.04,
                       metadata=METADATA if target.suffix == ".pdf" else None)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge-video", type=Path, default=BRIDGE_VIDEO)
    parser.add_argument("--class5-bag", type=Path, default=CLASS5_BAG)
    parser.add_argument("--frame", type=int, default=0)
    args = parser.parse_args()

    model = YOLO(str(MODEL_DIR / "best_openvino_model"), task="segment")
    candidates = JINT / "manuscript/figures/candidates"
    stats = render_bridge_black_chair(
        model, args.bridge_video,
        candidates / "bridge_black_chair_floor_mask.pdf",
        candidates / "previews/bridge_black_chair_floor_mask.png",
        frame_idx=args.frame,
    )
    render_class5_with_mask(
        model, args.class5_bag,
        candidates / "class5_chair_scan_with_mask.pdf",
        candidates / "previews/class5_chair_scan_with_mask.png",
    )
    print(f"Rendered bridge_black_chair_floor_mask (seat_median={stats['seat_median_m']:.3f} m, "
          f"front_leg_mean={stats['leg_mean_m']:.3f} m) and class5_chair_scan_with_mask.")


if __name__ == "__main__":
    main()
