#!/usr/bin/env python3
"""Evaluate static GT distance accuracy and CPU latency for V-LiDAR vs metric monocular depth."""

import argparse
import csv
from importlib.metadata import version
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
import torch

ANALYSIS = Path(__file__).resolve().parent
ROOT = ANALYSIS.parents[1]
sys.path.insert(0, str(ROOT / "experiments"))

from bag_sqlite import bag_messages, bag_metadata
from benchmark_depth_baselines import VLiDARWrapper
from scan_recorder_timing import IMAGE, SCAN, header_timestamp

W_LUT, H_LUT = 320, 256
FX_LUT, CX_LUT = 258.5994, 159.4597
FY_LUT, CY_LUT = 273.6966, 134.6184
GAMMA_RAD = math.radians(2.0)


def decode_image_bgr(msg: Image) -> np.ndarray:
    """Decode ROS Image payload into BGR uint8 array."""
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    enc = msg.encoding.lower()
    if enc == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == "bgr8":
        return arr.copy()
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


class MetricDepthAnythingV2Wrapper:
    """Offline HuggingFace Depth Anything V2 Metric Indoor Small wrapper."""

    def __init__(self, model_id: str = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf", device: str = "cpu"):
        from transformers import AutoImageProcessor, AutoModelForDepthEstimation

        self.name = "Depth Anything V2 Metric Indoor Small"
        self.model_id = model_id
        self.device = device
        self.processor = AutoImageProcessor.from_pretrained(model_id, local_files_only=True)
        self.model = AutoModelForDepthEstimation.from_pretrained(model_id, local_files_only=True).to(device)
        self.model.eval()
        self.params_m = sum(p.numel() for p in self.model.parameters()) / 1e6

    def infer_depth_and_latency(self, img_bgr: np.ndarray) -> tuple[np.ndarray, float]:
        """Run inference resized to original image resolution; returns optical-axis depth Z_c (m) and ms."""
        t0 = time.perf_counter()
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        inputs = self.processor(images=img_rgb, return_tensors="pt").to(self.device)
        with torch.no_grad():
            pred = self.model(**inputs).predicted_depth
            depth_map = torch.nn.functional.interpolate(
                pred.unsqueeze(1),
                size=(img_bgr.shape[0], img_bgr.shape[1]),
                mode="bicubic",
                align_corners=False,
            ).squeeze().cpu().numpy()
        dt_ms = (time.perf_counter() - t0) * 1000.0
        return depth_map.astype(np.float64), dt_ms


def camera_z_to_horizontal_radial(z_c: float, u_px: float, v_px: float, width: int, height: int) -> tuple[float, float]:
    """Convert optical-axis depth Z_c (m) at image pixel (u_px, v_px) to horizontal planar radial r (m) and ROS bearing (deg)."""
    fx = FX_LUT * (width / W_LUT)
    cx = CX_LUT * (width / W_LUT)
    fy = FY_LUT * (height / H_LUT)
    cy = CY_LUT * (height / H_LUT)
    x_norm = (u_px - cx) / fx
    y_norm = (v_px - cy) / fy
    # Pinhole camera coords: X_c right, Y_c down, Z_c forward
    x_c = z_c * x_norm
    y_c = z_c * y_norm
    # Rotate downward camera pitch GAMMA_RAD around X_c to level floor frame
    x_forward = z_c * math.cos(GAMMA_RAD) - y_c * math.sin(GAMMA_RAD)
    y_left = -x_c  # ROS convention: positive left
    r_horiz = math.hypot(x_forward, y_left)
    bearing_deg = math.degrees(math.atan2(y_left, x_forward))
    return r_horiz, bearing_deg


def bearing_to_image_col(bearing_deg: float, width: int) -> float:
    """Convert ROS target bearing (+left, -right) to continuous image column u_px."""
    fx = FX_LUT * (width / W_LUT)
    cx = CX_LUT * (width / W_LUT)
    theta_img = -math.radians(bearing_deg)  # ROS +left corresponds to negative image x
    return cx + fx * math.tan(theta_img)


def dry_run_bag(bag_dir: Path, bearing_deg: float, start_s: float = 2.0, end_s: float = 7.0, sample_row_lut: float = 238.0) -> dict:
    """Verify RGB-scan timestamp matching, ROS bearing sign, metric depth projection, and NUC CPU timing."""
    info = bag_metadata(bag_dir)
    t_start = info["starting_time"]["nanoseconds_since_epoch"]
    window = (t_start + int(start_s * 1e9), t_start + int(end_s * 1e9))

    rgb_by_stamp = {}
    scan_by_stamp = {}
    for _, topic, payload in bag_messages(bag_dir, info, (IMAGE, SCAN), window):
        stamp = header_timestamp(payload)
        if stamp <= 0:
            continue
        if topic == IMAGE and stamp not in rgb_by_stamp:
            rgb_by_stamp[stamp] = deserialize_message(payload, Image)
        elif topic == SCAN and stamp not in scan_by_stamp:
            scan_by_stamp[stamp] = deserialize_message(payload, LaserScan)

    matched_stamps = sorted(set(rgb_by_stamp) & set(scan_by_stamp))
    if not matched_stamps:
        raise RuntimeError(f"{bag_dir}: no matched acquisition timestamps in [{start_s}, {end_s}) s")

    torch.set_num_threads(4)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(4)

    assets = str(ROOT / "src/freespace_detection/scripts")
    vl_ov = VLiDARWrapper(assets, device="cpu", use_openvino=True)
    vl_pt = VLiDARWrapper(assets, device="cpu", use_openvino=False)
    da_metric = MetricDepthAnythingV2Wrapper(device="cpu")

    env_effective = {
        "pytorch_version": str(torch.__version__),
        "transformers_version": version("transformers"),
        "openvino_version": version("openvino"),
        "pytorch_cpu_threads_effective": torch.get_num_threads(),
        "pytorch_interop_threads_effective": torch.get_num_interop_threads(),
        "opencv_cpu_threads_effective": cv2.getNumThreads(),
    }

    scan0 = scan_by_stamp[matched_stamps[0]]
    bin_idx = round((math.radians(bearing_deg) - scan0.angle_min) / scan0.angle_increment)
    actual_bin_deg = math.degrees(scan0.angle_min + bin_idx * scan0.angle_increment)

    sample_imgs = [decode_image_bgr(rgb_by_stamp[s]) for s in matched_stamps]
    h_img, w_img = sample_imgs[0].shape[:2]
    u_target = bearing_to_image_col(bearing_deg, w_img)
    v_target = sample_row_lut * (h_img / H_LUT)

    # Separate isolated loops per model to prevent cache/thread interference (matches bench_jint_cpu.py / Table 4).
    ov_ms, pt_ms, da_ms = [], [], []
    scan_vals, ov_vals, da_raw_z, da_horiz_r, da_bearings = [], [], [], [], []
    detected_boundary_rows = []
    u_lut = int(round(np.clip(bearing_to_image_col(bearing_deg, W_LUT), 0, W_LUT - 1)))

    # 1. Recorded scan and OpenVINO V-LiDAR loop
    for idx, (stamp, img) in enumerate(zip(matched_stamps, sample_imgs)):
        scan = scan_by_stamp[stamp]
        val_rec = float(scan.ranges[bin_idx])
        if math.isfinite(val_rec):
            scan_vals.append(val_rec)

        t0 = time.perf_counter()
        raw_ch, ov_mask = vl_ov.infer(img)
        ov_dt = (time.perf_counter() - t0) * 1000.0
        if idx > 0:
            ov_ms.append(ov_dt)
        raw_val = float(raw_ch[len(raw_ch) - 1 - bin_idx])
        if math.isfinite(raw_val):
            ov_vals.append(raw_val)
        nonfloor_rows = np.where(ov_mask[vl_ov.y_min_scan:, u_lut] == 0)[0] + vl_ov.y_min_scan
        row_boundary = int(nonfloor_rows.max()) if nonfloor_rows.size else int(round(sample_row_lut))
        detected_boundary_rows.append(row_boundary)

    # 2. PyTorch V-LiDAR isolated timing loop
    for idx, img in enumerate(sample_imgs):
        t1 = time.perf_counter()
        _ = vl_pt.infer(img)
        pt_dt = (time.perf_counter() - t1) * 1000.0
        if idx > 0:
            pt_ms.append(pt_dt)

    # 3. Metric Depth Anything V2 isolated loop over the identical full frame set
    for idx, (img, row_boundary) in enumerate(zip(sample_imgs, detected_boundary_rows)):
        depth_map, da_dt = da_metric.infer_depth_and_latency(img)
        if idx > 0:
            da_ms.append(da_dt)
        v_probe = row_boundary * (h_img / H_LUT)
        u_int = int(round(np.clip(u_target, 0, w_img - 1)))
        v_int = int(round(np.clip(v_probe, 0, h_img - 1)))
        patch = depth_map[max(0, v_int - 2):min(h_img, v_int + 3), max(0, u_int - 2):min(w_img, u_int + 3)]
        z_med = float(np.median(patch))
        r_horiz, b_est = camera_z_to_horizontal_radial(z_med, u_target, v_probe, w_img, h_img)
        da_raw_z.append(z_med)
        da_horiz_r.append(r_horiz)
        da_bearings.append(b_est)

    def _lat_stats(samples: list[float]) -> dict:
        arr = np.asarray(samples, dtype=float)
        return {
            "n": int(arr.size),
            "mean_ms": round(float(np.mean(arr)), 2),
            "std_ms": round(float(np.std(arr, ddof=0)), 2),
            "p50_ms": round(float(np.percentile(arr, 50)), 2),
            "p95_ms": round(float(np.percentile(arr, 95)), 2),
        }

    return {
        "bag_id": bag_dir.name,
        "window_s": [start_s, end_s],
        "rgb_msgs": len(rgb_by_stamp),
        "scan_msgs": len(scan_by_stamp),
        "matched_pairs": len(matched_stamps),
        "image_hw": [h_img, w_img],
        "requested_bearing_deg": bearing_deg,
        "scan_bin_index": bin_idx,
        "scan_bin_bearing_deg": round(actual_bin_deg, 3),
        "probe_col_lut": u_lut,
        "median_boundary_row_lut": int(round(float(np.median(detected_boundary_rows)))),
        "target_pixel_uv": [round(u_target, 2), round(float(np.median(detected_boundary_rows)) * (h_img / H_LUT), 2)],
        "recorded_scan_median_m": round(float(np.median(scan_vals)), 4) if scan_vals else None,
        "replayed_vlidar_ov_raw_median_m": round(float(np.median(ov_vals)), 4) if ov_vals else None,
        "da_metric_optical_z_median_m": round(float(np.median(da_raw_z)), 4),
        "da_metric_horiz_radial_median_m": round(float(np.median(da_horiz_r)), 4),
        "da_metric_projected_bearing_deg": round(float(np.median(da_bearings)), 3),
        "isolated_steady_latency_ms": {
            "vlidar_openvino": _lat_stats(ov_ms),
            "vlidar_pytorch": _lat_stats(pt_ms),
            "da_v2_metric_indoor_small": _lat_stats(da_ms),
        },
        "effective_env": env_effective,
    }


def evaluate_static_sheet(sheet_path: Path, bags_root: Path, output_dir: Path) -> None:
    """Evaluate 15-row static_log.csv once field recordings are supplied (placeholder validator until Phase B)."""
    with sheet_path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    populated = [r for r in rows if r.get("bag_path", "").strip() and r.get("tape_radial_m", "").strip()]
    if not populated:
        print(f"No Phase B populated rows in {sheet_path} yet ({len(rows)} template rows verified).")
        return
    # Placeholder summary check for populated bags
    output_dir.mkdir(parents=True, exist_ok=True)
    print(f"Found {len(populated)}/{len(rows)} populated Phase B rows; ready for evaluation.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run-bag", type=Path, help="Run verification on one archived bag (excluded from paper tables)")
    parser.add_argument("--bearing-deg", type=float, default=0.0)
    parser.add_argument("--row-lut", type=float, default=220.0, help="LUT row index (0..255) for dry-run pixel probe")
    parser.add_argument("--sheet", type=Path, help="Path to populated static_log.csv for Phase B")
    parser.add_argument("--bags-root", type=Path, default=Path.home() / "data/bags")
    parser.add_argument("--output-dir", type=Path, default=ANALYSIS / "evidence")
    args = parser.parse_args()

    if args.dry_run_bag:
        report = dry_run_bag(args.dry_run_bag, args.bearing_deg, sample_row_lut=args.row_lut)
        print(json.dumps(report, indent=2))
    elif args.sheet:
        evaluate_static_sheet(args.sheet, args.bags_root, args.output_dir)
    else:
        parser.error("Provide --dry-run-bag or --sheet")


if __name__ == "__main__":
    main()
