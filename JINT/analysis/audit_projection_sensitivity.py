#!/usr/bin/env python3
"""Evaluate LUT pose sensitivity, pitch-band bounds, and nominal DWB stopping margins."""

import argparse
import csv
import math
from pathlib import Path

import numpy as np

W, H = 320, 256
FX, CX = 258.5994, 159.4597
FY, CY = 273.6966, 134.6184
H0 = 1.05
GAMMA0_DEG = 2.0
Y_MIN_SCAN = 120
V_MAX = 0.30
DECEL_LIM_X = 0.20  # magnitude of omo_r1.yaml decel_lim_x = -0.20 m/s^2


def projected_row_for_range(height_m: float, pitch_deg: float, radial_m: float, bearing_deg: float) -> float:
    """Continuous image row v (0..255 top-to-bottom) where planar target at radial_m intersects."""
    theta = math.radians(bearing_deg)
    forward_x = radial_m * math.cos(theta)
    ray_angle = math.atan2(height_m, forward_x) - math.radians(pitch_deg)
    return CY + FY * math.tan(ray_angle)


def bottom_row_radial_limit(height_m: float, pitch_deg: float, bearing_deg: float) -> float:
    """Ground radial range at bottom row (v = 255) along bearing_deg under separable projection."""
    phi_bot = math.atan2((H - 1) - CY, FY)
    angle = phi_bot + math.radians(pitch_deg)
    if angle <= 0.0:
        return math.inf
    return (height_m / math.tan(angle)) / math.cos(math.radians(bearing_deg))


def nominal_lut_estimate(true_radial_m: float, bearing_deg: float, dh_m: float, dgamma_deg: float) -> float:
    """Range output from stored LUT (H0=1.05 m, GAMMA0=2.0 deg) when actual mount is (H0+dh, GAMMA0+dgamma)."""
    theta = math.radians(bearing_deg)
    cos_t = math.cos(theta)
    forward_true = true_radial_m * cos_t
    phi_actual = math.atan2(H0 + dh_m, forward_true) - math.radians(GAMMA0_DEG + dgamma_deg)
    lut_angle = phi_actual + math.radians(GAMMA0_DEG)
    if lut_angle <= 0.0:
        return math.inf
    return (H0 / math.tan(lut_angle)) / cos_t


def build_pose_sensitivity_rows() -> list[dict]:
    """Generate pose-perturbation error rows across frontal and +/-20 deg targets."""
    targets = [
        ("frontal_2.5m", 2.5, 0.0),
        ("frontal_3.0m", 3.0, 0.0),
        ("frontal_4.0m", 4.0, 0.0),
        ("frontal_5.0m", 5.0, 0.0),
        ("left_20deg_3.0m", 3.0, 20.0),
        ("right_20deg_3.0m", 3.0, -20.0),
    ]
    perturbations = [
        ("height", -0.05, 0.0),
        ("height", -0.02, 0.0),
        ("height", -0.01, 0.0),
        ("height", 0.01, 0.0),
        ("height", 0.02, 0.0),
        ("height", 0.05, 0.0),
        ("pitch", 0.0, -2.0),
        ("pitch", 0.0, -1.0),
        ("pitch", 0.0, -0.5),
        ("pitch", 0.0, 0.5),
        ("pitch", 0.0, 1.0),
        ("pitch", 0.0, 2.0),
    ]
    rows = []
    for axis, dh_m, dg_deg in perturbations:
        act_h = H0 + dh_m
        act_g = GAMMA0_DEG + dg_deg
        r_min_center = bottom_row_radial_limit(act_h, act_g, 0.0)
        row_5m_center = projected_row_for_range(act_h, act_g, 5.0, 0.0)
        for target_id, r_true, bearing in targets:
            r_est = nominal_lut_estimate(r_true, bearing, dh_m, dg_deg)
            err = r_est - r_true
            rows.append({
                "perturbation_axis": axis,
                "dh_m": f"{dh_m:+.2f}",
                "dgamma_deg": f"{dg_deg:+.1f}",
                "actual_height_m": f"{act_h:.2f}",
                "actual_pitch_deg": f"{act_g:.1f}",
                "target_id": target_id,
                "true_radial_m": f"{r_true:.2f}",
                "bearing_deg": f"{bearing:+.1f}",
                "estimated_radial_m": f"{r_est:.4f}" if math.isfinite(r_est) else "inf",
                "signed_error_m": f"{err:+.4f}" if math.isfinite(err) else "inf",
                "error_pct": f"{100.0 * err / r_true:+.2f}" if math.isfinite(err) else "inf",
                "actual_bottom_row_min_center_m": f"{r_min_center:.4f}",
                "actual_5m_center_row_px": f"{row_5m_center:.2f}",
                "five_m_in_scan_band": "yes" if Y_MIN_SCAN <= row_5m_center <= (H - 1) else "no",
            })
    return rows


def build_pitch_redesign_rows() -> list[dict]:
    """Evaluate coupled mount+LUT pitch tradeoffs if camera pitch were recalibrated downward."""
    rows = []
    for pitch_deg in (2.0, 3.0, 4.0, 5.0, 8.0, 10.0, 12.0):
        r_min_c = bottom_row_radial_limit(H0, pitch_deg, 0.0)
        r_min_e = bottom_row_radial_limit(H0, pitch_deg, 31.5)
        row_5m = projected_row_for_range(H0, pitch_deg, 5.0, 0.0)
        row_218 = projected_row_for_range(H0, pitch_deg, 2.1777, 0.0)
        rows.append({
            "configured_pitch_deg": f"{pitch_deg:.1f}",
            "bottom_row_center_m": f"{r_min_c:.4f}",
            "bottom_row_edge_31p5deg_m": f"{r_min_e:.4f}",
            "row_5m_center_px": f"{row_5m:.2f}",
            "row_2p18m_center_px": f"{row_218:.2f}",
            "five_m_in_scan_band": "yes" if Y_MIN_SCAN <= row_5m <= (H - 1) else "no",
        })
    return rows


def build_braking_rows() -> list[dict]:
    """Compare idealized DWB deceleration travel plus single-channel latency against band widths."""
    d_brake = (V_MAX ** 2) / (2.0 * DECEL_LIM_X)
    t_brake = V_MAX / DECEL_LIM_X
    scenarios = [
        ("zero_extra_delay", 0.0),
        ("pilot2_median_confirm", 100.0),
        ("pilot1_median_confirm", 136.0),
        ("pilot1_p95_confirm", 368.0),
        ("fig9a_5m_marking_entry", 468.0),
    ]
    center_span = 5.00 - 2.18
    edge_span = 5.00 - 2.56
    rows = []
    for name, delay_ms in scenarios:
        d_delay = V_MAX * (delay_ms / 1000.0)
        d_total = d_delay + d_brake
        rows.append({
            "scenario": name,
            "v_max_m_s": f"{V_MAX:.2f}",
            "decel_lim_m_s2": f"{DECEL_LIM_X:.2f}",
            "nominal_brake_dist_m": f"{d_brake:.3f}",
            "nominal_brake_time_s": f"{t_brake:.2f}",
            "filter_delay_ms": f"{delay_ms:.1f}",
            "delay_travel_m": f"{d_delay:.3f}",
            "total_nominal_travel_m": f"{d_total:.3f}",
            "center_band_span_m": f"{center_span:.2f}",
            "center_remaining_span_m": f"{center_span - d_total:.3f}",
            "edge_band_span_m": f"{edge_span:.2f}",
            "edge_remaining_span_m": f"{edge_span - d_total:.3f}",
        })
    return rows


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    local_dir = Path(__file__).resolve().parent
    default_lut = local_dir if (local_dir / "distance_lut_2d.npy").is_file() else local_dir.parents[1] / "src/freespace_detection/scripts"
    parser.add_argument("--lut-dir", type=Path, default=default_lut)
    parser.add_argument("--output-dir", type=Path, default=local_dir if (local_dir / "distance_lut_2d.npy").is_file() else local_dir / "evidence")
    args = parser.parse_args()

    # Cross-check stored LUT centerline bound when available.
    lut_2d_path = args.lut_dir / "distance_lut_2d.npy"
    if lut_2d_path.is_file():
        lut_2d = np.load(lut_2d_path)
        stored_bot = float(lut_2d[H - 1, 159])
        analytic_bot = bottom_row_radial_limit(H0, GAMMA0_DEG, -0.102)
        if abs(stored_bot - bottom_row_radial_limit(H0, GAMMA0_DEG, 0.0)) > 1e-3:
            raise ValueError(f"LUT mismatch: stored {stored_bot} vs formula {analytic_bot}")

    pose_rows = build_pose_sensitivity_rows()
    pitch_rows = build_pitch_redesign_rows()
    brake_rows = build_braking_rows()
    write_csv(args.output_dir / "projection_pose_sensitivity.csv", pose_rows)
    write_csv(args.output_dir / "projection_pitch_tradeoff.csv", pitch_rows)
    write_csv(args.output_dir / "kinematic_braking_margins.csv", brake_rows)
    print(f"Wrote {len(pose_rows)} pose rows, {len(pitch_rows)} pitch rows, {len(brake_rows)} braking rows to {args.output_dir}")


if __name__ == "__main__":
    main()
