#!/usr/bin/env python3
"""Evaluate static GT range accuracy, empty-floor FPR, and End-to-End CPU latency
for V-LiDAR vs. Depth Anything V2 Metric Indoor Small vs. MiDaS v2.1 Small.

Key design guarantees (aligned with JINT 2026-12-02 baseline plan):
1. Zero V-LiDAR circularity: MDE baselines read depth from pre-registered,
   independent target ROIs (explicit JSON/CSV/CLI bounds or purely nominal
   geometry fallback), never from V-LiDAR floor masks or tape measurements.
2. Common horizontal radial frame: all optical-axis depths Z_c (m) are rotated
   by camera downward pitch (gamma = 2.0 deg) to horizontal planar radial r (m)
   centered directly beneath the camera lens, matching tape_radial_m.
3. Matched CPU backends & End-to-End 141ch scan latency: measures both pure
   model inference and full RGB -> 141ch LaserScan projection latency in
   isolated per-model loops under identical CPU thread limits (PyTorch +
   OpenVINO FP16 for both V-LiDAR and MiDaS v2.1 Small).
4. Independent-unit statistics: placement-level medians/IQRs and condition/
   overall Bias, MAE, RMSE, SD computed over independent placements (n=3 per
   condition, n=15 overall), plus empty reflective-floor <=5.0 m FPR.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from importlib.metadata import PackageNotFoundError, version
import json
import math
from pathlib import Path
import statistics
import sys
import time
from typing import Any

ANALYSIS = Path(__file__).resolve().parent
ROOT = ANALYSIS.parents[1]
if str(ROOT / "experiments") not in sys.path:
    sys.path.insert(0, str(ROOT / "experiments"))

# Calibrated LUT / camera intrinsics (320x256 LUT grid scaled from 640x480 calibration)
W_LUT, H_LUT = 320, 256
FX_LUT, CX_LUT = 258.5994, 159.4597
FY_LUT, CY_LUT = 273.6966, 134.6184
H_CAM_M = 1.05
GAMMA_DEG = 2.0
GAMMA_RAD = math.radians(GAMMA_DEG)

# Deployed 141-channel ROS LaserScan geometry (-35 deg right .. +35 deg left, 0.5 deg step)
NUM_CHANNELS = 141
ANGLE_MIN_DEG = -35.0
ANGLE_MAX_DEG = 35.0
ANGLE_STEP_DEG = 0.5

# Evaluation range bands
COMMON_RANGE_MIN_M = 0.1
COMMON_RANGE_MAX_M = 10.0
NAV2_MARKING_MAX_M = 5.0
DEFAULT_OBS_MIN_Z_M = 0.08
DEFAULT_OBS_MAX_Z_M = 1.20


@dataclass(frozen=True)
class TargetROI:
    """Pre-registered pixel ROI on the original RGB image (inclusive bounds)."""

    u_min: int
    u_max: int
    v_min: int
    v_max: int
    u_center: float
    v_center: float
    roi_source: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "u_min": self.u_min,
            "u_max": self.u_max,
            "v_min": self.v_min,
            "v_max": self.v_max,
            "u_center": round(self.u_center, 2),
            "v_center": round(self.v_center, 2),
            "roi_source": self.roi_source,
        }


# ==============================================================================
# Pure Geometry, Calibration, Filter, Aggregation, and LaTeX Helpers (stdlib)
# ==============================================================================


def camera_z_to_horizontal_radial(
    z_c: float,
    u_px: float,
    v_px: float,
    width: int,
    height: int,
    gamma_rad: float = GAMMA_RAD,
) -> tuple[float, float]:
    """Convert optical-axis depth Z_c (m) at pixel (u_px, v_px) to horizontal
    planar radial distance r (m) and ROS bearing (deg, +left / -right).
    """
    fx = FX_LUT * (width / W_LUT)
    cx = CX_LUT * (width / W_LUT)
    fy = FY_LUT * (height / H_LUT)
    cy = CY_LUT * (height / H_LUT)
    x_norm = (u_px - cx) / fx
    y_norm = (v_px - cy) / fy
    # Pinhole camera coords: X_c right, Y_c down, Z_c forward
    x_c = z_c * x_norm
    y_c = z_c * y_norm
    # Rotate downward camera pitch gamma_rad around X_c into level floor frame
    x_forward = z_c * math.cos(gamma_rad) - y_c * math.sin(gamma_rad)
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


def nominal_floor_contact_pixel(
    nominal_radial_m: float,
    bearing_deg: float,
    width: int,
    height: int,
    h_cam_m: float = H_CAM_M,
    gamma_rad: float = GAMMA_RAD,
) -> tuple[float, float]:
    """Project a nominal ground-plane target (r, bearing_deg) to image pixel (u, v).

    Uses ONLY the nominal placement geometry (never tape_radial_m or V-LiDAR output).
    """
    fx = FX_LUT * (width / W_LUT)
    cx = CX_LUT * (width / W_LUT)
    fy = FY_LUT * (height / H_LUT)
    cy = CY_LUT * (height / H_LUT)
    theta_img = -math.radians(bearing_deg)
    x_forward = max(1e-3, nominal_radial_m * math.cos(theta_img))
    phi = math.atan2(h_cam_m, x_forward) - gamma_rad
    u_px = cx + fx * math.tan(theta_img)
    v_px = cy + fy * math.tan(phi)
    return u_px, v_px


def _clip_int(val: float, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(round(val))))


def parse_cli_roi(roi_str: str, width: int, height: int) -> TargetROI:
    """Parse --roi 'u_min,v_min,u_max,v_max' into a clamped TargetROI."""
    parts = [float(p.strip()) for p in roi_str.split(",")]
    if len(parts) != 4:
        raise ValueError(f"--roi must have 4 comma-separated numbers (u_min,v_min,u_max,v_max), got: {roi_str}")
    u0, v0, u1, v1 = parts
    if u1 < u0:
        u0, u1 = u1, u0
    if v1 < v0:
        v0, v1 = v1, v0
    u_min = _clip_int(u0, 0, width - 1)
    u_max = _clip_int(u1, 0, width - 1)
    v_min = _clip_int(v0, 0, height - 1)
    v_max = _clip_int(v1, 0, height - 1)
    return TargetROI(
        u_min=u_min,
        u_max=u_max,
        v_min=v_min,
        v_max=v_max,
        u_center=0.5 * (u_min + u_max),
        v_center=0.5 * (v_min + v_max),
        roi_source="cli_explicit_roi",
    )


def resolve_target_roi(
    *,
    scene_id: str,
    width: int,
    height: int,
    bearing_deg: float,
    nominal_radial_m: float | None = None,
    roi_map: dict[str, dict[str, Any]] | None = None,
    csv_row: dict[str, str] | None = None,
    explicit_row_lut: float | None = None,
    half_w_px: int = 6,
    above_contact_px: int = 12,
) -> TargetROI:
    """Resolve an independent target ROI without ever referencing V-LiDAR or tape GT.

    Priority:
      1. Explicit entry for `scene_id` in `--roi-json`
      2. Explicit `roi_u_min, roi_u_max, roi_v_min, roi_v_max` columns in CSV row
      3. Explicit `explicit_row_lut` (used in `--dry-run-bag`) + `bearing_deg`
      4. Purely nominal geometry fallback from `(nominal_radial_m, bearing_deg)`
    """
    # 1. ROI JSON lookup
    if roi_map and scene_id in roi_map:
        entry = roi_map[scene_id]
        if all(k in entry and entry[k] is not None for k in ("u_min", "u_max", "v_min", "v_max")):
            u_min = _clip_int(float(entry["u_min"]), 0, width - 1)
            u_max = _clip_int(float(entry["u_max"]), 0, width - 1)
            v_min = _clip_int(float(entry["v_min"]), 0, height - 1)
            v_max = _clip_int(float(entry["v_max"]), 0, height - 1)
            return TargetROI(
                u_min=min(u_min, u_max),
                u_max=max(u_min, u_max),
                v_min=min(v_min, v_max),
                v_max=max(v_min, v_max),
                u_center=0.5 * (u_min + u_max),
                v_center=0.5 * (v_min + v_max),
                roi_source="roi_json_box",
            )
        if all(k in entry and entry[k] is not None for k in ("u_px", "v_px")):
            uc = float(entry["u_px"])
            vc = float(entry["v_px"])
            hw = int(entry.get("half_w", 2))
            hh = int(entry.get("half_h", 2))
            return TargetROI(
                u_min=_clip_int(uc - hw, 0, width - 1),
                u_max=_clip_int(uc + hw, 0, width - 1),
                v_min=_clip_int(vc - hh, 0, height - 1),
                v_max=_clip_int(vc + hh, 0, height - 1),
                u_center=max(0.0, min(float(width - 1), uc)),
                v_center=max(0.0, min(float(height - 1), vc)),
                roi_source="roi_json_point",
            )

    # 2. CSV explicit ROI columns
    if csv_row and all(csv_row.get(k, "").strip() for k in ("roi_u_min", "roi_u_max", "roi_v_min", "roi_v_max")):
        u_min = _clip_int(float(csv_row["roi_u_min"]), 0, width - 1)
        u_max = _clip_int(float(csv_row["roi_u_max"]), 0, width - 1)
        v_min = _clip_int(float(csv_row["roi_v_min"]), 0, height - 1)
        v_max = _clip_int(float(csv_row["roi_v_max"]), 0, height - 1)
        return TargetROI(
            u_min=min(u_min, u_max),
            u_max=max(u_min, u_max),
            v_min=min(v_min, v_max),
            v_max=max(v_min, v_max),
            u_center=0.5 * (u_min + u_max),
            v_center=0.5 * (v_min + v_max),
            roi_source="csv_explicit_roi",
        )

    # 3. Explicit LUT row (for dry-run verification without V-LiDAR mask)
    if explicit_row_lut is not None:
        u_c = bearing_to_image_col(bearing_deg, width)
        v_c = explicit_row_lut * (height / H_LUT)
        return TargetROI(
            u_min=_clip_int(u_c - 2, 0, width - 1),
            u_max=_clip_int(u_c + 2, 0, width - 1),
            v_min=_clip_int(v_c - 2, 0, height - 1),
            v_max=_clip_int(v_c + 2, 0, height - 1),
            u_center=max(0.0, min(float(width - 1), u_c)),
            v_center=max(0.0, min(float(height - 1), v_c)),
            roi_source="cli_row_lut_fixed",
        )

    # 4. Nominal geometry fallback (lower front face just above projected nominal floor contact)
    if nominal_radial_m is not None and nominal_radial_m > 0:
        u_c, v_contact = nominal_floor_contact_pixel(nominal_radial_m, bearing_deg, width, height)
        scale = height / 480.0
        hw = max(2, int(round(half_w_px * scale)))
        ah = max(4, int(round(above_contact_px * scale)))
        v_max = _clip_int(v_contact - 1, 0, height - 1)
        v_min = _clip_int(v_contact - ah, 0, height - 1)
        return TargetROI(
            u_min=_clip_int(u_c - hw, 0, width - 1),
            u_max=_clip_int(u_c + hw, 0, width - 1),
            v_min=min(v_min, v_max),
            v_max=max(v_min, v_max),
            u_center=max(0.0, min(float(width - 1), u_c)),
            v_center=0.5 * (v_min + v_max),
            roi_source="nominal_geometry_fallback",
        )

    raise ValueError(f"{scene_id}: no explicit ROI and no nominal_radial_m available")


def fit_affine_inverse_depth(
    disparities: list[float],
    true_z_c_m: list[float],
) -> tuple[float, float, float]:
    """Fit 1 / Z_c = s * disp + t via OLS on held-out calibration points.

    Returns (scale_s, shift_t, rmse_m_on_calib).
    """
    pts = [
        (float(d), float(z))
        for d, z in zip(disparities, true_z_c_m)
        if math.isfinite(d) and math.isfinite(z) and z > 0.05
    ]
    if len(pts) < 2:
        raise ValueError("Need at least 2 valid calibration points to fit affine inverse-depth scale.")
    xs = [p[0] for p in pts]
    ys = [1.0 / p[1] for p in pts]
    n = float(len(pts))
    x_bar = sum(xs) / n
    y_bar = sum(ys) / n
    s_xx = sum((x - x_bar) ** 2 for x in xs)
    if s_xx <= 1e-12:
        raise ValueError("Calibration disparities have zero variance; use at least two distinct distances.")
    s_xy = sum((x - x_bar) * (y - y_bar) for x, y in zip(xs, ys))
    scale_s = s_xy / s_xx
    shift_t = y_bar - scale_s * x_bar

    sq_errs = []
    for d, z in pts:
        z_hat = apply_affine_inverse_depth_scalar(d, scale_s, shift_t)
        if math.isfinite(z_hat):
            sq_errs.append((z_hat - z) ** 2)
    rmse_m = math.sqrt(sum(sq_errs) / len(sq_errs)) if sq_errs else float("nan")
    return float(scale_s), float(shift_t), float(rmse_m)


def apply_affine_inverse_depth_scalar(disp: float, scale_s: float, shift_t: float) -> float:
    """Convert a single disparity value to optical-axis metric depth Z_c (m)."""
    if not math.isfinite(disp):
        return float("nan")
    inv_z = scale_s * disp + shift_t
    if not math.isfinite(inv_z) or inv_z <= 1e-4:
        return float("inf")
    return 1.0 / inv_z


def classify_range_validity(
    range_m: float,
    range_min_m: float = COMMON_RANGE_MIN_M,
    range_max_m: float = COMMON_RANGE_MAX_M,
) -> tuple[bool, str]:
    """Validate a predicted range against the common [0.1, 10.0] m evaluation band."""
    if not math.isfinite(range_m):
        return False, "nonfinite"
    if range_m < range_min_m:
        return False, "below_range_min"
    if range_m > range_max_m:
        return False, "above_range_max"
    return True, "ok"


def _percentile_sorted(vals: list[float], p: float) -> float:
    """Linear-interpolated percentile matching numpy.percentile defaults."""
    if not vals:
        return float("nan")
    if len(vals) == 1:
        return vals[0]
    k = (len(vals) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return vals[int(k)]
    return vals[f] + (vals[c] - vals[f]) * (k - f)


def summarize_latency_samples(samples_ms: list[float]) -> dict[str, Any]:
    """Summarize steady-state frame latency samples (ms)."""
    clean = sorted(float(x) for x in samples_ms if math.isfinite(x))
    if not clean:
        return {"n": 0, "mean_ms": None, "std_ms": None, "p50_ms": None, "p95_ms": None}
    n = len(clean)
    mean_v = sum(clean) / n
    var_v = sum((x - mean_v) ** 2 for x in clean) / n  # population std, matches np.std(ddof=0)
    return {
        "n": n,
        "mean_ms": round(mean_v, 2),
        "std_ms": round(math.sqrt(var_v), 2),
        "p50_ms": round(_percentile_sorted(clean, 50.0), 2),
        "p95_ms": round(_percentile_sorted(clean, 95.0), 2),
    }


def summarize_placements(frame_rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Aggregate frame-level records into per-(scene_id, method) placement summaries."""
    groups: dict[tuple[str, str], list[dict[str, Any]]] = {}
    for row in frame_rows:
        key = (str(row["scene_id"]), str(row["method"]))
        groups.setdefault(key, []).append(row)

    summaries: list[dict[str, Any]] = []
    for (scene_id, method), rows in sorted(groups.items()):
        meta = rows[0]
        tape_m = float(meta["tape_radial_m"])
        valid_vals = sorted(
            float(r["range_m"]) for r in rows if int(r["valid"]) == 1 and math.isfinite(float(r["range_m"]))
        )
        total_n = len(rows)
        valid_n = len(valid_vals)
        valid_pct = (100.0 * valid_n / total_n) if total_n > 0 else 0.0
        if valid_n > 0:
            med = _percentile_sorted(valid_vals, 50.0)
            q25 = _percentile_sorted(valid_vals, 25.0)
            q75 = _percentile_sorted(valid_vals, 75.0)
            iqr = q75 - q25
            signed_err = med - tape_m
            abs_err = abs(signed_err)
            missing_reason = ""
        else:
            med = q25 = q75 = iqr = signed_err = abs_err = float("nan")
            reasons = sorted({str(r.get("invalid_reason", "unknown")) for r in rows if int(r["valid"]) == 0})
            missing_reason = ";".join(reasons) or "no_valid_frames"

        summaries.append(
            {
                "scene_id": scene_id,
                "nominal_radial_m": float(meta["nominal_radial_m"]),
                "bearing_deg": float(meta["bearing_deg"]),
                "independent_placement": int(meta["independent_placement"]),
                "tape_radial_m": tape_m,
                "method": method,
                "roi_source": str(meta.get("roi_source", "")),
                "valid_frames": valid_n,
                "total_frames": total_n,
                "valid_rate_pct": round(valid_pct, 2),
                "median_m": round(med, 4) if math.isfinite(med) else "",
                "iqr_m": round(iqr, 4) if math.isfinite(iqr) else "",
                "signed_error_m": round(signed_err, 4) if math.isfinite(signed_err) else "",
                "abs_error_m": round(abs_err, 4) if math.isfinite(abs_err) else "",
                "missing_reason": missing_reason,
            }
        )
    return summaries


def summarize_conditions(placement_rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Aggregate placement-level summaries by (condition, method) and (overall, method).

    The independent statistical unit is the placement (n=3 per condition, n=15 overall).
    """
    by_cond: dict[tuple[str, float, float, str], list[dict[str, Any]]] = {}
    by_method: dict[str, list[dict[str, Any]]] = {}

    for row in placement_rows:
        nom = float(row["nominal_radial_m"])
        brg = float(row["bearing_deg"])
        cond_label = f"{nom:.2f}m_{brg:+.0f}deg"
        method = str(row["method"])
        by_cond.setdefault((cond_label, nom, brg, method), []).append(row)
        by_method.setdefault(method, []).append(row)

    def _agg(cond_label: str, nom: Any, brg: Any, method: str, rows: list[dict[str, Any]]) -> dict[str, Any]:
        total_p = len(rows)
        valid_errs = [float(r["signed_error_m"]) for r in rows if r["signed_error_m"] != ""]
        valid_iqrs = [float(r["iqr_m"]) * 100.0 for r in rows if r["iqr_m"] != ""]
        valid_p = len(valid_errs)
        sum_vf = sum(int(r["valid_frames"]) for r in rows)
        sum_tf = sum(int(r["total_frames"]) for r in rows)
        frame_valid_pct = (100.0 * sum_vf / sum_tf) if sum_tf > 0 else 0.0

        if valid_p > 0:
            bias = sum(valid_errs) / valid_p
            mae = sum(abs(e) for e in valid_errs) / valid_p
            rmse = math.sqrt(sum(e * e for e in valid_errs) / valid_p)
            sd = statistics.stdev(valid_errs) if valid_p >= 2 else 0.0
            med_iqr_cm = statistics.median(valid_iqrs) if valid_iqrs else float("nan")
        else:
            bias = mae = rmse = sd = med_iqr_cm = float("nan")

        return {
            "condition": cond_label,
            "nominal_radial_m": nom,
            "bearing_deg": brg,
            "method": method,
            "n_placements_valid": valid_p,
            "n_placements_total": total_p,
            "frame_valid_rate_pct": round(frame_valid_pct, 2),
            "mean_bias_m": round(bias, 4) if math.isfinite(bias) else "",
            "mae_m": round(mae, 4) if math.isfinite(mae) else "",
            "rmse_m": round(rmse, 4) if math.isfinite(rmse) else "",
            "error_sd_m": round(sd, 4) if math.isfinite(sd) else "",
            "median_within_iqr_cm": round(med_iqr_cm, 2) if math.isfinite(med_iqr_cm) else "",
        }

    out: list[dict[str, Any]] = []
    for (cond_label, nom, brg, method), rows in sorted(by_cond.items(), key=lambda kv: (kv[0][1], kv[0][2], kv[0][3])):
        out.append(_agg(cond_label, nom, brg, method, rows))
    for method, rows in sorted(by_method.items()):
        out.append(_agg("ALL_CONDITIONS", "", "", method, rows))
    return out


def compute_empty_floor_fpr(
    ros_scan_frames: list[list[float]],
    populated_bins: list[int],
    thresholds_m: tuple[float, ...] = (5.0, 4.0),
) -> dict[str, Any]:
    """Compute frame-level and channel-level False Positive Rates on an obstacle-free floor clip."""
    n_frames = len(ros_scan_frames)
    n_bins = len(populated_bins)
    res: dict[str, Any] = {
        "n_frames": n_frames,
        "n_populated_bins": n_bins,
        "total_channel_samples": n_frames * n_bins,
    }
    if n_frames == 0 or n_bins == 0:
        for thr in thresholds_m:
            tag = f"le_{thr:.1f}m".replace(".", "p")
            res[f"frame_fpr_{tag}_pct"] = None
            res[f"channel_fpr_{tag}_pct"] = None
            res[f"min_false_range_{tag}_m"] = None
        return res

    for thr in thresholds_m:
        tag = f"le_{thr:.1f}m".replace(".", "p")
        fp_frames = 0
        fp_channels = 0
        min_r = float("inf")
        for scan in ros_scan_frames:
            frame_hit = False
            for b in populated_bins:
                r = float(scan[b])
                if math.isfinite(r) and COMMON_RANGE_MIN_M <= r <= thr:
                    fp_channels += 1
                    frame_hit = True
                    if r < min_r:
                        min_r = r
            if frame_hit:
                fp_frames += 1
        res[f"frame_fpr_{tag}_pct"] = round(100.0 * fp_frames / n_frames, 2)
        res[f"channel_fpr_{tag}_pct"] = round(100.0 * fp_channels / (n_frames * n_bins), 2)
        res[f"min_false_range_{tag}_m"] = round(min_r, 4) if math.isfinite(min_r) else None
    return res


def render_latex_tables(
    condition_rows: list[dict[str, Any]],
    latency_rows: list[dict[str, Any]] | None = None,
    fpr_rows: list[dict[str, Any]] | None = None,
) -> str:
    """Render Springer Booktabs LaTeX tables from aggregated Phase B summaries."""
    def _esc(s: str) -> str:
        return s.replace("_", r"\_")

    def _fmt(v: Any, digits: int = 3) -> str:
        if v == "" or v is None:
            return "--"
        return f"{float(v):.{digits}f}"

    lines: list[str] = []
    # Table A: Overall Accuracy across independent placements
    overall = [r for r in condition_rows if r["condition"] == "ALL_CONDITIONS"]
    lines.extend([
        "% Auto-generated by JINT/analysis/eval_static_gt_baselines.py",
        r"\begin{table}[htbp]",
        r"\caption{Static ground-truth range accuracy across independent flat-target placements ($0.1$--$10\m$ common band; independent unit = placement median minus tape radial distance).}\label{tab:static-gt-accuracy}",
        r"\centering\small",
        r"\setlength{\tabcolsep}{4pt}",
        r"\begin{tabular}{@{}lrrrrrr@{}}",
        r"\toprule",
        r"Method & Valid pl. & Bias (m) & MAE (m) & RMSE (m) & SD (m) & Med.\ IQR (cm) \\",
        r"\midrule",
    ])
    for r in overall:
        lines.append(
            f"{_esc(str(r['method']))} & {r['n_placements_valid']}/{r['n_placements_total']} "
            f"& {_fmt(r['mean_bias_m'], 3)} & {_fmt(r['mae_m'], 3)} "
            f"& {_fmt(r['rmse_m'], 3)} & {_fmt(r['error_sd_m'], 3)} "
            f"& {_fmt(r['median_within_iqr_cm'], 2)} \\\\"
        )
    lines.extend([r"\bottomrule", r"\end{tabular}", r"\end{table}", ""])

    # Table B: End-to-End CPU Latency
    if latency_rows:
        lines.extend([
            r"\begin{table}[htbp]",
            r"\caption{Offline onboard CPU latency on matched static-benchmark RGB frames (warmup frame~0 omitted; separated into pure inference vs.\ End-to-End 141-channel \texttt{LaserScan} projection).}\label{tab:static-gt-latency}",
            r"\centering\small",
            r"\setlength{\tabcolsep}{4pt}",
            r"\begin{tabular}{@{}llrrrrr@{}}",
            r"\toprule",
            r"Method & Backend & $N$ & Infer mean (ms) & E2E mean (ms) & E2E p50 (ms) & E2E p95 (ms) \\",
            r"\midrule",
        ])
        for r in latency_rows:
            lines.append(
                f"{_esc(str(r['method']))} & {_esc(str(r['backend']))} & {r['n']} "
                f"& {_fmt(r['infer_mean_ms'], 2)} & {_fmt(r['e2e_mean_ms'], 2)} "
                f"& {_fmt(r['e2e_p50_ms'], 2)} & {_fmt(r['e2e_p95_ms'], 2)} \\\\"
            )
        lines.extend([r"\bottomrule", r"\end{tabular}", r"\end{table}", ""])

    # Table C: Empty reflective-floor FPR
    if fpr_rows:
        lines.extend([
            r"\begin{table}[htbp]",
            r"\caption{False positive rate on the obstacle-free reflective floor clip across populated FOV channels.}\label{tab:empty-floor-fpr}",
            r"\centering\small",
            r"\setlength{\tabcolsep}{4pt}",
            r"\begin{tabular}{@{}lrrrr@{}}",
            r"\toprule",
            r"Method & Frames & Frame FPR $\le5\m$ (\%) & Channel FPR $\le5\m$ (\%) & Min false range (m) \\",
            r"\midrule",
        ])
        for r in fpr_rows:
            lines.append(
                f"{_esc(str(r['method']))} & {r['n_frames']} "
                f"& {_fmt(r['frame_fpr_le_5p0m_pct'], 2)} & {_fmt(r['channel_fpr_le_5p0m_pct'], 2)} "
                f"& {_fmt(r['min_false_range_le_5p0m_m'], 3)} \\\\"
            )
        lines.extend([r"\bottomrule", r"\end{tabular}", r"\end{table}", ""])

    return "\n".join(lines)


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def generate_roi_template(sheet_path: Path, out_path: Path, width: int = 640, height: int = 480) -> None:
    """Scaffold a pre-registered ROI JSON from static_log.csv using nominal geometry.

    Operators should inspect the recorded RGB frame BEFORE running inference and
    verify/adjust each placement's (u_min, u_max, v_min, v_max) box on the lower
    front face of the flat floor-contact target.
    """
    with sheet_path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    template: dict[str, Any] = {
        "_instructions": (
            "Pre-register exact pixel bounds (u_min, u_max, v_min, v_max) on the lower front face "
            "of the flat target in each placement's RGB image BEFORE inspecting any model output. "
            "Initial values below are nominal pinhole projections for convenience only."
        ),
        "_image_wh": [width, height],
        "placements": {},
    }
    for r in rows:
        sid = r.get("scene_id", "").strip()
        if not sid:
            continue
        nom = float(r["nominal_radial_m"])
        brg = float(r["bearing_deg"])
        roi = resolve_target_roi(
            scene_id=sid,
            width=width,
            height=height,
            bearing_deg=brg,
            nominal_radial_m=nom,
        )
        template["placements"][sid] = {
            "nominal_radial_m": nom,
            "bearing_deg": brg,
            "u_min": roi.u_min,
            "u_max": roi.u_max,
            "v_min": roi.v_min,
            "v_max": roi.v_max,
            "verified_by_author": False,
        }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(template, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote pre-registered ROI template ({len(template['placements'])} placements) to {out_path}")


# ==============================================================================
# Runtime / NumPy / ROS / Model Components (lazy-imported for portability)
# ==============================================================================


class TemporalScanFilter:
    """Exact offline replica of deployed floor_detector.py temporal EMA + 2-frame filter."""

    def __init__(
        self,
        num_channels: int = NUM_CHANNELS,
        alpha: float = 0.6,
        obs_persist_frames: int = 2,
        clear_persist_frames: int = 2,
        pre_screen_range: tuple[float, float] | None = None,
    ):
        import numpy as np

        self.np = np
        self.num_channels = num_channels
        self.alpha = alpha
        self.obs_persist_frames = obs_persist_frames
        self.clear_persist_frames = clear_persist_frames
        self.pre_screen_range = pre_screen_range
        self.reset()

    def reset(self) -> None:
        np = self.np
        self.filtered_dist = np.full(self.num_channels, float("inf"), dtype=np.float32)
        self.obs_counter = np.zeros(self.num_channels, dtype=int)
        self.inf_counter = np.zeros(self.num_channels, dtype=int)

    def step(self, raw_dist):
        np = self.np
        arr = np.asarray(raw_dist, dtype=np.float32).copy()
        if self.pre_screen_range is not None:
            rmin, rmax = self.pre_screen_range
            out_of_band = (~np.isfinite(arr)) | (arr < rmin) | (arr > rmax)
            arr[out_of_band] = float("inf")

        raw_finite = np.isfinite(arr)
        prev_finite = np.isfinite(self.filtered_dist)

        self.obs_counter[raw_finite] += 1
        self.obs_counter[~raw_finite] = 0
        self.inf_counter[~raw_finite] += 1
        self.inf_counter[raw_finite] = 0

        both_finite = raw_finite & prev_finite
        self.filtered_dist[both_finite] = (
            self.alpha * arr[both_finite] + (1.0 - self.alpha) * self.filtered_dist[both_finite]
        )

        new_confirmed = (~prev_finite) & (self.obs_counter >= self.obs_persist_frames)
        self.filtered_dist[new_confirmed] = arr[new_confirmed]

        to_clear = prev_finite & (self.inf_counter >= self.clear_persist_frames)
        self.filtered_dist[to_clear] = float("inf")

        still_inf = (~prev_finite) & (~new_confirmed)
        self.filtered_dist[still_inf] = float("inf")
        return self.filtered_dist.copy()


class DepthToLaserScanProjector:
    """Vectorized projector from dense metric optical-axis depth Z_c (m) to ROS 141ch LaserScan."""

    def __init__(
        self,
        height: int,
        width: int,
        h_cam_m: float = H_CAM_M,
        gamma_rad: float = GAMMA_RAD,
        obs_min_z_m: float = DEFAULT_OBS_MIN_Z_M,
        obs_max_z_m: float = DEFAULT_OBS_MAX_Z_M,
    ):
        import numpy as np

        self.np = np
        self.height = height
        self.width = width
        self.h_cam_m = h_cam_m
        self.cos_g = math.cos(gamma_rad)
        self.sin_g = math.sin(gamma_rad)
        self.obs_min_z_m = obs_min_z_m
        self.obs_max_z_m = obs_max_z_m

        fx = FX_LUT * (width / W_LUT)
        cx = CX_LUT * (width / W_LUT)
        fy = FY_LUT * (height / H_LUT)
        cy = CY_LUT * (height / H_LUT)
        u_grid = np.arange(width, dtype=np.float32)[None, :]
        v_grid = np.arange(height, dtype=np.float32)[:, None]
        self.x_norm = (u_grid - np.float32(cx)) / np.float32(fx)
        self.y_norm = (v_grid - np.float32(cy)) / np.float32(fy)

    def project(self, depth_z_m):
        """Project HxW metric Z_c (m) array to 141-channel ROS-order LaserScan ranges (m)."""
        np = self.np
        z = np.asarray(depth_z_m, dtype=np.float32)
        x_c = z * self.x_norm
        y_c = z * self.y_norm
        x_fwd = z * np.float32(self.cos_g) - y_c * np.float32(self.sin_g)
        y_down = y_c * np.float32(self.cos_g) + z * np.float32(self.sin_g)
        z_above = np.float32(self.h_cam_m) - y_down
        y_left = -x_c
        r_horiz = np.hypot(x_fwd, y_left)

        valid = (
            np.isfinite(z)
            & (z > 0.05)
            & (x_fwd > 0.05)
            & (z_above >= self.obs_min_z_m)
            & (z_above <= self.obs_max_z_m)
            & (r_horiz >= COMMON_RANGE_MIN_M)
            & (r_horiz <= COMMON_RANGE_MAX_M)
        )
        scan_ros = np.full(NUM_CHANNELS, np.inf, dtype=np.float32)
        if not np.any(valid):
            return scan_ros

        bearings_deg = np.degrees(np.arctan2(y_left[valid], x_fwd[valid]))
        bins = np.rint((bearings_deg - ANGLE_MIN_DEG) / ANGLE_STEP_DEG).astype(np.int32)
        in_fov = (bins >= 0) & (bins < NUM_CHANNELS)
        if np.any(in_fov):
            np.minimum.at(scan_ros, bins[in_fov], r_horiz[valid][in_fov])
        return scan_ros


def decode_image_bgr(msg):
    """Decode ROS Image payload into BGR uint8 array."""
    import cv2
    import numpy as np

    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    enc = msg.encoding.lower()
    if enc == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == "bgr8":
        return arr.copy()
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


def load_matched_bag_frames(
    bag_dir: Path,
    start_s: float = 2.0,
    end_s: float = 7.0,
    warmup_before_s: float = 0.0,
) -> tuple[list[int], list[Any], list[Any], int]:
    """Load acquisition-matched (RGB, /scan) pairs from a SQLite rosbag2 directory.

    If warmup_before_s > 0, also loads frames in [max(0, start_s - warmup_before_s), start_s)
    so stateful filters warm up before the evaluation window; returns `eval_start_idx`.
    """
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, LaserScan
    from bag_sqlite import bag_messages, bag_metadata
    from scan_recorder_timing import IMAGE, SCAN, header_timestamp

    info = bag_metadata(bag_dir)
    t_origin = info["starting_time"]["nanoseconds_since_epoch"]
    load_start_s = max(0.0, start_s - warmup_before_s)
    window = (t_origin + int(load_start_s * 1e9), t_origin + int(end_s * 1e9))
    eval_start_ns = t_origin + int(start_s * 1e9)

    rgb_by_stamp: dict[int, tuple[int, Any]] = {}
    scan_by_stamp: dict[int, Any] = {}
    for rec_ts, topic, payload in bag_messages(bag_dir, info, (IMAGE, SCAN), window):
        stamp = header_timestamp(payload)
        if stamp <= 0:
            continue
        if topic == IMAGE and stamp not in rgb_by_stamp:
            rgb_by_stamp[stamp] = (rec_ts, deserialize_message(payload, Image))
        elif topic == SCAN and stamp not in scan_by_stamp:
            scan_by_stamp[stamp] = deserialize_message(payload, LaserScan)

    matched = sorted(set(rgb_by_stamp) & set(scan_by_stamp))
    if not matched:
        raise RuntimeError(f"{bag_dir}: no matched RGB-/scan acquisition stamps in [{load_start_s}, {end_s}) s")

    imgs = [decode_image_bgr(rgb_by_stamp[s][1]) for s in matched]
    scans = [scan_by_stamp[s] for s in matched]
    eval_start_idx = 0
    for i, s in enumerate(matched):
        if rgb_by_stamp[s][0] >= eval_start_ns:
            eval_start_idx = i
            break
    else:
        eval_start_idx = len(matched)
    return matched, imgs, scans, eval_start_idx


def load_rgb_only_bag_frames(
    bag_dir: Path,
    start_s: float = 2.0,
    end_s: float = 7.0,
    warmup_before_s: float = 1.0,
) -> tuple[list[int], list[Any], int]:
    """Load RGB frames (even if /scan is absent) for empty-floor FPR or calibration clips."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from bag_sqlite import bag_messages, bag_metadata
    from scan_recorder_timing import IMAGE, header_timestamp

    info = bag_metadata(bag_dir)
    t_origin = info["starting_time"]["nanoseconds_since_epoch"]
    load_start_s = max(0.0, start_s - warmup_before_s)
    window = (t_origin + int(load_start_s * 1e9), t_origin + int(end_s * 1e9))
    eval_start_ns = t_origin + int(start_s * 1e9)

    stamps: list[int] = []
    imgs: list[Any] = []
    rec_times: list[int] = []
    seen: set[int] = set()
    for rec_ts, _, payload in bag_messages(bag_dir, info, (IMAGE,), window):
        stamp = header_timestamp(payload)
        if stamp <= 0 or stamp in seen:
            continue
        seen.add(stamp)
        stamps.append(stamp)
        rec_times.append(rec_ts)
        imgs.append(decode_image_bgr(deserialize_message(payload, Image)))

    if not imgs:
        raise RuntimeError(f"{bag_dir}: no RGB frames in [{load_start_s}, {end_s}) s")
    eval_start_idx = next((i for i, rt in enumerate(rec_times) if rt >= eval_start_ns), len(imgs))
    return stamps, imgs, eval_start_idx


def _safe_pkg_version(pkg: str) -> str | None:
    try:
        return version(pkg)
    except PackageNotFoundError:
        return None


def configure_cpu_runtime(threads: int = 4) -> dict[str, Any]:
    """Apply matched CPU thread settings and record effective runtime versions."""
    import cv2
    import torch

    torch.set_num_threads(threads)
    try:
        torch.set_num_interop_threads(1)
    except RuntimeError:
        pass  # already set in current process
    cv2.setNumThreads(threads)
    return {
        "pytorch_version": str(torch.__version__),
        "ultralytics_version": _safe_pkg_version("ultralytics"),
        "transformers_version": _safe_pkg_version("transformers"),
        "openvino_version": _safe_pkg_version("openvino"),
        "timm_version": _safe_pkg_version("timm"),
        "pytorch_cpu_threads_effective": torch.get_num_threads(),
        "pytorch_interop_threads_effective": torch.get_num_interop_threads(),
        "opencv_cpu_threads_effective": cv2.getNumThreads(),
    }


class VLiDARBenchWrapper:
    """Thin timing-separated wrapper around VLiDARWrapper (OpenVINO FP16 or PyTorch CPU)."""

    def __init__(self, scripts_dir: Path, use_openvino: bool, device: str = "cpu"):
        import cv2
        import numpy as np
        from benchmark_depth_baselines import VLiDARWrapper

        self.cv2 = cv2
        self.np = np
        self.vl = VLiDARWrapper(str(scripts_dir), device=device, use_openvino=use_openvino)
        self.backend = "OpenVINO FP16" if use_openvino else f"PyTorch ({device})"
        self.method_key = "vlidar_openvino" if use_openvino else "vlidar_pytorch"
        self.kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT, (self.vl.closing_ksize, self.vl.closing_ksize)
        )
        # Populated ROS bin indices matching deployed LUT columns
        lut_chs = sorted(set(int(c) for c in self.vl.col_to_ch_lut.tolist()))
        self.populated_ros_bins = sorted(NUM_CHANNELS - 1 - c for c in lut_chs)

    def infer_with_timing(self, img_bgr) -> tuple[Any, float, float]:
        """Returns (raw_ros_141ch, infer_only_ms, end_to_end_141ch_ms)."""
        cv2, np, vl = self.cv2, self.np, self.vl
        t0 = time.perf_counter()
        small = cv2.resize(img_bgr, (vl.target_w, vl.target_h), interpolation=cv2.INTER_LINEAR)
        results = vl.model(small, device=vl.device, conf=vl.conf_threshold, verbose=False)
        t_infer = time.perf_counter()

        mask = vl._extract_floor_mask(results)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=vl.closing_iters)
        ch_dist = np.full(vl.num_channels, np.inf, dtype=np.float32)
        sub_mask = mask[vl.y_min_scan :, :]
        obs_rows = np.where(sub_mask == 0, vl.row_indices, -1)
        max_y = obs_rows.max(axis=0)
        valid_cols = np.where(max_y >= 0)[0]
        if valid_cols.size > 0:
            y_pts = max_y[valid_cols]
            dists = vl.distance_lut[y_pts, valid_cols] if vl.is_2d else vl.distance_lut[y_pts]
            chs = vl.col_to_ch_lut[valid_cols]
            np.minimum.at(ch_dist, chs, dists)
        ros_scan = ch_dist[::-1].copy()
        t_end = time.perf_counter()
        return ros_scan, (t_infer - t0) * 1000.0, (t_end - t0) * 1000.0


class MetricDepthAnythingV2Wrapper:
    """Offline HuggingFace Depth Anything V2 Metric Indoor Small wrapper (PyTorch or OpenVINO)."""

    def __init__(
        self,
        model_id: str = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf",
        device: str = "cpu",
        local_files_only: bool = True,
        openvino_dir: Path | None = None,
        threads: int = 4,
    ):
        import cv2
        import numpy as np
        import torch
        from transformers import AutoImageProcessor, AutoModelForDepthEstimation

        self.cv2 = cv2
        self.np = np
        self.torch = torch
        self.name = "Depth Anything V2 Metric Indoor Small"
        self.model_id = model_id
        self.device = device
        self.processor = AutoImageProcessor.from_pretrained(model_id, local_files_only=local_files_only)
        self.use_openvino = openvino_dir is not None

        if openvino_dir is not None:
            import openvino as ov

            core = ov.Core()
            xml_path = openvino_dir / "model.xml"
            if not xml_path.exists():
                xmls = sorted(openvino_dir.glob("*.xml"))
                if not xmls:
                    raise FileNotFoundError(f"No OpenVINO .xml found in {openvino_dir}")
                xml_path = xmls[0]
            self.ov_model = core.compile_model(
                str(xml_path), "CPU", {"INFERENCE_NUM_THREADS": str(threads)}
            )
            self.ov_output = self.ov_model.output(0)
            self.model = None
            self.backend = "OpenVINO FP16"
            self.method_key = "da_v2_metric_openvino"
            self.params_m = 24.8
        else:
            self.model = AutoModelForDepthEstimation.from_pretrained(
                model_id, local_files_only=local_files_only
            ).to(device)
            self.model.eval()
            self.ov_model = None
            self.backend = f"PyTorch ({device})"
            self.method_key = "da_v2_metric_pytorch"
            self.params_m = sum(p.numel() for p in self.model.parameters()) / 1e6

    def infer_depth_and_latency(
        self,
        img_bgr,
        projector: DepthToLaserScanProjector | None = None,
    ) -> tuple[Any, Any, float, float]:
        """Returns (depth_z_m, ros_scan_or_None, infer_only_ms, e2e_141ch_ms)."""
        cv2, np, torch = self.cv2, self.np, self.torch
        t0 = time.perf_counter()
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        inputs = self.processor(images=img_rgb, return_tensors="pt")
        if self.use_openvino:
            pv = inputs["pixel_values"].numpy()
            pred_np = self.ov_model([pv])[self.ov_output]
            pred_t = torch.from_numpy(np.asarray(pred_np))
            if pred_t.ndim == 3:
                pred_t = pred_t.unsqueeze(1)
            depth_map = (
                torch.nn.functional.interpolate(
                    pred_t.float(),
                    size=(img_bgr.shape[0], img_bgr.shape[1]),
                    mode="bicubic",
                    align_corners=False,
                )
                .squeeze()
                .numpy()
            )
        else:
            inputs = inputs.to(self.device)
            with torch.no_grad():
                pred = self.model(**inputs).predicted_depth
                depth_map = (
                    torch.nn.functional.interpolate(
                        pred.unsqueeze(1),
                        size=(img_bgr.shape[0], img_bgr.shape[1]),
                        mode="bicubic",
                        align_corners=False,
                    )
                    .squeeze()
                    .cpu()
                    .numpy()
                )
        depth_z = depth_map.astype(np.float32)
        t_infer = time.perf_counter()
        ros_scan = projector.project(depth_z) if projector is not None else None
        t_end = time.perf_counter()
        return depth_z, ros_scan, (t_infer - t0) * 1000.0, (t_end - t0) * 1000.0


class MiDaSBaselineWrapper:
    """MiDaS v2.1 Small (PyTorch CPU or OpenVINO FP16) with fixed held-out affine scale."""

    def __init__(
        self,
        *,
        scale_s: float,
        shift_t: float,
        device: str = "cpu",
        openvino_dir: Path | None = None,
        threads: int = 4,
    ):
        import cv2
        import numpy as np
        import torch

        self.cv2 = cv2
        self.np = np
        self.torch = torch
        self.device = device
        self.scale_s = float(scale_s)
        self.shift_t = float(shift_t)
        self.use_openvino = openvino_dir is not None

        midas_transforms = torch.hub.load("intel-isl/MiDaS", "transforms", trust_repo=True)
        self.transform = midas_transforms.small_transform

        if openvino_dir is not None:
            import openvino as ov

            core = ov.Core()
            xml_path = openvino_dir / "midas_small.xml"
            if not xml_path.exists():
                xmls = sorted(openvino_dir.glob("*.xml"))
                if not xmls:
                    raise FileNotFoundError(f"No OpenVINO .xml found in {openvino_dir}")
                xml_path = xmls[0]
            self.ov_model = core.compile_model(
                str(xml_path), "CPU", {"INFERENCE_NUM_THREADS": str(threads)}
            )
            self.ov_output = self.ov_model.output(0)
            self.model = None
            self.backend = "OpenVINO FP16"
            self.method_key = "midas_v21_small_openvino"
            self.params_m = 21.4
        else:
            self.model = torch.hub.load("intel-isl/MiDaS", "MiDaS_small", trust_repo=True).to(device)
            self.model.eval()
            self.ov_model = None
            self.backend = f"PyTorch ({device})"
            self.method_key = "midas_v21_small_pytorch"
            self.params_m = sum(p.numel() for p in self.model.parameters()) / 1e6

    def infer_disparity_map(self, img_bgr) -> tuple[Any, float]:
        """Returns (HxW raw disparity float32, infer_only_ms)."""
        cv2, np, torch = self.cv2, self.np, self.torch
        t0 = time.perf_counter()
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        inp = self.transform(img_rgb)
        if self.use_openvino:
            pred_np = self.ov_model([inp.numpy()])[self.ov_output]
            pred_t = torch.from_numpy(np.asarray(pred_np))
            if pred_t.ndim == 3:
                pred_t = pred_t.unsqueeze(1)
            disp_map = (
                torch.nn.functional.interpolate(
                    pred_t.float(),
                    size=(img_bgr.shape[0], img_bgr.shape[1]),
                    mode="bicubic",
                    align_corners=False,
                )
                .squeeze()
                .numpy()
            )
        else:
            inp = inp.to(self.device)
            with torch.no_grad():
                pred = self.model(inp)
                disp_map = (
                    torch.nn.functional.interpolate(
                        pred.unsqueeze(1),
                        size=(img_bgr.shape[0], img_bgr.shape[1]),
                        mode="bicubic",
                        align_corners=False,
                    )
                    .squeeze()
                    .cpu()
                    .numpy()
                )
        t_infer = time.perf_counter()
        return disp_map.astype(np.float32), (t_infer - t0) * 1000.0

    def disparity_to_metric_z(self, disp_map):
        np = self.np
        inv_z = self.scale_s * np.asarray(disp_map, dtype=np.float32) + self.shift_t
        z_m = np.full_like(inv_z, np.inf, dtype=np.float32)
        valid = np.isfinite(inv_z) & (inv_z > 1e-4)
        z_m[valid] = 1.0 / inv_z[valid]
        return z_m

    def infer_depth_and_latency(
        self,
        img_bgr,
        projector: DepthToLaserScanProjector | None = None,
    ) -> tuple[Any, Any, float, float]:
        """Returns (depth_z_m, ros_scan_or_None, infer_only_ms, e2e_141ch_ms)."""
        t0 = time.perf_counter()
        disp_map, infer_ms = self.infer_disparity_map(img_bgr)
        depth_z = self.disparity_to_metric_z(disp_map)
        ros_scan = projector.project(depth_z) if projector is not None else None
        e2e_ms = (time.perf_counter() - t0) * 1000.0
        return depth_z, ros_scan, infer_ms, e2e_ms


def export_midas_to_openvino(output_dir: Path, input_hw: tuple[int, int] = (192, 256)) -> Path:
    """Export MiDaS v2.1 Small to OpenVINO FP16 IR for matched-backend CPU benchmarking."""
    import openvino as ov
    import torch

    output_dir.mkdir(parents=True, exist_ok=True)
    model = torch.hub.load("intel-isl/MiDaS", "MiDaS_small", trust_repo=True).to("cpu")
    model.eval()
    dummy = torch.randn(1, 3, input_hw[0], input_hw[1], dtype=torch.float32)
    with torch.no_grad():
        # Warm up Conv2dSame lazy padding initialization once before TorchScript tracing.
        _ = model(dummy)
    ov_model = ov.convert_model(model, example_input=dummy)
    xml_path = output_dir / "midas_small.xml"
    ov.save_model(ov_model, str(xml_path), compress_to_fp16=True)
    meta = {
        "model": "intel-isl/MiDaS MiDaS_small",
        "input_hw": list(input_hw),
        "compress_to_fp16": True,
        "openvino_version": _safe_pkg_version("openvino"),
        "pytorch_version": str(torch.__version__),
    }
    (output_dir / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(f"Exported MiDaS v2.1 Small OpenVINO FP16 IR to {xml_path}")
    return xml_path


def fit_midas_calibration_from_spec(calib_spec_path: Path, out_json: Path, threads: int = 4) -> dict[str, Any]:
    """Fit fixed affine inverse-depth calibration (1 / Z_c = s * disp + t) on held-out calibration scenes.

    Expected JSON format for `calib_spec_path`:
    {
      "scenes": [
        {
          "bag_path": "/path/to/calib_bag_1",
          "tape_radial_m": 2.50,
          "bearing_deg": 0.0,
          "start_s": 2.0,
          "end_s": 5.0,
          "u_min": 310, "u_max": 330, "v_min": 350, "v_max": 370
        }, ...
      ]
    }
    """
    import numpy as np

    configure_cpu_runtime(threads)
    spec = json.loads(calib_spec_path.read_text(encoding="utf-8"))
    scenes = spec.get("scenes", [])
    if len(scenes) < 2:
        raise ValueError("Calibration spec must include at least 2 held-out scenes at distinct distances.")

    midas = MiDaSBaselineWrapper(scale_s=1.0, shift_t=0.0, device="cpu")
    disps: list[float] = []
    true_zs: list[float] = []
    scene_logs: list[dict[str, Any]] = []

    for idx, sc in enumerate(scenes):
        bag_dir = Path(sc["bag_path"])
        _, imgs, eval_idx = load_rgb_only_bag_frames(
            bag_dir,
            start_s=float(sc.get("start_s", 2.0)),
            end_s=float(sc.get("end_s", 5.0)),
            warmup_before_s=0.0,
        )
        imgs = imgs[eval_idx:]
        h_img, w_img = imgs[0].shape[:2]
        roi = resolve_target_roi(
            scene_id=f"calib_{idx}",
            width=w_img,
            height=h_img,
            bearing_deg=float(sc.get("bearing_deg", 0.0)),
            nominal_radial_m=float(sc["tape_radial_m"]),
            roi_map={f"calib_{idx}": sc} if "u_min" in sc else None,
        )
        # Convert target horizontal radial tape_radial_m -> ground-plane optical-axis depth Z_c
        # r_horiz = hypot(z_c*cos(g) - y_c*sin(g), -x_c) = z_c * hypot(cos(g) - y_norm*sin(g), -x_norm)
        fx = FX_LUT * (w_img / W_LUT)
        cx = CX_LUT * (w_img / W_LUT)
        fy = FY_LUT * (h_img / H_LUT)
        cy = CY_LUT * (h_img / H_LUT)
        x_norm = (roi.u_center - cx) / fx
        y_norm = (roi.v_center - cy) / fy
        geom_factor = math.hypot(math.cos(GAMMA_RAD) - y_norm * math.sin(GAMMA_RAD), -x_norm)
        z_true = float(sc["tape_radial_m"]) / geom_factor

        frame_disps = []
        for img in imgs:
            dmap, _ = midas.infer_disparity_map(img)
            patch = dmap[roi.v_min : roi.v_max + 1, roi.u_min : roi.u_max + 1]
            frame_disps.append(float(np.median(patch)))
        med_disp = float(np.median(frame_disps))
        disps.append(med_disp)
        true_zs.append(z_true)
        scene_logs.append(
            {
                "bag_path": str(bag_dir),
                "n_frames": len(imgs),
                "tape_radial_m": float(sc["tape_radial_m"]),
                "bearing_deg": float(sc.get("bearing_deg", 0.0)),
                "target_z_c_m": round(z_true, 4),
                "median_disparity": round(med_disp, 6),
                "roi": roi.to_dict(),
            }
        )

    scale_s, shift_t, calib_rmse_m = fit_affine_inverse_depth(disps, true_zs)
    result = {
        "model": "MiDaS v2.1 Small (fixed held-out affine inverse-depth calibration)",
        "scale_s": scale_s,
        "shift_t": shift_t,
        "calib_rmse_z_m": round(calib_rmse_m, 4),
        "scenes": scene_logs,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Fitted MiDaS calibration: s={scale_s:.8f}, t={shift_t:.6f} (calib Z RMSE={calib_rmse_m:.4f} m) -> {out_json}")
    return result


def extract_depth_roi_radial(depth_z, roi: TargetROI) -> tuple[float, float, float]:
    """Read median optical-axis depth Z_c inside independent ROI and project to (r_horiz, bearing_deg, z_med)."""
    import numpy as np

    h_img, w_img = depth_z.shape[:2]
    patch = depth_z[roi.v_min : roi.v_max + 1, roi.u_min : roi.u_max + 1]
    finite = patch[np.isfinite(patch) & (patch > 0.0)]
    if finite.size == 0:
        return float("nan"), float("nan"), float("nan")
    z_med = float(np.median(finite))
    r_horiz, b_est = camera_z_to_horizontal_radial(z_med, roi.u_center, roi.v_center, w_img, h_img)
    return r_horiz, b_est, z_med


def _load_models(
    *,
    threads: int,
    skip_da: bool,
    skip_midas: bool,
    allow_download: bool,
    da_openvino_dir: Path | None,
    midas_openvino_dir: Path | None,
    midas_scale_s: float | None,
    midas_shift_t: float | None,
    midas_calib_json: Path | None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Initialize all requested models and return (models_dict, effective_env)."""
    env = configure_cpu_runtime(threads)
    assets = ROOT / "src/freespace_detection/scripts"

    models: dict[str, Any] = {
        "vl_ov": VLiDARBenchWrapper(assets, use_openvino=True, device="cpu"),
        "vl_pt": VLiDARBenchWrapper(assets, use_openvino=False, device="cpu"),
    }

    if not skip_da:
        models["da_pt"] = MetricDepthAnythingV2Wrapper(
            device="cpu", local_files_only=not allow_download
        )
        if da_openvino_dir is not None:
            models["da_ov"] = MetricDepthAnythingV2Wrapper(
                device="cpu",
                local_files_only=not allow_download,
                openvino_dir=da_openvino_dir,
                threads=threads,
            )

    if not skip_midas:
        s_val, t_val = midas_scale_s, midas_shift_t
        calib_source = "cli_args"
        if midas_calib_json is not None and midas_calib_json.exists():
            cal = json.loads(midas_calib_json.read_text(encoding="utf-8"))
            s_val = float(cal["scale_s"])
            t_val = float(cal["shift_t"])
            calib_source = str(midas_calib_json)
        if s_val is None or t_val is None:
            print(
                "[WARN] MiDaS calibration not supplied (--midas-calib-json or --midas-scale-s/t); "
                "using archived fallback defaults (s=0.000515, t=0.1130) — replace with held-out Phase B calibration.",
                file=sys.stderr,
            )
            s_val, t_val = 0.000515, 0.1130
            calib_source = "archived_default_uncalibrated_for_session"
        env["midas_calibration"] = {"scale_s": s_val, "shift_t": t_val, "source": calib_source}
        models["midas_pt"] = MiDaSBaselineWrapper(scale_s=s_val, shift_t=t_val, device="cpu")
        if midas_openvino_dir is not None:
            models["midas_ov"] = MiDaSBaselineWrapper(
                scale_s=s_val,
                shift_t=t_val,
                device="cpu",
                openvino_dir=midas_openvino_dir,
                threads=threads,
            )

    return models, env


def dry_run_bag(
    bag_dir: Path,
    bearing_deg: float,
    start_s: float = 2.0,
    end_s: float = 7.0,
    sample_row_lut: float = 220.0,
    cli_roi: str | None = None,
    threads: int = 4,
    skip_da: bool = False,
    skip_midas: bool = False,
    allow_download: bool = False,
    da_openvino_dir: Path | None = None,
    midas_openvino_dir: Path | None = None,
    midas_scale_s: float | None = None,
    midas_shift_t: float | None = None,
    midas_calib_json: Path | None = None,
) -> dict[str, Any]:
    """Verify RGB-scan matching, independent ROI projection, and isolated End-to-End CPU timing."""
    import numpy as np

    matched_stamps, sample_imgs, sample_scans, _ = load_matched_bag_frames(bag_dir, start_s, end_s)
    h_img, w_img = sample_imgs[0].shape[:2]

    if cli_roi:
        roi = parse_cli_roi(cli_roi, w_img, h_img)
    else:
        roi = resolve_target_roi(
            scene_id=bag_dir.name,
            width=w_img,
            height=h_img,
            bearing_deg=bearing_deg,
            explicit_row_lut=sample_row_lut,
        )

    models, env = _load_models(
        threads=threads,
        skip_da=skip_da,
        skip_midas=skip_midas,
        allow_download=allow_download,
        da_openvino_dir=da_openvino_dir,
        midas_openvino_dir=midas_openvino_dir,
        midas_scale_s=midas_scale_s,
        midas_shift_t=midas_shift_t,
        midas_calib_json=midas_calib_json,
    )

    scan0 = sample_scans[0]
    bin_idx = round((math.radians(bearing_deg) - scan0.angle_min) / scan0.angle_increment)
    actual_bin_deg = math.degrees(scan0.angle_min + bin_idx * scan0.angle_increment)
    projector = DepthToLaserScanProjector(h_img, w_img)

    rec_vals = [float(s.ranges[bin_idx]) for s in sample_scans if math.isfinite(float(s.ranges[bin_idx]))]
    medians: dict[str, Any] = {
        "vlidar_recorded_scan_m": round(float(np.median(rec_vals)), 4) if rec_vals else None
    }
    timings: dict[str, Any] = {}

    # Isolated loops per model to prevent cache / thread interference
    for key in ("vl_ov", "vl_pt"):
        mdl = models[key]
        infer_ms, e2e_ms, vals = [], [], []
        for idx, img in enumerate(sample_imgs):
            ros_scan, dt_inf, dt_e2e = mdl.infer_with_timing(img)
            if idx > 0:
                infer_ms.append(dt_inf)
                e2e_ms.append(dt_e2e)
            v = float(ros_scan[bin_idx])
            if math.isfinite(v):
                vals.append(v)
        medians[f"{mdl.method_key}_raw_m"] = round(float(np.median(vals)), 4) if vals else None
        timings[mdl.method_key] = {
            "backend": mdl.backend,
            "infer_only_ms": summarize_latency_samples(infer_ms),
            "end_to_end_141ch_ms": summarize_latency_samples(e2e_ms),
        }

    for key in ("da_pt", "da_ov", "midas_pt", "midas_ov"):
        if key not in models:
            continue
        mdl = models[key]
        infer_ms, e2e_ms, rs, zs, bs = [], [], [], [], []
        for idx, img in enumerate(sample_imgs):
            depth_z, _, dt_inf, dt_e2e = mdl.infer_depth_and_latency(img, projector=projector)
            if idx > 0:
                infer_ms.append(dt_inf)
                e2e_ms.append(dt_e2e)
            r_h, b_est, z_med = extract_depth_roi_radial(depth_z, roi)
            if math.isfinite(r_h):
                rs.append(r_h)
                zs.append(z_med)
                bs.append(b_est)
        medians[f"{mdl.method_key}_horiz_r_m"] = round(float(np.median(rs)), 4) if rs else None
        medians[f"{mdl.method_key}_optical_z_m"] = round(float(np.median(zs)), 4) if zs else None
        medians[f"{mdl.method_key}_bearing_deg"] = round(float(np.median(bs)), 3) if bs else None
        timings[mdl.method_key] = {
            "backend": mdl.backend,
            "infer_only_ms": summarize_latency_samples(infer_ms),
            "end_to_end_141ch_ms": summarize_latency_samples(e2e_ms),
        }

    return {
        "bag_id": bag_dir.name,
        "window_s": [start_s, end_s],
        "matched_pairs": len(matched_stamps),
        "image_hw": [h_img, w_img],
        "requested_bearing_deg": bearing_deg,
        "scan_bin_index": bin_idx,
        "scan_bin_bearing_deg": round(actual_bin_deg, 3),
        "independent_roi": roi.to_dict(),
        "medians": medians,
        "isolated_steady_latency": timings,
        "effective_env": env,
    }


def evaluate_empty_floor_bag(
    bag_dir: Path,
    output_dir: Path,
    *,
    start_s: float = 2.0,
    end_s: float = 7.0,
    warmup_s: float = 1.0,
    threads: int = 4,
    skip_da: bool = False,
    skip_midas: bool = False,
    allow_download: bool = False,
    da_openvino_dir: Path | None = None,
    midas_openvino_dir: Path | None = None,
    midas_scale_s: float | None = None,
    midas_shift_t: float | None = None,
    midas_calib_json: Path | None = None,
) -> list[dict[str, Any]]:
    """Evaluate <=5.0 m and <=4.0 m false positive rates on an obstacle-free reflective floor clip."""
    stamps, imgs, eval_start_idx = load_rgb_only_bag_frames(
        bag_dir, start_s=start_s, end_s=end_s, warmup_before_s=warmup_s
    )
    if eval_start_idx >= len(imgs):
        raise RuntimeError(f"{bag_dir}: no RGB frames inside evaluation window [{start_s}, {end_s}) s")

    h_img, w_img = imgs[0].shape[:2]
    projector = DepthToLaserScanProjector(h_img, w_img)
    models, _ = _load_models(
        threads=threads,
        skip_da=skip_da,
        skip_midas=skip_midas,
        allow_download=allow_download,
        da_openvino_dir=da_openvino_dir,
        midas_openvino_dir=midas_openvino_dir,
        midas_scale_s=midas_scale_s,
        midas_shift_t=midas_shift_t,
        midas_calib_json=midas_calib_json,
    )

    vl_ov: VLiDARBenchWrapper = models["vl_ov"]
    pop_bins = vl_ov.populated_ros_bins
    f_deployed = TemporalScanFilter(pre_screen_range=None)
    f_screened = TemporalScanFilter(pre_screen_range=(COMMON_RANGE_MIN_M, COMMON_RANGE_MAX_M))

    scans_by_method: dict[str, list[list[float]]] = {
        "vlidar_openvino_raw": [],
        "vlidar_openvino_filtered": [],
        "vlidar_openvino_screened": [],
    }
    for i, img in enumerate(imgs):
        raw_ros, _, _ = vl_ov.infer_with_timing(img)
        filt_ros = f_deployed.step(raw_ros)
        scr_ros = f_screened.step(raw_ros)
        if i >= eval_start_idx:
            scans_by_method["vlidar_openvino_raw"].append(raw_ros.tolist())
            scans_by_method["vlidar_openvino_filtered"].append(filt_ros.tolist())
            scans_by_method["vlidar_openvino_screened"].append(scr_ros.tolist())

    eval_imgs = imgs[eval_start_idx:]
    for key in ("da_pt", "da_ov", "midas_pt", "midas_ov"):
        if key not in models:
            continue
        mdl = models[key]
        scans_by_method[mdl.method_key] = []
        for img in eval_imgs:
            _, ros_scan, _, _ = mdl.infer_depth_and_latency(img, projector=projector)
            scans_by_method[mdl.method_key].append(ros_scan.tolist())

    summary_rows: list[dict[str, Any]] = []
    for method_name, scan_list in scans_by_method.items():
        stats = compute_empty_floor_fpr(scan_list, pop_bins)
        stats["bag_id"] = bag_dir.name
        stats["window_s"] = f"{start_s}-{end_s}"
        stats["method"] = method_name
        summary_rows.append(stats)

    output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(output_dir / "empty_floor_fpr_summary.csv", summary_rows)
    print(json.dumps(summary_rows, indent=2))
    return summary_rows


def _resolve_bag_path(bag_path_str: str, bags_root: Path) -> Path:
    p = Path(bag_path_str)
    if p.is_absolute() or p.exists():
        return p
    return bags_root / p


def evaluate_static_sheet(
    sheet_path: Path,
    bags_root: Path,
    output_dir: Path,
    *,
    roi_json: Path | None = None,
    empty_floor_bag: Path | None = None,
    threads: int = 4,
    skip_da: bool = False,
    skip_midas: bool = False,
    allow_download: bool = False,
    da_openvino_dir: Path | None = None,
    midas_openvino_dir: Path | None = None,
    midas_scale_s: float | None = None,
    midas_shift_t: float | None = None,
    midas_calib_json: Path | None = None,
) -> None:
    """Evaluate all populated Phase B placements in static_log.csv and emit CSV + LaTeX tables."""
    with sheet_path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    populated = [r for r in rows if r.get("bag_path", "").strip() and r.get("tape_radial_m", "").strip()]
    if not populated:
        print(f"No Phase B populated rows in {sheet_path} yet ({len(rows)} template rows verified).")
        return

    roi_map: dict[str, dict[str, Any]] | None = None
    if roi_json is not None:
        raw_roi = json.loads(roi_json.read_text(encoding="utf-8"))
        roi_map = raw_roi.get("placements", raw_roi)

    models, env = _load_models(
        threads=threads,
        skip_da=skip_da,
        skip_midas=skip_midas,
        allow_download=allow_download,
        da_openvino_dir=da_openvino_dir,
        midas_openvino_dir=midas_openvino_dir,
        midas_scale_s=midas_scale_s,
        midas_shift_t=midas_shift_t,
        midas_calib_json=midas_calib_json,
    )

    frame_records: list[dict[str, Any]] = []
    latency_buckets: dict[str, dict[str, Any]] = {}

    def _record_latency(method_key: str, backend: str, dt_inf: float, dt_e2e: float) -> None:
        b = latency_buckets.setdefault(
            method_key, {"method": method_key, "backend": backend, "infer": [], "e2e": []}
        )
        b["infer"].append(dt_inf)
        b["e2e"].append(dt_e2e)

    def _append_frame(
        *,
        row: dict[str, str],
        stamp_ns: int,
        method: str,
        roi_source: str,
        range_m: float,
        optical_z_m: float | None = None,
        proj_bearing_deg: float | None = None,
    ) -> None:
        valid, reason = classify_range_validity(range_m)
        frame_records.append(
            {
                "scene_id": row["scene_id"].strip(),
                "nominal_radial_m": float(row["nominal_radial_m"]),
                "bearing_deg": float(row["bearing_deg"]),
                "independent_placement": int(row["independent_placement"]),
                "tape_radial_m": float(row["tape_radial_m"]),
                "acq_stamp_ns": stamp_ns,
                "method": method,
                "roi_source": roi_source,
                "range_m": round(range_m, 5) if math.isfinite(range_m) else "inf",
                "valid": 1 if valid else 0,
                "invalid_reason": reason,
                "optical_z_m": round(optical_z_m, 5)
                if optical_z_m is not None and math.isfinite(optical_z_m)
                else "",
                "projected_bearing_deg": round(proj_bearing_deg, 3)
                if proj_bearing_deg is not None and math.isfinite(proj_bearing_deg)
                else "",
            }
        )

    for row in populated:
        sid = row["scene_id"].strip()
        bag_dir = _resolve_bag_path(row["bag_path"].strip(), bags_root)
        bearing_deg = float(row["bearing_deg"])
        nominal_m = float(row["nominal_radial_m"])
        start_s = float(row["clip_start_s"]) if row.get("clip_start_s", "").strip() else 2.0
        end_s = float(row["clip_end_s"]) if row.get("clip_end_s", "").strip() else 7.0

        stamps, imgs, scans, eval_start_idx = load_matched_bag_frames(
            bag_dir, start_s=start_s, end_s=end_s, warmup_before_s=1.0
        )
        h_img, w_img = imgs[0].shape[:2]
        roi = resolve_target_roi(
            scene_id=sid,
            width=w_img,
            height=h_img,
            bearing_deg=bearing_deg,
            nominal_radial_m=nominal_m,
            roi_map=roi_map,
            csv_row=row,
        )
        if roi.roi_source == "nominal_geometry_fallback":
            print(
                f"[WARN] {sid}: using nominal_geometry_fallback ROI {roi.to_dict()}; "
                f"supply --roi-json for author-verified target boxes.",
                file=sys.stderr,
            )

        scan0 = scans[eval_start_idx]
        bin_idx = round((math.radians(bearing_deg) - scan0.angle_min) / scan0.angle_increment)
        projector = DepthToLaserScanProjector(h_img, w_img)

        # 1. Recorded deployed /scan
        for stamp, scan in zip(stamps[eval_start_idx:], scans[eval_start_idx:]):
            _append_frame(
                row=row,
                stamp_ns=stamp,
                method="vlidar_recorded_scan",
                roi_source=f"scan_bin_{bin_idx}",
                range_m=float(scan.ranges[bin_idx]),
            )

        # 2. V-LiDAR OpenVINO FP16 (raw + deployed temporal filter, isolated loop)
        vl_ov: VLiDARBenchWrapper = models["vl_ov"]
        tfilter = TemporalScanFilter(pre_screen_range=None)
        for i, (stamp, img) in enumerate(zip(stamps, imgs)):
            raw_ros, dt_inf, dt_e2e = vl_ov.infer_with_timing(img)
            filt_ros = tfilter.step(raw_ros)
            if i >= eval_start_idx:
                if i > eval_start_idx:
                    _record_latency(vl_ov.method_key, vl_ov.backend, dt_inf, dt_e2e)
                _append_frame(
                    row=row,
                    stamp_ns=stamp,
                    method="vlidar_openvino_raw",
                    roi_source=f"scan_bin_{bin_idx}",
                    range_m=float(raw_ros[bin_idx]),
                )
                _append_frame(
                    row=row,
                    stamp_ns=stamp,
                    method="vlidar_openvino_filtered",
                    roi_source=f"scan_bin_{bin_idx}",
                    range_m=float(filt_ros[bin_idx]),
                )

        # 3. V-LiDAR PyTorch CPU (isolated loop on eval window)
        vl_pt: VLiDARBenchWrapper = models["vl_pt"]
        eval_stamps = stamps[eval_start_idx:]
        eval_imgs = imgs[eval_start_idx:]
        for idx, (stamp, img) in enumerate(zip(eval_stamps, eval_imgs)):
            raw_ros, dt_inf, dt_e2e = vl_pt.infer_with_timing(img)
            if idx > 0:
                _record_latency(vl_pt.method_key, vl_pt.backend, dt_inf, dt_e2e)
            _append_frame(
                row=row,
                stamp_ns=stamp,
                method="vlidar_pytorch_raw",
                roi_source=f"scan_bin_{bin_idx}",
                range_m=float(raw_ros[bin_idx]),
            )

        # 4. Metric Depth Anything V2 & MiDaS v2.1 Small (isolated loops, independent ROI)
        for key in ("da_pt", "da_ov", "midas_pt", "midas_ov"):
            if key not in models:
                continue
            mdl = models[key]
            for idx, (stamp, img) in enumerate(zip(eval_stamps, eval_imgs)):
                depth_z, _, dt_inf, dt_e2e = mdl.infer_depth_and_latency(img, projector=projector)
                if idx > 0:
                    _record_latency(mdl.method_key, mdl.backend, dt_inf, dt_e2e)
                r_h, b_est, z_med = extract_depth_roi_radial(depth_z, roi)
                _append_frame(
                    row=row,
                    stamp_ns=stamp,
                    method=mdl.method_key,
                    roi_source=roi.roi_source,
                    range_m=r_h,
                    optical_z_m=z_med,
                    proj_bearing_deg=b_est,
                )

    placement_rows = summarize_placements(frame_records)
    condition_rows = summarize_conditions(placement_rows)

    latency_rows: list[dict[str, Any]] = []
    for key, bucket in sorted(latency_buckets.items()):
        s_inf = summarize_latency_samples(bucket["infer"])
        s_e2e = summarize_latency_samples(bucket["e2e"])
        latency_rows.append(
            {
                "method": bucket["method"],
                "backend": bucket["backend"],
                "n": s_e2e["n"],
                "infer_mean_ms": s_inf["mean_ms"],
                "infer_p95_ms": s_inf["p95_ms"],
                "e2e_mean_ms": s_e2e["mean_ms"],
                "e2e_std_ms": s_e2e["std_ms"],
                "e2e_p50_ms": s_e2e["p50_ms"],
                "e2e_p95_ms": s_e2e["p95_ms"],
            }
        )

    fpr_rows = None
    if empty_floor_bag is not None:
        fpr_rows = evaluate_empty_floor_bag(
            empty_floor_bag,
            output_dir,
            threads=threads,
            skip_da=skip_da,
            skip_midas=skip_midas,
            allow_download=allow_download,
            da_openvino_dir=da_openvino_dir,
            midas_openvino_dir=midas_openvino_dir,
            midas_scale_s=midas_scale_s,
            midas_shift_t=midas_shift_t,
            midas_calib_json=midas_calib_json,
        )

    output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(output_dir / "static_gt_frame_records.csv", frame_records)
    write_csv(output_dir / "static_gt_placement_summary.csv", placement_rows)
    write_csv(output_dir / "static_gt_condition_summary.csv", condition_rows)
    write_csv(output_dir / "static_gt_latency_summary.csv", latency_rows)
    (output_dir / "static_gt_environment.json").write_text(
        json.dumps(env, indent=2) + "\n", encoding="utf-8"
    )
    tex = render_latex_tables(condition_rows, latency_rows, fpr_rows)
    (output_dir / "static_gt_tables.tex").write_text(tex + "\n", encoding="utf-8")

    print(f"Evaluated {len(populated)}/{len(rows)} Phase B placements -> {output_dir}")
    for r in [c for c in condition_rows if c["condition"] == "ALL_CONDITIONS"]:
        print(
            f"  [ACC] {r['method']:26s} valid={r['n_placements_valid']}/{r['n_placements_total']} "
            f"bias={r['mean_bias_m']}m MAE={r['mae_m']}m RMSE={r['rmse_m']}m IQR={r['median_within_iqr_cm']}cm"
        )
    for r in latency_rows:
        print(
            f"  [CPU] {r['method']:26s} ({r['backend']}) "
            f"infer={r['infer_mean_ms']}ms E2E={r['e2e_mean_ms']}ms (p95={r['e2e_p95_ms']}ms, n={r['n']})"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    # Primary modes
    parser.add_argument("--dry-run-bag", type=Path, help="Run verification on one archived bag (excluded from paper tables)")
    parser.add_argument("--sheet", type=Path, help="Path to populated static_log.csv for Phase B (15 placements)")
    parser.add_argument("--empty-floor-bag", type=Path, help="Path to 10s obstacle-free reflective floor bag for <=5m FPR")
    parser.add_argument("--generate-roi-template", type=Path, help="Write pre-registered ROI JSON template from --sheet")
    parser.add_argument("--export-midas-openvino", type=Path, help="Export MiDaS v2.1 Small to OpenVINO FP16 IR directory")
    parser.add_argument("--fit-midas-calib", type=Path, help="Fit fixed held-out affine MiDaS calibration from JSON spec")

    # Common parameters
    parser.add_argument("--bearing-deg", type=float, default=0.0)
    parser.add_argument("--row-lut", type=float, default=220.0, help="Fixed LUT row (0..255) for dry-run pixel probe")
    parser.add_argument("--roi", type=str, default=None, help="Explicit dry-run ROI 'u_min,v_min,u_max,v_max'")
    parser.add_argument("--roi-json", type=Path, default=None, help="Pre-registered ROI JSON keyed by scene_id")
    parser.add_argument("--start-s", type=float, default=2.0)
    parser.add_argument("--end-s", type=float, default=7.0)
    parser.add_argument("--bags-root", type=Path, default=Path.home() / "data/bags")
    parser.add_argument("--output-dir", type=Path, default=ANALYSIS / "evidence")
    parser.add_argument("--threads", type=int, default=4)

    # Model / backend options
    parser.add_argument("--skip-da", action="store_true", help="Skip Depth Anything V2 Metric Indoor Small")
    parser.add_argument("--skip-midas", action="store_true", help="Skip MiDaS v2.1 Small")
    parser.add_argument("--allow-download", action="store_true", help="Allow HuggingFace downloads if not cached locally")
    parser.add_argument("--da-openvino-dir", type=Path, default=None, help="Optional OpenVINO IR directory for DA-V2 Metric")
    parser.add_argument("--midas-openvino-dir", type=Path, default=None, help="OpenVINO FP16 IR directory for MiDaS v2.1 Small")
    parser.add_argument("--midas-calib-json", type=Path, default=None, help="Fixed held-out MiDaS affine calibration JSON")
    parser.add_argument("--midas-calib-out", type=Path, default=ANALYSIS / "evidence/midas_fixed_calibration.json")
    parser.add_argument("--midas-scale-s", type=float, default=None)
    parser.add_argument("--midas-shift-t", type=float, default=None)
    args = parser.parse_args()

    if args.export_midas_openvino:
        export_midas_to_openvino(args.export_midas_openvino)
    elif args.fit_midas_calib:
        fit_midas_calibration_from_spec(args.fit_midas_calib, args.midas_calib_out, threads=args.threads)
    elif args.generate_roi_template:
        if not args.sheet:
            parser.error("--generate-roi-template requires --sheet")
        generate_roi_template(args.sheet, args.generate_roi_template)
    elif args.dry_run_bag:
        report = dry_run_bag(
            args.dry_run_bag,
            args.bearing_deg,
            start_s=args.start_s,
            end_s=args.end_s,
            sample_row_lut=args.row_lut,
            cli_roi=args.roi,
            threads=args.threads,
            skip_da=args.skip_da,
            skip_midas=args.skip_midas,
            allow_download=args.allow_download,
            da_openvino_dir=args.da_openvino_dir,
            midas_openvino_dir=args.midas_openvino_dir,
            midas_scale_s=args.midas_scale_s,
            midas_shift_t=args.midas_shift_t,
            midas_calib_json=args.midas_calib_json,
        )
        print(json.dumps(report, indent=2))
    elif args.sheet:
        evaluate_static_sheet(
            args.sheet,
            args.bags_root,
            args.output_dir,
            roi_json=args.roi_json,
            empty_floor_bag=args.empty_floor_bag,
            threads=args.threads,
            skip_da=args.skip_da,
            skip_midas=args.skip_midas,
            allow_download=args.allow_download,
            da_openvino_dir=args.da_openvino_dir,
            midas_openvino_dir=args.midas_openvino_dir,
            midas_scale_s=args.midas_scale_s,
            midas_shift_t=args.midas_shift_t,
            midas_calib_json=args.midas_calib_json,
        )
    elif args.empty_floor_bag:
        evaluate_empty_floor_bag(
            args.empty_floor_bag,
            args.output_dir,
            start_s=args.start_s,
            end_s=args.end_s,
            threads=args.threads,
            skip_da=args.skip_da,
            skip_midas=args.skip_midas,
            allow_download=args.allow_download,
            da_openvino_dir=args.da_openvino_dir,
            midas_openvino_dir=args.midas_openvino_dir,
            midas_scale_s=args.midas_scale_s,
            midas_shift_t=args.midas_shift_t,
            midas_calib_json=args.midas_calib_json,
        )
    else:
        parser.error("Provide one of --dry-run-bag, --sheet, --empty-floor-bag, --generate-roi-template, --export-midas-openvino, or --fit-midas-calib")


if __name__ == "__main__":
    main()
