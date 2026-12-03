#!/usr/bin/env python3
"""Evaluate deployed V-LiDAR OpenVINO channel-0 floor segmentation against manual GT polygons."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

JINT = Path(__file__).resolve().parents[1]
ROOT = JINT.parent
DEFAULT_ANNOTATIONS = JINT / "analysis/floor_gt_labeling/floor_gt_annotations.json"
DEFAULT_MANIFEST = JINT / "analysis/floor_gt_labeling/frames_manifest.csv"
DEFAULT_IMAGES_DIR = JINT / "analysis/floor_gt_labeling"
DEFAULT_MODEL_DIR = ROOT / "src/freespace_detection/scripts/best_openvino_model"
OUT_FRAMES_CSV = JINT / "analysis/evidence/floor_segmentation_gt_frames.csv"
OUT_SUMMARY_CSV = JINT / "analysis/evidence/floor_segmentation_gt_summary.csv"

GRID_W = 320
GRID_H = 256
Y_MIN_SCAN = 120
MIN_SCAN_PIXELS = 50
CONF_THRESH = 0.15
CLOSING_KSIZE = 7
CLOSING_ITERS = 2


def rasterize_polygons_to_grid(
    polygons: list[list[list[float]]],
    orig_w: int,
    orig_h: int,
    grid_w: int = GRID_W,
    grid_h: int = GRID_H,
    hole_flags: list[bool] | None = None,
) -> np.ndarray:
    """Rasterize manual polygons (with optional interior obstacle holes) onto the 320x256 model grid."""
    gt = np.zeros((grid_h, grid_w), dtype=np.uint8)
    sx = float(grid_w) / float(orig_w)
    sy = float(grid_h) / float(orig_h)
    flags = hole_flags if hole_flags is not None else [False] * len(polygons)
    for poly, is_hole in zip(polygons, flags):
        if is_hole or len(poly) < 3:
            continue
        pts = np.asarray([[round(x * sx), round(y * sy)] for x, y in poly], dtype=np.int32)
        cv2.fillPoly(gt, [pts], 1)
    for poly, is_hole in zip(polygons, flags):
        if not is_hole or len(poly) < 3:
            continue
        pts = np.asarray([[round(x * sx), round(y * sy)] for x, y in poly], dtype=np.int32)
        cv2.fillPoly(gt, [pts], 0)
    return gt.astype(bool)


def extract_deployed_masks(ov_model, bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return (raw_full_320x256_bool, deployed_scan_band_136x320_bool) for channel 0."""
    small = cv2.resize(bgr, (GRID_W, GRID_H), interpolation=cv2.INTER_LINEAR)
    res = ov_model.predict(small, imgsz=(GRID_H, GRID_W), conf=CONF_THRESH, verbose=False)[0]

    raw_full = np.zeros((GRID_H, GRID_W), dtype=bool)
    scan_union = np.zeros((GRID_H, GRID_W), dtype=np.uint8)
    if res.boxes is not None and res.masks is not None:
        cls_arr = res.boxes.cls.cpu().numpy().astype(int)
        masks = res.masks.data.cpu().numpy()
        for c, m in zip(cls_arr, masks):
            if c != 0:
                continue
            mb = m > 0.5
            if mb.shape != (GRID_H, GRID_W):
                mb = cv2.resize(mb.astype(np.uint8), (GRID_W, GRID_H), interpolation=cv2.INTER_NEAREST) > 0
            raw_full |= mb
            if int(mb[Y_MIN_SCAN:, :].sum()) >= MIN_SCAN_PIXELS:
                scan_union[mb] = 255

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (CLOSING_KSIZE, CLOSING_KSIZE))
    closed = cv2.morphologyEx(scan_union, cv2.MORPH_CLOSE, kernel, iterations=CLOSING_ITERS) > 0
    return raw_full, closed[Y_MIN_SCAN:, :]


def compute_binary_metrics(pred: np.ndarray, gt: np.ndarray) -> dict[str, float]:
    """Compute IoU, Precision, Recall, and F1 for a binary frame pair."""
    tp = int(np.logical_and(pred, gt).sum())
    fp = int(np.logical_and(pred, ~gt).sum())
    fn = int(np.logical_and(~pred, gt).sum())
    union = tp + fp + fn

    # Handle zero-ground-truth frames explicitly without NaN traps when pred is also empty
    iou = 1.0 if union == 0 else tp / union
    precision = 1.0 if (tp + fp) == 0 and fn == 0 else (tp / (tp + fp) if (tp + fp) > 0 else 0.0)
    recall = 1.0 if (tp + fn) == 0 and fp == 0 else (tp / (tp + fn) if (tp + fn) > 0 else 0.0)
    f1 = 1.0 if (2 * tp + fp + fn) == 0 else (2 * tp) / (2 * tp + fp + fn)
    return {
        "tp": tp,
        "fp": fp,
        "fn": fn,
        "iou": float(iou),
        "precision": float(precision),
        "recall": float(recall),
        "f1": float(f1),
    }


def summarize_group(rows: list[dict], prefix: str) -> dict[str, float]:
    """Compute macro mean/std/median/IQR and pooled micro IoU/P/R for a cohort or all frames."""
    vals_iou = np.array([r[f"{prefix}_iou"] for r in rows], dtype=float)
    vals_p = np.array([r[f"{prefix}_precision"] for r in rows], dtype=float)
    vals_r = np.array([r[f"{prefix}_recall"] for r in rows], dtype=float)

    tp_sum = sum(int(r[f"{prefix}_tp"]) for r in rows)
    fp_sum = sum(int(r[f"{prefix}_fp"]) for r in rows)
    fn_sum = sum(int(r[f"{prefix}_fn"]) for r in rows)
    micro_iou = tp_sum / (tp_sum + fp_sum + fn_sum) if (tp_sum + fp_sum + fn_sum) > 0 else 1.0
    micro_p = tp_sum / (tp_sum + fp_sum) if (tp_sum + fp_sum) > 0 else 0.0
    micro_r = tp_sum / (tp_sum + fn_sum) if (tp_sum + fn_sum) > 0 else 0.0

    def iqr(arr: np.ndarray) -> float:
        return float(np.percentile(arr, 75) - np.percentile(arr, 25))

    return {
        f"{prefix}_iou_mean": round(float(vals_iou.mean()), 4),
        f"{prefix}_iou_std": round(float(vals_iou.std(ddof=1)) if len(vals_iou) > 1 else 0.0, 4),
        f"{prefix}_iou_median": round(float(np.median(vals_iou)), 4),
        f"{prefix}_iou_iqr": round(iqr(vals_iou), 4),
        f"{prefix}_precision_mean": round(float(vals_p.mean()), 4),
        f"{prefix}_precision_std": round(float(vals_p.std(ddof=1)) if len(vals_p) > 1 else 0.0, 4),
        f"{prefix}_recall_mean": round(float(vals_r.mean()), 4),
        f"{prefix}_recall_std": round(float(vals_r.std(ddof=1)) if len(vals_r) > 1 else 0.0, 4),
        f"{prefix}_micro_iou": round(float(micro_iou), 4),
        f"{prefix}_micro_precision": round(float(micro_p), 4),
        f"{prefix}_micro_recall": round(float(micro_r), 4),
    }


def run_self_test() -> None:
    """Verify polygon rasterization and metric calculations on a synthetic square without modifying files."""
    poly = [[[100.0, 128.0], [300.0, 128.0], [300.0, 256.0], [100.0, 256.0]]]
    gt = rasterize_polygons_to_grid(poly, orig_w=640, orig_h=512)
    assert gt.shape == (GRID_H, GRID_W)
    exact = compute_binary_metrics(gt, gt)
    assert exact["iou"] == 1.0 and exact["precision"] == 1.0 and exact["recall"] == 1.0
    half = np.zeros_like(gt)
    half[:, :100] = gt[:, :100]
    m_half = compute_binary_metrics(half, gt)
    assert abs(m_half["precision"] - 1.0) < 1e-9 and 0.45 < m_half["recall"] < 0.55
    print("Self-test passed (rasterizer + exact/partial IoU, Precision, Recall verified).")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--annotations", type=Path, default=DEFAULT_ANNOTATIONS)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--images-root", type=Path, default=DEFAULT_IMAGES_DIR)
    parser.add_argument("--model-dir", type=Path, default=DEFAULT_MODEL_DIR)
    parser.add_argument("--out-frames", type=Path, default=OUT_FRAMES_CSV)
    parser.add_argument("--out-summary", type=Path, default=OUT_SUMMARY_CSV)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    from ultralytics import YOLO

    if not args.annotations.exists():
        raise FileNotFoundError(
            f"Missing human annotations JSON: {args.annotations}. Export from label_tool.html first."
        )

    payload = json.loads(args.annotations.read_text(encoding="utf-8"))
    ann_frames = payload.get("frames", payload) if isinstance(payload, dict) else payload
    ann_by_id = {f["sample_id"]: f for f in ann_frames}

    with args.manifest.open("r", encoding="utf-8", newline="") as f:
        manifest_rows = list(csv.DictReader(f))

    missing = [r["sample_id"] for r in manifest_rows if not ann_by_id.get(r["sample_id"], {}).get("annotated")]
    if missing:
        raise RuntimeError(f"{len(missing)} frames are not annotated yet (first 5: {missing[:5]})")

    ov_model = YOLO(str(args.model_dir), task="segment")
    frame_results = []
    for row in manifest_rows:
        sid = row["sample_id"]
        ann = ann_by_id[sid]
        bgr = cv2.imread(str(args.images_root / row["file"]), cv2.IMREAD_COLOR)
        if bgr is None:
            raise FileNotFoundError(args.images_root / row["file"])

        orig_h, orig_w = bgr.shape[:2]
        gt_full = rasterize_polygons_to_grid(
            ann["polygons"],
            orig_w=orig_w,
            orig_h=orig_h,
            hole_flags=ann.get("hole_flags"),
        )
        gt_band = gt_full[Y_MIN_SCAN:, :]
        pred_raw_full, pred_band_closed = extract_deployed_masks(ov_model, bgr)

        m_raw = compute_binary_metrics(pred_raw_full, gt_full)
        m_band = compute_binary_metrics(pred_band_closed, gt_band)

        rec = {
            "sample_num": int(row["sample_num"]),
            "sample_id": sid,
            "cohort_id": row["cohort_id"],
            "bag_name": row["bag_name"],
            "frame_index": int(row["frame_index"]),
            "gt_full_pct": round(100.0 * float(gt_full.mean()), 2),
            "gt_band_pct": round(100.0 * float(gt_band.mean()), 2),
        }
        for prefix, m in (("raw_full", m_raw), ("deployed_band", m_band)):
            for k, v in m.items():
                rec[f"{prefix}_{k}"] = round(v, 4) if isinstance(v, float) else v
        frame_results.append(rec)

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

    args.out_frames.parent.mkdir(parents=True, exist_ok=True)
    with args.out_frames.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(frame_results[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(frame_results)

    with args.out_summary.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(summary_rows)

    print(f"Wrote {args.out_frames} and {args.out_summary}")
    for s in summary_rows:
        print(
            f"  {s['cohort_id']:6s} (n={s['n_frames']:2d}) | "
            f"RawFull IoU={s['raw_full_iou_mean']:.3f} P={s['raw_full_precision_mean']:.3f} R={s['raw_full_recall_mean']:.3f} | "
            f"ScanBand IoU={s['deployed_band_iou_mean']:.3f} (IQR={s['deployed_band_iou_iqr']:.3f}) "
            f"P={s['deployed_band_precision_mean']:.3f} R={s['deployed_band_recall_mean']:.3f}"
        )


if __name__ == "__main__":
    main()
