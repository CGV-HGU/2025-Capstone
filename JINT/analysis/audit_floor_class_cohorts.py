#!/usr/bin/env python3
"""Audit YOLO11n-seg channel 0 vs channel 1 activations across all retained RGB cohorts."""

import csv
from pathlib import Path

from cv_bridge import CvBridge
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from ultralytics import YOLO

from bag_sqlite import bag_messages, bag_metadata

JINT = Path(__file__).resolve().parents[1]
BAGS_DIR = Path.home() / "data/bags"
MODEL_DIR = JINT.parent / "src/freespace_detection/scripts/best_openvino_model"
PT_PATH = JINT.parent / "src/freespace_detection/scripts/best.pt"
OUTPUT_CSV = JINT / "analysis/evidence/floor_class_cohort_check.csv"

COHORTS = (
    ("DS-C1", ("nav_class5_01", "nav_class5_10", "nav_class5_20")),
    ("DS-B2", ("nav_c_bridge_04", "nav_c_bridge_14", "nav_c_bridge_19")),
    ("DS-H2", ("nav_day_light_01", "nav_day_light_10", "nav_day_light_20")),
    ("DS-H3", ("vlidar_hall_range_01_check_20261130_164635", "vlidar_hall_range_04_check_20261130_165344")),
    ("DS-P1", ("nav_test_11_26", "nav_trail_1_26")),
    ("DS-M1", ("vlidar_run01", "vlidar_run02")),
)


def main():
    ov_model = YOLO(str(MODEL_DIR), task="segment")
    pt_model = YOLO(str(PT_PATH), task="segment")
    bridge = CvBridge()
    rows = []

    for cohort_id, bag_names in COHORTS:
        frames = 0
        ov_cls0_any = 0
        ov_cls0_band = 0
        ov_cls1_any = 0
        pt_cls0_any = 0
        pt_cls1_any = 0
        upper_only_suppressed = 0
        mean_band_area_pct = []

        for bname in bag_names:
            bpath = BAGS_DIR / bname
            if not bpath.exists():
                raise FileNotFoundError(bpath)
            info = bag_metadata(bpath)
            count = next(t["message_count"] for t in info["topics_with_message_count"]
                         if t["topic_metadata"]["name"] == "/camera/image_raw")
            if count < 20:
                raise ValueError(f"{bpath}: only {count} camera frames")
            indices = set(range(0, count, count // 20)[:20])
            for idx, (_, _, payload) in enumerate(bag_messages(bpath, info, ("/camera/image_raw",))):
                if idx not in indices:
                    continue
                msg = deserialize_message(payload, Image)
                bgr = bridge.imgmsg_to_cv2(msg, "bgr8")
                frames += 1

                ov_res = ov_model.predict(bgr, imgsz=(256, 320), conf=0.15, verbose=False)[0]
                if ov_res.boxes is not None and ov_res.masks is not None:
                    cls_arr = ov_res.boxes.cls.cpu().numpy().astype(int)
                    masks = ov_res.masks.data.cpu().numpy()
                    ov_cls0_any += int(np.any(cls_arr == 0))
                    ov_cls1_any += int(np.any(cls_arr == 1))
                    band_union = np.zeros_like(masks[0][120:, :], dtype=bool)
                    up_px = 0
                    for c, m in zip(cls_arr, masks):
                        if c == 0:
                            mb = m > 0.5
                            band_union |= mb[120:, :]
                            up_px += int(mb[:120, :].sum())
                    band_px = int(band_union.sum())
                    if band_px >= 50:
                        ov_cls0_band += 1
                        mean_band_area_pct.append(100.0 * band_px / band_union.size)
                    elif up_px >= 50:
                        upper_only_suppressed += 1

                pt_res = pt_model.predict(bgr, imgsz=(256, 320), conf=0.15, device="cpu", verbose=False)[0]
                if pt_res.boxes is not None and pt_res.masks is not None:
                    pt_cls = pt_res.boxes.cls.cpu().numpy().astype(int)
                    pt_cls0_any += int(np.any(pt_cls == 0))
                    pt_cls1_any += int(np.any(pt_cls == 1))

        rows.append({
            "cohort_id": cohort_id,
            "bags_sampled": len(bag_names),
            "frames_sampled": frames,
            "ov_cls0_detected": ov_cls0_any,
            "ov_cls0_scan_band": ov_cls0_band,
            "ov_cls0_upper_only_suppressed": upper_only_suppressed,
            "ov_cls1_detected": ov_cls1_any,
            "pt_cls0_detected": pt_cls0_any,
            "pt_cls1_detected": pt_cls1_any,
            "mean_scan_band_floor_pct": round(float(np.mean(mean_band_area_pct)), 2) if mean_band_area_pct else 0.0,
        })

    OUTPUT_CSV.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT_CSV.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
