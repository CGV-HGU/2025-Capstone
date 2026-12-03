#!/usr/bin/env python3
"""Measure OpenVINO FP16 model size (.xml+.bin), isolated Peak RSS, and CPU usage on the 198 steady frames."""

import argparse
import csv
import json
import os
from pathlib import Path
import resource
import sqlite3
import subprocess
import sys
import tempfile
import time

import numpy as np

JINT = Path(__file__).resolve().parents[1]
ROOT = JINT.parent
ANALYSIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(ANALYSIS_DIR))
sys.path.insert(0, str(ROOT / "experiments"))

RUN01_DB = Path.home() / "data/bags/vlidar_run01/vlidar_run01_0.db3"
RUN02_DB = Path.home() / "data/bags/vlidar_run02/vlidar_run02_0.db3"
DEFAULT_OUT = JINT / "analysis/evidence/bench_jint_cpu_openvino_resources.csv"
VLIDAR_OV_DIR = ROOT / "src/freespace_detection/scripts/best_openvino_model"


def extract_198_clip_frames(db_path: Path, max_frames: int = 100) -> np.ndarray:
    """Extract the exact uniformly sampled frames (index 0 = warmup, 1..99 = steady) matching Table 4."""
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    cur = conn.cursor()
    cur.execute("SELECT id, name, type FROM topics")
    topics = {row[1]: (row[0], row[2]) for row in cur.fetchall()}
    img_topic = next(t for t in topics if "image" in t)
    topic_id, topic_type_name = topics[img_topic]
    cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp",
        (topic_id,),
    )
    img_rows = cur.fetchall()
    conn.close()

    total = len(img_rows)
    if total > max_frames:
        step = max(1, total // max_frames)
        img_rows = img_rows[::step][:max_frames]

    img_type = get_message(topic_type_name)
    bridge = CvBridge()
    frames = [
        bridge.imgmsg_to_cv2(deserialize_message(payload, img_type), "bgr8")
        for _, payload in img_rows
    ]
    return np.stack(frames, axis=0)


def model_ir_size_bytes(model_dir: Path) -> tuple[int, int, int]:
    """Return (xml_bytes, bin_bytes, total_bytes) for an OpenVINO IR directory."""
    xmls = sorted(model_dir.glob("*.xml"))
    bins = sorted(model_dir.glob("*.bin"))
    xml_b = sum(p.stat().st_size for p in xmls)
    bin_b = sum(p.stat().st_size for p in bins)
    return xml_b, bin_b, xml_b + bin_b


def export_hf_dav2_to_openvino(model_id: str, out_dir: Path, input_hw: tuple[int, int] = (518, 686)) -> Path:
    """Export a cached HuggingFace Depth Anything V2 model to OpenVINO FP16 IR."""
    import openvino as ov
    import torch
    from transformers import AutoModelForDepthEstimation

    class _DepthWrapper(torch.nn.Module):
        def __init__(self, inner):
            super().__init__()
            self.inner = inner

        def forward(self, pixel_values):
            return self.inner(pixel_values=pixel_values).predicted_depth

    out_dir.mkdir(parents=True, exist_ok=True)
    hf_model = AutoModelForDepthEstimation.from_pretrained(model_id, local_files_only=True).to("cpu")
    hf_model.eval()
    wrapped = _DepthWrapper(hf_model).eval()
    dummy = torch.randn(1, 3, input_hw[0], input_hw[1], dtype=torch.float32)
    with torch.no_grad():
        _ = wrapped(dummy)
    ov_model = ov.convert_model(wrapped, example_input=dummy)
    xml_path = out_dir / "model.xml"
    ov.save_model(ov_model, str(xml_path), compress_to_fp16=True)
    return xml_path


def read_proc_vmhwm_kib() -> int:
    """Read true OS peak RSS (VmHWM in KiB) for the current process, ignoring parent vfork peaks."""
    for line in Path("/proc/self/status").read_text(encoding="utf-8").splitlines():
        if line.startswith("VmHWM:"):
            parts = line.split()
            return int(parts[1])
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss


def run_worker(args) -> None:
    """Run one isolated model benchmark on pre-extracted frames and emit JSON metrics."""
    import cv2
    import psutil
    import torch
    from eval_static_gt_baselines import (
        DepthToLaserScanProjector,
        MetricDepthAnythingV2Wrapper,
        MiDaSBaselineWrapper,
        VLiDARBenchWrapper,
        configure_cpu_runtime,
    )

    configure_cpu_runtime(args.threads)
    proc = psutil.Process(os.getpid())

    run01 = np.load(args.run01_npy, mmap_mode="r")
    run02 = np.load(args.run02_npy, mmap_mode="r")
    model_dir = Path(args.model_dir)
    h, w = int(run01.shape[1]), int(run01.shape[2])

    rss_before_load_mb = proc.memory_info().rss / (1024.0 * 1024.0)

    if args.model_key == "vlidar_ov_4t":
        import openvino as ov

        orig_compile = ov.Core.compile_model

        def pinned_compile(self, model, device_name=None, config=None, *cargs, **ckwargs):
            return orig_compile(
                self,
                model,
                "CPU",
                {"INFERENCE_NUM_THREADS": str(args.threads), "NUM_STREAMS": "1"},
            )

        ov.Core.compile_model = pinned_compile
        label = "V-LiDAR (YOLO11n-seg + 2D LUT)"
        input_hw = "256x320"
        wrapper = VLiDARBenchWrapper(ROOT / "src/freespace_detection/scripts", use_openvino=True, device="cpu")

        def run_one(bgr):
            _, _, e2e_ms = wrapper.infer_with_timing(bgr)
            return e2e_ms

    elif args.model_key == "vlidar_ov":
        label = "V-LiDAR (YOLO11n-seg + 2D LUT, OV auto)"
        input_hw = "256x320"
        wrapper = VLiDARBenchWrapper(ROOT / "src/freespace_detection/scripts", use_openvino=True, device="cpu")

        def run_one(bgr):
            _, _, e2e_ms = wrapper.infer_with_timing(bgr)
            return e2e_ms

    elif args.model_key == "vlidar_pure_ov_4t":
        import openvino as ov

        label = "V-LiDAR (Pure OpenVINO+CV2, 4T/1S)"
        input_hw = "256x320"
        scripts = ROOT / "src/freespace_detection/scripts"
        col_lut = np.load(scripts / "col_to_ch_lut.npy")
        dist_lut = np.load(scripts / "distance_lut_2d.npy")
        row_indices = np.arange(120, 256)[:, None]
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        core = ov.Core()
        compiled = core.compile_model(
            str(model_dir / "best.xml"),
            "CPU",
            {"INFERENCE_NUM_THREADS": str(args.threads), "NUM_STREAMS": "1"},
        )
        out0, out1 = compiled.output(0), compiled.output(1)

        def run_one(bgr):
            t0 = time.perf_counter()
            small = cv2.resize(bgr, (320, 256), interpolation=cv2.INTER_LINEAR)
            blob = (
                np.ascontiguousarray(small[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32)[None, ...]
                / 255.0
            )
            res = compiled([blob])
            det = res[out0][0]
            proto = res[out1][0]
            cls0_scores = det[4, :]
            keep = cls0_scores > 0.15
            mask = np.zeros((256, 320), dtype=np.uint8)
            if np.any(keep):
                boxes = det[:4, keep].T
                confs = cls0_scores[keep]
                coeffs = det[6:, keep].T
                xyxy = np.empty_like(boxes)
                xyxy[:, 0] = boxes[:, 0] - boxes[:, 2] / 2
                xyxy[:, 1] = boxes[:, 1] - boxes[:, 3] / 2
                xyxy[:, 2] = boxes[:, 0] + boxes[:, 2] / 2
                xyxy[:, 3] = boxes[:, 1] + boxes[:, 3] / 2
                idxs = cv2.dnn.NMSBoxes(xyxy.tolist(), confs.tolist(), 0.15, 0.7)
                if len(idxs) > 0:
                    idxs = np.asarray(idxs).reshape(-1)
                    raw_masks = (coeffs[idxs] @ proto.reshape(32, -1)).reshape(-1, 64, 80)
                    for k_idx, m64 in enumerate(raw_masks):
                        x1, y1, x2, y2 = xyxy[idxs[k_idx]]
                        m_up = cv2.resize(1.0 / (1.0 + np.exp(-m64)), (320, 256), interpolation=cv2.INTER_LINEAR)
                        bx1, by1 = max(0, int(np.floor(x1))), max(0, int(np.floor(y1)))
                        bx2, by2 = min(320, int(np.ceil(x2))), min(256, int(np.ceil(y2)))
                        mb = np.zeros((256, 320), dtype=np.uint8)
                        if bx2 > bx1 and by2 > by1:
                            mb[by1:by2, bx1:bx2] = (m_up[by1:by2, bx1:bx2] > 0.5).astype(np.uint8)
                        if int(mb[120:, :].sum()) >= 50:
                            mask |= mb
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
            ch_dist = np.full(141, np.inf, dtype=np.float32)
            obs_rows = np.where(mask[120:, :] == 0, row_indices, -1)
            max_y = obs_rows.max(axis=0)
            valid_cols = np.where(max_y >= 0)[0]
            if valid_cols.size > 0:
                dists = dist_lut[max_y[valid_cols], valid_cols]
                np.minimum.at(ch_dist, col_lut[valid_cols], dists)
            _ = ch_dist[::-1].copy()
            return (time.perf_counter() - t0) * 1000.0

    elif args.model_key == "midas_ov":
        label = "MiDaS v2.1 Small"
        input_hw = "192x256"
        projector = DepthToLaserScanProjector(h, w)
        wrapper = MiDaSBaselineWrapper(
            scale_s=1.0, shift_t=0.0, device="cpu", openvino_dir=model_dir, threads=args.threads
        )

        def run_one(bgr):
            _, _, _, e2e_ms = wrapper.infer_depth_and_latency(bgr, projector=projector)
            return e2e_ms

    elif args.model_key == "dav2_rel_ov":
        label = "Depth Anything V2 Small (rel.)"
        input_hw = "518x686"
        projector = DepthToLaserScanProjector(h, w)
        wrapper = MetricDepthAnythingV2Wrapper(
            model_id="depth-anything/Depth-Anything-V2-Small-hf",
            device="cpu",
            local_files_only=True,
            openvino_dir=model_dir,
            threads=args.threads,
        )

        def run_one(bgr):
            _, _, _, e2e_ms = wrapper.infer_depth_and_latency(bgr, projector=projector)
            return e2e_ms

    elif args.model_key == "dav2_metric_ov":
        label = "Depth Anything V2 Metric Indoor Small"
        input_hw = "518x686"
        projector = DepthToLaserScanProjector(h, w)
        wrapper = MetricDepthAnythingV2Wrapper(
            model_id="depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf",
            device="cpu",
            local_files_only=True,
            openvino_dir=model_dir,
            threads=args.threads,
        )

        def run_one(bgr):
            _, _, _, e2e_ms = wrapper.infer_depth_and_latency(bgr, projector=projector)
            return e2e_ms

    else:
        raise ValueError(f"Unknown model key: {args.model_key}")

    rss_after_load_mb = proc.memory_info().rss / (1024.0 * 1024.0)

    # Warm up on clip 1 frame 0, then time 99 steady frames; repeat for clip 2
    e2e_samples: list[float] = []
    peak_rss_kib = read_proc_vmhwm_kib()

    # Initial warmup on clip 1 frame 0
    _ = run_one(np.asarray(run01[0]))
    cpu_start = proc.cpu_times()
    wall_start = time.perf_counter()

    for idx in range(1, len(run01)):
        e2e_samples.append(run_one(np.asarray(run01[idx])))
        if idx % 20 == 0:
            peak_rss_kib = max(peak_rss_kib, read_proc_vmhwm_kib())

    # Clip 2: skip warmup frame 0 (matching Table 4's 1+99+1+99 schedule)
    _ = run_one(np.asarray(run02[0]))
    for idx in range(1, len(run02)):
        e2e_samples.append(run_one(np.asarray(run02[idx])))
        if idx % 20 == 0:
            peak_rss_kib = max(peak_rss_kib, read_proc_vmhwm_kib())

    wall_s = time.perf_counter() - wall_start
    cpu_end = proc.cpu_times()
    peak_rss_kib = max(peak_rss_kib, read_proc_vmhwm_kib())

    cpu_user_s = cpu_end.user - cpu_start.user
    cpu_sys_s = cpu_end.system - cpu_start.system
    cpu_total_s = cpu_user_s + cpu_sys_s
    cpu_pct_single_core = 100.0 * cpu_total_s / wall_s
    logical_cpus = os.cpu_count() or 1
    cpu_pct_system = cpu_pct_single_core / logical_cpus

    xml_b, bin_b, total_b = model_ir_size_bytes(model_dir)
    out = {
        "model": label,
        "backend": "OpenVINO FP16",
        "input_hw": input_hw,
        "n_steady_frames": len(e2e_samples),
        "threads": args.threads,
        "xml_kb": round(xml_b / 1024.0, 2),
        "bin_mb": round(bin_b / (1024.0 * 1024.0), 2),
        "ir_total_mb": round(total_b / (1024.0 * 1024.0), 2),
        "rss_before_load_mb": round(rss_before_load_mb, 2),
        "rss_after_load_mb": round(rss_after_load_mb, 2),
        "peak_rss_mb": round(peak_rss_kib / 1024.0, 2),
        "e2e_mean_ms": round(float(np.mean(e2e_samples)), 2),
        "wall_time_s": round(wall_s, 3),
        "cpu_time_s": round(cpu_total_s, 3),
        "cpu_pct_of_one_core": round(cpu_pct_single_core, 1),
        "cpu_pct_of_system_22": round(cpu_pct_system, 1),
        "effective_cores_used": round(cpu_total_s / wall_s, 2),
    }
    Path(args.result_json).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--model-key", type=str, default="")
    parser.add_argument("--model-dir", type=str, default="")
    parser.add_argument("--run01-npy", type=str, default="")
    parser.add_argument("--run02-npy", type=str, default="")
    parser.add_argument("--result-json", type=str, default="")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--output-csv", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    if args.worker:
        run_worker(args)
        return

    from eval_static_gt_baselines import export_midas_to_openvino

    with tempfile.TemporaryDirectory(prefix="jint_ov_res_") as tmp:
        tmp_dir = Path(tmp)
        print("Extracting exact 100+100 frames from DS-M1 bags...")
        run01_arr = extract_198_clip_frames(RUN01_DB, max_frames=100)
        run02_arr = extract_198_clip_frames(RUN02_DB, max_frames=100)
        run01_npy = tmp_dir / "run01.npy"
        run02_npy = tmp_dir / "run02.npy"
        np.save(run01_npy, run01_arr)
        np.save(run02_npy, run02_arr)

        midas_ov_dir = tmp_dir / "midas_ov"
        dav2_rel_ov_dir = tmp_dir / "dav2_rel_ov"
        dav2_met_ov_dir = tmp_dir / "dav2_metric_ov"

        print("Exporting MiDaS OpenVINO FP16 IR...")
        export_midas_to_openvino(midas_ov_dir, input_hw=(192, 256))
        print("Exporting DA-V2 Small (rel.) OpenVINO FP16 IR...")
        export_hf_dav2_to_openvino("depth-anything/Depth-Anything-V2-Small-hf", dav2_rel_ov_dir, (518, 686))
        print("Exporting DA-V2 Metric Indoor Small OpenVINO FP16 IR...")
        export_hf_dav2_to_openvino("depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf", dav2_met_ov_dir, (518, 686))

        specs = [
            ("vlidar_ov_4t", VLIDAR_OV_DIR),
            ("vlidar_pure_ov_4t", VLIDAR_OV_DIR),
            ("vlidar_ov", VLIDAR_OV_DIR),
            ("midas_ov", midas_ov_dir),
            ("dav2_rel_ov", dav2_rel_ov_dir),
            ("dav2_metric_ov", dav2_met_ov_dir),
        ]

        rows = []
        base_env = os.environ.copy()
        base_env["OMP_NUM_THREADS"] = str(args.threads)
        base_env["MKL_NUM_THREADS"] = str(args.threads)
        base_env["OPENBLAS_NUM_THREADS"] = str(args.threads)
        base_env["OMP_WAIT_POLICY"] = "PASSIVE"
        base_env["KMP_BLOCKTIME"] = "0"

        for key, mdir in specs:
            rjson = tmp_dir / f"{key}.json"
            print(f"Running isolated subprocess benchmark for {key}...")
            subprocess.run(
                [
                    sys.executable,
                    __file__,
                    "--worker",
                    "--model-key",
                    key,
                    "--model-dir",
                    str(mdir),
                    "--run01-npy",
                    str(run01_npy),
                    "--run02-npy",
                    str(run02_npy),
                    "--result-json",
                    str(rjson),
                    "--threads",
                    str(args.threads),
                ],
                env=base_env,
                check=True,
            )
            row = json.loads(rjson.read_text(encoding="utf-8"))
            rows.append(row)
            print(
                f"  -> {row['model']}: IR={row['ir_total_mb']} MB, "
                f"PeakRSS={row['peak_rss_mb']} MB, E2E={row['e2e_mean_ms']} ms, "
                f"CPU={row['cpu_time_s']}s/{row['wall_time_s']}s ({row['cpu_pct_of_one_core']}% / 1-core, {row['cpu_pct_of_system_22']}% sys)"
            )

    args.output_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.output_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {args.output_csv}")


if __name__ == "__main__":
    main()
