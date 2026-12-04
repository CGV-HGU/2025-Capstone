#!/usr/bin/env python3
"""Extract 36 unbiased RGB frames (6 cohorts x 6 frames) and build a blind HTML polygon labeler."""

import csv
import json
from pathlib import Path

import cv2
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

from bag_sqlite import bag_messages, bag_metadata

JINT = Path(__file__).resolve().parents[1]
BAGS_DIR = Path.home() / "data/bags"
LABEL_DIR = JINT / "analysis/floor_gt_labeling"
IMAGES_DIR = LABEL_DIR / "images"
MANIFEST_CSV = LABEL_DIR / "frames_manifest.csv"
TOOL_HTML = LABEL_DIR / "label_tool.html"
SERVE_SH = LABEL_DIR / "open_labeler.sh"

# Unbiased deterministic cohort allocation: 6 frames per cohort, stratified uniform sampling.
COHORT_ALLOCATION = (
    ("DS-C1", (("nav_class5_01", 2), ("nav_class5_10", 2), ("nav_class5_20", 2))),
    ("DS-B2", (("nav_c_bridge_04", 2), ("nav_c_bridge_14", 2), ("nav_c_bridge_19", 2))),
    ("DS-H2", (("nav_day_light_01", 2), ("nav_day_light_10", 2), ("nav_day_light_20", 2))),
    (
        "DS-H3",
        (
            ("vlidar_hall_range_01_check_20261130_164635", 3),
            ("vlidar_hall_range_04_check_20261130_165344", 3),
        ),
    ),
    ("DS-P1", (("nav_test_11_26", 3), ("nav_trail_1_26", 3))),
    ("DS-M1", (("vlidar_run01", 3), ("vlidar_run02", 3))),
)

HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>V-LiDAR Blind Floor GT Polygon Labeler (36 Frames)</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --border: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --danger: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    display: flex;
    height: 100vh;
    overflow: hidden;
  }
  aside {
    width: 310px;
    min-width: 280px;
    background: var(--panel);
    border-right: 1px solid var(--border);
    display: flex;
    flex-direction: column;
  }
  .sidebar-header {
    padding: 12px 14px;
    border-bottom: 1px solid var(--border);
  }
  .sidebar-header h1 {
    font-size: 15px;
    margin: 0 0 4px 0;
  }
  .sidebar-header p {
    font-size: 12px;
    color: var(--muted);
    margin: 0;
  }
  .progress-bar {
    height: 6px;
    background: #0f172a;
    border-radius: 3px;
    margin-top: 8px;
    overflow: hidden;
  }
  .progress-fill {
    height: 100%;
    background: var(--ok);
    width: 0%;
    transition: width 0.2s;
  }
  .frame-list {
    flex: 1;
    overflow-y: auto;
    padding: 6px;
  }
  .frame-item {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 7px 9px;
    margin-bottom: 4px;
    border-radius: 6px;
    cursor: pointer;
    font-size: 12px;
    border: 1px solid transparent;
    background: rgba(15, 23, 42, 0.45);
  }
  .frame-item:hover { border-color: var(--accent); }
  .frame-item.active {
    background: rgba(56, 189, 248, 0.16);
    border-color: var(--accent);
  }
  .badge {
    font-size: 10px;
    padding: 2px 6px;
    border-radius: 999px;
    font-weight: 600;
  }
  .badge.done { background: rgba(34, 197, 94, 0.2); color: #86efac; }
  .badge.todo { background: rgba(148, 163, 184, 0.2); color: #cbd5e1; }
  .badge.empty { background: rgba(245, 158, 11, 0.22); color: #fcd34d; }

  main {
    flex: 1;
    display: flex;
    flex-direction: column;
    min-width: 0;
  }
  .toolbar {
    padding: 8px 12px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    align-items: center;
  }
  button, label.btn {
    background: #334155;
    color: var(--text);
    border: 1px solid #475569;
    border-radius: 6px;
    padding: 6px 10px;
    font-size: 12px;
    cursor: pointer;
    user-select: none;
  }
  button:hover, label.btn:hover { background: #475569; }
  button.primary { background: #0284c7; border-color: #0ea5e9; }
  button.primary:hover { background: #0369a1; }
  button.ok { background: #15803d; border-color: #22c55e; }
  button.ok:hover { background: #166534; }
  button.warn { background: #b45309; border-color: #f59e0b; }
  button.danger { background: #991b1b; border-color: #ef4444; }
  .spacer { flex: 1; }
  .status-strip {
    padding: 6px 12px;
    background: #0b1120;
    border-bottom: 1px solid var(--border);
    font-size: 12px;
    color: var(--muted);
    display: flex;
    gap: 16px;
    flex-wrap: wrap;
  }
  .status-strip strong { color: var(--text); }

  .canvas-wrap {
    flex: 1;
    position: relative;
    overflow: hidden;
    background: #020617;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .stage {
    position: relative;
    transform-origin: 0 0;
  }
  .stage img {
    display: block;
    user-select: none;
    -webkit-user-drag: none;
    pointer-events: none;
  }
  .stage canvas {
    position: absolute;
    left: 0;
    top: 0;
    cursor: crosshair;
  }
  .help-footer {
    padding: 6px 12px;
    background: var(--panel);
    border-top: 1px solid var(--border);
    font-size: 11px;
    color: var(--muted);
  }
</style>
</head>
<body>
<aside>
  <div class="sidebar-header">
    <h1>Floor GT Polygon Labeler</h1>
    <p id="progressText">0 / 36 annotated</p>
    <div class="progress-bar"><div class="progress-fill" id="progressFill"></div></div>
  </div>
  <div class="frame-list" id="frameList"></div>
</aside>

<main>
  <div class="toolbar">
    <button id="prevBtn">&larr; Prev (A)</button>
    <button id="nextBtn">Next (D) &rarr;</button>
    <button id="closePolyBtn" class="primary">Close Polygon (Enter)</button>
    <button id="undoPtBtn">Undo Point (Z)</button>
    <button id="delPolyBtn" class="danger">Delete Last Poly</button>
    <button id="markEmptyBtn" class="warn">Mark No-Floor (0 polys)</button>
    <button id="toggleY120Btn">y=120 Line: ON</button>
    <button id="zoomInBtn">Zoom +</button>
    <button id="zoomOutBtn">Zoom -</button>
    <button id="zoomResetBtn">Fit (R)</button>
    <div class="spacer"></div>
    <label class="btn">Import JSON<input type="file" id="importInput" accept=".json" hidden /></label>
    <button id="exportBtn" class="ok">Export floor_gt_annotations.json</button>
  </div>
  <div class="status-strip">
    <span>Sample: <strong id="lblSample">-</strong></span>
    <span>Cohort: <strong id="lblCohort">-</strong></span>
    <span>Size: <strong id="lblSize">-</strong></span>
    <span>Closed polys: <strong id="lblPolys">0</strong></span>
    <span>Active vertices: <strong id="lblActive">0</strong></span>
    <span>Zoom: <strong id="lblZoom">100%</strong></span>
  </div>
  <div class="canvas-wrap" id="canvasWrap">
    <div class="stage" id="stage">
      <img id="frameImg" alt="Frame" />
      <canvas id="overlay"></canvas>
    </div>
  </div>
  <div class="help-footer">
    <strong>Blind Manual Annotation Guide:</strong> Left-click to place polygon vertices around the <em>entire visible traversable floor</em> (including beyond the dashed y=120 line).
    Double-click or press <strong>Enter</strong> to close a polygon. Right-click or <strong>Z</strong> undoes the last point. Shift+Drag or Middle-Drag pans when zoomed.
    Auto-saved locally in browser <code>localStorage</code>. Click <strong>Export floor_gt_annotations.json</strong> when finished.
  </div>
</main>

<script>
const FRAMES = __FRAMES_JSON__;
const STORAGE_KEY = "vlidar_blind_floor_gt_v1";

let annotations = {};
let currentIdx = 0;
let activePoly = [];
let showY120 = true;
let scale = 1.0;
let panX = 0.0;
let panY = 0.0;
let isPanning = false;
let panStartX = 0.0;
let panStartY = 0.0;

const frameListEl = document.getElementById("frameList");
const imgEl = document.getElementById("frameImg");
const canvasEl = document.getElementById("overlay");
const ctx = canvasEl.getContext("2d");
const stageEl = document.getElementById("stage");
const wrapEl = document.getElementById("canvasWrap");

function loadStorage() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (raw) annotations = JSON.parse(raw) || {};
  } catch (e) { annotations = {}; }
  for (const f of FRAMES) {
    if (!annotations[f.sample_id]) {
      annotations[f.sample_id] = {
        sample_id: f.sample_id,
        cohort_id: f.cohort_id,
        bag_name: f.bag_name,
        frame_index: f.frame_index,
        file: f.file,
        orig_width: f.orig_width,
        orig_height: f.orig_height,
        polygons: [],
        annotated: false
      };
    }
  }
}

function saveStorage() {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(annotations));
  } catch (e) {}
}

function updateProgress() {
  let done = 0;
  for (const f of FRAMES) {
    if (annotations[f.sample_id] && annotations[f.sample_id].annotated) done++;
  }
  document.getElementById("progressText").textContent = `${done} / ${FRAMES.length} annotated`;
  document.getElementById("progressFill").style.width = `${(100 * done / FRAMES.length).toFixed(1)}%`;
}

function renderSidebar() {
  frameListEl.innerHTML = "";
  FRAMES.forEach((f, idx) => {
    const rec = annotations[f.sample_id];
    const div = document.createElement("div");
    div.className = "frame-item" + (idx === currentIdx ? " active" : "");
    let badgeClass = "todo";
    let badgeLabel = "TODO";
    if (rec && rec.annotated) {
      if (rec.polygons.length > 0) {
        badgeClass = "done";
        badgeLabel = `${rec.polygons.length} poly`;
      } else {
        badgeClass = "empty";
        badgeLabel = "NO FLOOR";
      }
    }
    div.innerHTML = `<span><strong>${idx + 1}.</strong> ${f.cohort_id} &middot; ${f.bag_name}</span><span class="badge ${badgeClass}">${badgeLabel}</span>`;
    div.onclick = () => selectFrame(idx);
    frameListEl.appendChild(div);
  });
  updateProgress();
}

function fitToViewport() {
  const f = FRAMES[currentIdx];
  const rect = wrapEl.getBoundingClientRect();
  const s = Math.min((rect.width - 24) / f.orig_width, (rect.height - 24) / f.orig_height);
  scale = Math.max(0.25, Math.min(4.0, s));
  panX = Math.max(0, (rect.width - f.orig_width * scale) / 2);
  panY = Math.max(0, (rect.height - f.orig_height * scale) / 2);
  applyTransform();
}

function applyTransform() {
  stageEl.style.transform = `translate(${panX}px, ${panY}px) scale(${scale})`;
  document.getElementById("lblZoom").textContent = `${Math.round(scale * 100)}%`;
}

function selectFrame(idx) {
  if (activePoly.length >= 3) {
    if (!confirm("You have an unclosed polygon with >=3 points. Discard it and switch frame?")) return;
  }
  activePoly = [];
  currentIdx = (idx + FRAMES.length) % FRAMES.length;
  const f = FRAMES[currentIdx];
  imgEl.src = f.file;
  canvasEl.width = f.orig_width;
  canvasEl.height = f.orig_height;
  stageEl.style.width = `${f.orig_width}px`;
  stageEl.style.height = `${f.orig_height}px`;
  document.getElementById("lblSample").textContent = f.sample_id;
  document.getElementById("lblCohort").textContent = f.cohort_id;
  document.getElementById("lblSize").textContent = `${f.orig_width}x${f.orig_height}`;
  imgEl.onload = () => { fitToViewport(); draw(); };
  fitToViewport();
  renderSidebar();
  draw();
}

function draw() {
  const f = FRAMES[currentIdx];
  const rec = annotations[f.sample_id];
  ctx.clearRect(0, 0, canvasEl.width, canvasEl.height);

  if (showY120) {
    const yLine = f.y120_orig;
    ctx.save();
    ctx.strokeStyle = "rgba(250, 204, 21, 0.85)";
    ctx.lineWidth = Math.max(1.5, 2.0 / scale);
    ctx.setLineDash([8, 6]);
    ctx.beginPath();
    ctx.moveTo(0, yLine);
    ctx.lineTo(canvasEl.width, yLine);
    ctx.stroke();
    ctx.fillStyle = "rgba(250, 204, 21, 0.95)";
    ctx.font = `${Math.max(12, Math.round(13 / scale))}px sans-serif`;
    ctx.fillText(`scan-band top (y=120 @ 320x256 -> y=${yLine.toFixed(1)})`, 8, yLine - 6);
    ctx.restore();
  }

  for (const poly of rec.polygons) {
    if (poly.length < 3) continue;
    ctx.save();
    ctx.fillStyle = "rgba(34, 197, 94, 0.30)";
    ctx.strokeStyle = "#4ade80";
    ctx.lineWidth = Math.max(1.5, 2.2 / scale);
    ctx.beginPath();
    ctx.moveTo(poly[0][0], poly[0][1]);
    for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i][0], poly[i][1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#bbf7d0";
    for (const [vx, vy] of poly) {
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(2.5, 3.5 / scale), 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  if (activePoly.length > 0) {
    ctx.save();
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = Math.max(1.5, 2.2 / scale);
    ctx.beginPath();
    ctx.moveTo(activePoly[0][0], activePoly[0][1]);
    for (let i = 1; i < activePoly.length; i++) ctx.lineTo(activePoly[i][0], activePoly[i][1]);
    ctx.stroke();
    for (let i = 0; i < activePoly.length; i++) {
      ctx.fillStyle = i === 0 ? "#facc15" : "#38bdf8";
      ctx.beginPath();
      ctx.arc(activePoly[i][0], activePoly[i][1], Math.max(3, 4.5 / scale), 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  document.getElementById("lblPolys").textContent = String(rec.polygons.length);
  document.getElementById("lblActive").textContent = String(activePoly.length);
}

function getCanvasCoords(ev) {
  const rect = canvasEl.getBoundingClientRect();
  const x = Math.max(0, Math.min(canvasEl.width - 1, (ev.clientX - rect.left) / scale));
  const y = Math.max(0, Math.min(canvasEl.height - 1, (ev.clientY - rect.top) / scale));
  return [Math.round(x * 10) / 10, Math.round(y * 10) / 10];
}

function closeActivePolygon() {
  if (activePoly.length < 3) return;
  const f = FRAMES[currentIdx];
  annotations[f.sample_id].polygons.push(activePoly.slice());
  annotations[f.sample_id].annotated = true;
  activePoly = [];
  saveStorage();
  renderSidebar();
  draw();
}

canvasEl.addEventListener("mousedown", (ev) => {
  if (ev.button === 1 || (ev.button === 0 && ev.shiftKey)) {
    isPanning = true;
    panStartX = ev.clientX - panX;
    panStartY = ev.clientY - panY;
    ev.preventDefault();
    return;
  }
  if (ev.button === 0) {
    const pt = getCanvasCoords(ev);
    activePoly.push(pt);
    draw();
  }
});

window.addEventListener("mousemove", (ev) => {
  if (!isPanning) return;
  panX = ev.clientX - panStartX;
  panY = ev.clientY - panStartY;
  applyTransform();
});

window.addEventListener("mouseup", () => { isPanning = false; });

canvasEl.addEventListener("dblclick", (ev) => {
  ev.preventDefault();
  if (activePoly.length >= 4) {
    // dblclick fires after 2 mousedowns; remove duplicate last vertex if very close
    const a = activePoly[activePoly.length - 1];
    const b = activePoly[activePoly.length - 2];
    if (Math.hypot(a[0] - b[0], a[1] - b[1]) < 4) activePoly.pop();
  }
  closeActivePolygon();
});

canvasEl.addEventListener("contextmenu", (ev) => {
  ev.preventDefault();
  if (activePoly.length > 0) {
    activePoly.pop();
    draw();
  }
});

document.getElementById("prevBtn").onclick = () => selectFrame(currentIdx - 1);
document.getElementById("nextBtn").onclick = () => selectFrame(currentIdx + 1);
document.getElementById("closePolyBtn").onclick = closeActivePolygon;
document.getElementById("undoPtBtn").onclick = () => {
  if (activePoly.length > 0) { activePoly.pop(); draw(); }
};
document.getElementById("delPolyBtn").onclick = () => {
  const f = FRAMES[currentIdx];
  const rec = annotations[f.sample_id];
  if (rec.polygons.length > 0) {
    rec.polygons.pop();
    rec.annotated = rec.polygons.length > 0;
    saveStorage();
    renderSidebar();
    draw();
  }
};
document.getElementById("markEmptyBtn").onclick = () => {
  const f = FRAMES[currentIdx];
  activePoly = [];
  annotations[f.sample_id].polygons = [];
  annotations[f.sample_id].annotated = true;
  saveStorage();
  renderSidebar();
  draw();
};
document.getElementById("toggleY120Btn").onclick = (ev) => {
  showY120 = !showY120;
  ev.target.textContent = `y=120 Line: ${showY120 ? "ON" : "OFF"}`;
  draw();
};
document.getElementById("zoomInBtn").onclick = () => { scale = Math.min(5.0, scale * 1.25); applyTransform(); draw(); };
document.getElementById("zoomOutBtn").onclick = () => { scale = Math.max(0.25, scale / 1.25); applyTransform(); draw(); };
document.getElementById("zoomResetBtn").onclick = () => { fitToViewport(); draw(); };

document.getElementById("exportBtn").onclick = () => {
  const payload = {
    schema: "vlidar_floor_gt_v1",
    target_grid: [320, 256],
    scan_band_y_min_320x256: 120,
    exported_at_iso: new Date().toISOString(),
    frames: FRAMES.map((f) => annotations[f.sample_id])
  };
  const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = "floor_gt_annotations.json";
  a.click();
};

document.getElementById("importInput").addEventListener("change", (ev) => {
  const file = ev.target.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const data = JSON.parse(reader.result);
      const list = Array.isArray(data) ? data : (data.frames || []);
      let imported = 0;
      for (const item of list) {
        if (item.sample_id && annotations[item.sample_id]) {
          // Merge cleanly: only overwrite if incoming is annotated
          if (item.annotated || (item.polygons && item.polygons.length > 0)) {
            annotations[item.sample_id].polygons = item.polygons || [];
            annotations[item.sample_id].annotated = Boolean(item.annotated || item.polygons.length > 0);
            imported++;
          }
        }
      }
      saveStorage();
      renderSidebar();
      draw();
      alert(`Imported ${imported} annotated frames.`);
    } catch (err) {
      alert("Invalid JSON file: " + err.message);
    }
  };
  reader.readAsText(file);
});

window.addEventListener("keydown", (ev) => {
  if (ev.key === "Enter") { ev.preventDefault(); closeActivePolygon(); }
  else if (ev.key === "z" || ev.key === "Z") { if (activePoly.length > 0) { activePoly.pop(); draw(); } }
  else if (ev.key === "a" || ev.key === "A" || ev.key === "ArrowLeft") { selectFrame(currentIdx - 1); }
  else if (ev.key === "d" || ev.key === "D" || ev.key === "ArrowRight") { selectFrame(currentIdx + 1); }
  else if (ev.key === "r" || ev.key === "R") { fitToViewport(); draw(); }
});

loadStorage();
selectFrame(0);
</script>
</body>
</html>
"""


def main():
    LABEL_DIR.mkdir(parents=True, exist_ok=True)
    IMAGES_DIR.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    manifest_rows = []
    sample_num = 0

    for cohort_id, bag_specs in COHORT_ALLOCATION:
        for bag_name, k_frames in bag_specs:
            bag_dir = BAGS_DIR / bag_name
            if not bag_dir.exists():
                raise FileNotFoundError(f"Missing bag directory: {bag_dir}")
            info = bag_metadata(bag_dir)
            n_total = next(t["message_count"] for t in info["topics_with_message_count"]
                           if t["topic_metadata"]["name"] == "/camera/image_raw")
            if n_total < k_frames:
                raise RuntimeError(f"{bag_name}: only {n_total} frames, expected >= {k_frames}")
            indices = {int((i + 0.5) * n_total / k_frames) for i in range(k_frames)}
            for idx, (ts_ns, _, payload) in enumerate(bag_messages(bag_dir, info, ("/camera/image_raw",))):
                if idx not in indices:
                    continue
                sample_num += 1
                img_msg = deserialize_message(payload, Image)
                bgr = bridge.imgmsg_to_cv2(img_msg, "bgr8")
                h, w = bgr.shape[:2]
                sample_id = f"{sample_num:02d}_{cohort_id}_{bag_name}_f{idx:04d}"
                rel_file = f"images/{sample_id}.png"
                cv2.imwrite(str(LABEL_DIR / rel_file), bgr)
                manifest_rows.append({
                    "sample_num": sample_num,
                    "sample_id": sample_id,
                    "cohort_id": cohort_id,
                    "bag_name": bag_name,
                    "bag_total_frames": n_total,
                    "frame_index": idx,
                    "timestamp_ns": ts_ns,
                    "orig_width": w,
                    "orig_height": h,
                    "y120_orig": round(120.0 * h / 256.0, 2),
                    "file": rel_file,
                })

    with MANIFEST_CSV.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(manifest_rows[0].keys()), lineterminator="\n")
        writer.writeheader()
        writer.writerows(manifest_rows)

    html = HTML_TEMPLATE.replace("__FRAMES_JSON__", json.dumps(manifest_rows, ensure_ascii=False, indent=2))
    TOOL_HTML.write_text(html, encoding="utf-8")

    SERVE_SH.write_text(
        "#!/usr/bin/env bash\n"
        "cd \"$(dirname \"$0\")\"\n"
        "echo 'Open http://127.0.0.1:8765/label_tool.html in your browser (Ctrl+C to stop)'\n"
        "python3 -m http.server 8765 --bind 127.0.0.1\n",
        encoding="utf-8",
    )
    SERVE_SH.chmod(0o755)
    print(f"Extracted {len(manifest_rows)} frames to {IMAGES_DIR}")
    print(f"Manifest: {MANIFEST_CSV}")
    print(f"Label tool: {TOOL_HTML}")


if __name__ == "__main__":
    main()
