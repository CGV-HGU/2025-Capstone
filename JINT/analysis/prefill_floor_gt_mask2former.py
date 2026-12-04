#!/usr/bin/env python3
"""Generate independent ADE20K Mask2Former draft polygons (UNVERIFIED) and build the drag-editable label_tool.html."""

import csv
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
import torch
from transformers import AutoImageProcessor, Mask2FormerForUniversalSegmentation

JINT = Path(__file__).resolve().parents[1]
LABEL_DIR = JINT / "analysis/floor_gt_labeling"
MANIFEST_CSV = LABEL_DIR / "frames_manifest.csv"
PREFILL_JSON = LABEL_DIR / "prefill_draft.json"
TOOL_HTML = LABEL_DIR / "label_tool.html"

MODEL_ID = "facebook/mask2former-swin-base-IN21k-ade-semantic"
FLOOR_CLASS_ID = 3  # ADE20K class 3 = 'floor'
MIN_CONTOUR_AREA_PX = 250.0
POLY_EPSILON_PX = 2.5

EDITABLE_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>V-LiDAR Floor GT Inspector &amp; Editor (36 Frames)</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --border: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --draft: #eab308;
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
    width: 320px;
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
  .badge.done { background: rgba(34, 197, 94, 0.22); color: #86efac; }
  .badge.draft { background: rgba(234, 179, 8, 0.22); color: #fde047; }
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
  button.mode-active { background: #7c3aed; border-color: #a78bfa; }
  .spacer { flex: 1; }
  .status-strip {
    padding: 6px 12px;
    background: #0b1120;
    border-bottom: 1px solid var(--border);
    font-size: 12px;
    color: var(--muted);
    display: flex;
    gap: 14px;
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
    <h1>Floor GT Inspector &amp; Editor</h1>
    <p id="progressText">0 / 36 human-verified</p>
    <div class="progress-bar"><div class="progress-fill" id="progressFill"></div></div>
  </div>
  <div class="frame-list" id="frameList"></div>
</aside>

<main>
  <div class="toolbar">
    <button id="prevBtn">&larr; Prev (A)</button>
    <button id="nextBtn">Next (D) &rarr;</button>
    <button id="modeEditBtn" class="mode-active">Edit/Drag (E)</button>
    <button id="modeDrawBtn">Draw New Poly (N)</button>
    <button id="closePolyBtn" class="primary">Close New Poly (Enter)</button>
    <button id="undoPtBtn">Undo Pt (Z)</button>
    <button id="delPolyBtn" class="danger">Delete Poly</button>
    <button id="resetDraftBtn">Reset AI Draft</button>
    <button id="markEmptyBtn" class="warn">No-Floor</button>
    <button id="confirmBtn" class="ok">Confirm &amp; Next (Space)</button>
    <button id="toggleY120Btn">y=120: ON</button>
    <button id="zoomInBtn">+</button>
    <button id="zoomOutBtn">-</button>
    <button id="zoomResetBtn">Fit (R)</button>
    <div class="spacer"></div>
    <label class="btn">Import JSON<input type="file" id="importInput" accept=".json" hidden /></label>
    <button id="exportBtn" class="ok">Export JSON</button>
  </div>
  <div class="status-strip">
    <span>Sample: <strong id="lblSample">-</strong></span>
    <span>Cohort: <strong id="lblCohort">-</strong></span>
    <span>Status: <strong id="lblStatus">DRAFT</strong></span>
    <span>Polys: <strong id="lblPolys">0</strong></span>
    <span>Zoom: <strong id="lblZoom">100%</strong></span>
  </div>
  <div class="canvas-wrap" id="canvasWrap">
    <div class="stage" id="stage">
      <img id="frameImg" alt="Frame" />
      <canvas id="overlay"></canvas>
    </div>
  </div>
  <div class="help-footer">
    <strong>Human-in-the-Loop Guide:</strong> Yellow outlines are unverified AI drafts (<code>Mask2Former-ADE20K</code>); green outlines are human-verified.
    In <strong>Edit/Drag (E)</strong>: drag any vertex to move it, click an edge to add a vertex, right-click a vertex to delete it.
    Press <strong>Space</strong> to mark verified &amp; jump to next frame. Switch to <strong>Draw New Poly (N)</strong> + <strong>Enter</strong> to add missing floor regions.
    Zoom with mouse wheel or +/-; Shift+Drag pans. Auto-saved to browser <code>localStorage</code>.
  </div>
</main>

<script>
const FRAMES = __FRAMES_JSON__;
const PREFILL = __PREFILL_JSON__;
const STORAGE_KEY = "vlidar_hitl_floor_gt_v2:" + FRAMES.map(f => f.sample_id).join("|");

let annotations = {};
let currentIdx = 0;
let mode = "edit"; // "edit" or "draw"
let activePoly = [];
let selectedPolyIdx = 0;
let dragging = null; // { polyIdx, ptIdx }
let hoverVertex = null; // { polyIdx, ptIdx }
let hoverEdge = null; // { polyIdx, insertIdx, pt }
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

function clonePolys(polys) {
  return (polys || []).map(p => p.map(([x, y]) => [x, y]));
}

function loadStorage() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (raw) annotations = JSON.parse(raw) || {};
  } catch (e) { annotations = {}; }

  for (const f of FRAMES) {
    const draft = PREFILL[f.sample_id] || { polygons: [], hole_flags: [] };
    const draftPolys = clonePolys(draft.polygons || []);
    const draftHoles = (draft.hole_flags || []).slice();
    if (!annotations[f.sample_id]) {
      annotations[f.sample_id] = {
        sample_id: f.sample_id,
        cohort_id: f.cohort_id,
        bag_name: f.bag_name,
        frame_index: f.frame_index,
        file: f.file,
        orig_width: f.orig_width,
        orig_height: f.orig_height,
        polygons: draftPolys,
        hole_flags: draftHoles,
        annotated: false,
        edited_by_human: false,
        prefill_source: "facebook/mask2former-swin-base-IN21k-ade-semantic"
      };
    }
  }
}

function saveStorage() {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(annotations));
  } catch (e) {}
}

function setMode(newMode) {
  mode = newMode;
  document.getElementById("modeEditBtn").classList.toggle("mode-active", mode === "edit");
  document.getElementById("modeDrawBtn").classList.toggle("mode-active", mode === "draw");
  canvasEl.style.cursor = mode === "draw" ? "crosshair" : "default";
}

function updateProgress() {
  let done = 0;
  for (const f of FRAMES) {
    if (annotations[f.sample_id] && annotations[f.sample_id].annotated) done++;
  }
  document.getElementById("progressText").textContent = `${done} / ${FRAMES.length} human-verified`;
  document.getElementById("progressFill").style.width = `${(100 * done / FRAMES.length).toFixed(1)}%`;
}

function renderSidebar() {
  frameListEl.innerHTML = "";
  FRAMES.forEach((f, idx) => {
    const rec = annotations[f.sample_id];
    const div = document.createElement("div");
    div.className = "frame-item" + (idx === currentIdx ? " active" : "");
    let badgeClass = "todo";
    let badgeLabel = "EMPTY";
    if (rec.annotated) {
      if (rec.polygons.length > 0) {
        badgeClass = "done";
        badgeLabel = `OK (${rec.polygons.length})`;
      } else {
        badgeClass = "empty";
        badgeLabel = "NO FLOOR";
      }
    } else if (rec.polygons.length > 0) {
      badgeClass = "draft";
      badgeLabel = `DRAFT (${rec.polygons.length})`;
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
  activePoly = [];
  dragging = null;
  hoverVertex = null;
  hoverEdge = null;
  currentIdx = (idx + FRAMES.length) % FRAMES.length;
  const f = FRAMES[currentIdx];
  const rec = annotations[f.sample_id];
  selectedPolyIdx = Math.max(0, rec.polygons.length - 1);
  setMode(rec.polygons.length > 0 ? "edit" : "draw");

  imgEl.src = f.file;
  canvasEl.width = f.orig_width;
  canvasEl.height = f.orig_height;
  stageEl.style.width = `${f.orig_width}px`;
  stageEl.style.height = `${f.orig_height}px`;
  document.getElementById("lblSample").textContent = f.sample_id;
  document.getElementById("lblCohort").textContent = f.cohort_id;
  imgEl.onload = () => { fitToViewport(); draw(); };
  fitToViewport();
  renderSidebar();
  draw();
}

function getCanvasCoords(ev) {
  const rect = canvasEl.getBoundingClientRect();
  const x = Math.max(0, Math.min(canvasEl.width - 1, (ev.clientX - rect.left) / scale));
  const y = Math.max(0, Math.min(canvasEl.height - 1, (ev.clientY - rect.top) / scale));
  return [Math.round(x * 10) / 10, Math.round(y * 10) / 10];
}

function findHitVertex(pt, tolScreenPx = 10) {
  const tol = tolScreenPx / scale;
  const rec = annotations[FRAMES[currentIdx].sample_id];
  let best = null;
  let bestD = tol;
  rec.polygons.forEach((poly, pIdx) => {
    poly.forEach(([vx, vy], vIdx) => {
      const d = Math.hypot(pt[0] - vx, pt[1] - vy);
      if (d <= bestD) { bestD = d; best = { polyIdx: pIdx, ptIdx: vIdx }; }
    });
  });
  return best;
}

function distPointToSeg(p, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1];
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return { dist: Math.hypot(p[0] - a[0], p[1] - a[1]), proj: a };
  let t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2;
  t = Math.max(0, Math.min(1, t));
  const px = a[0] + t * dx, py = a[1] + t * dy;
  return { dist: Math.hypot(p[0] - px, p[1] - py), proj: [Math.round(px * 10) / 10, Math.round(py * 10) / 10] };
}

function findHitEdge(pt, tolScreenPx = 8) {
  const tol = tolScreenPx / scale;
  const rec = annotations[FRAMES[currentIdx].sample_id];
  let best = null;
  let bestD = tol;
  rec.polygons.forEach((poly, pIdx) => {
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i];
      const b = poly[(i + 1) % poly.length];
      const res = distPointToSeg(pt, a, b);
      if (res.dist <= bestD) {
        bestD = res.dist;
        best = { polyIdx: pIdx, insertIdx: i + 1, pt: res.proj };
      }
    }
  });
  return best;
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

  const verified = rec.annotated;
  rec.polygons.forEach((poly, pIdx) => {
    if (poly.length < 3) return;
    const isHole = Boolean(rec.hole_flags && rec.hole_flags[pIdx]);
    const fillCol = isHole ? "rgba(239, 68, 68, 0.28)" : (verified ? "rgba(34, 197, 94, 0.28)" : "rgba(234, 179, 8, 0.24)");
    const strokeCol = isHole ? "#f87171" : (verified ? "#4ade80" : "#facc15");
    const ptCol = isHole ? "#fecaca" : (verified ? "#bbf7d0" : "#fef08a");
    ctx.save();
    ctx.fillStyle = fillCol;
    ctx.strokeStyle = (mode === "edit" && pIdx === selectedPolyIdx) ? "#38bdf8" : strokeCol;
    if (isHole) ctx.setLineDash([5, 4]);
    ctx.lineWidth = Math.max(1.5, 2.2 / scale);
    ctx.beginPath();
    ctx.moveTo(poly[0][0], poly[0][1]);
    for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i][0], poly[i][1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    poly.forEach(([vx, vy], vIdx) => {
      const isHovered = hoverVertex && hoverVertex.polyIdx === pIdx && hoverVertex.ptIdx === vIdx;
      ctx.fillStyle = isHovered ? "#ef4444" : ptCol;
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(2.8, (isHovered ? 6 : 3.8) / scale), 0, Math.PI * 2);
      ctx.fill();
    });
    ctx.restore();
  });

  if (mode === "edit" && !hoverVertex && hoverEdge) {
    ctx.save();
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.arc(hoverEdge.pt[0], hoverEdge.pt[1], Math.max(3, 4.5 / scale), 0, Math.PI * 2);
    ctx.fill();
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
  document.getElementById("lblStatus").textContent = rec.annotated ? "VERIFIED (Human)" : (rec.polygons.length > 0 ? "DRAFT (AI Prefill - Verify)" : "EMPTY");
}

function closeActivePolygon() {
  if (activePoly.length < 3) return;
  const rec = annotations[FRAMES[currentIdx].sample_id];
  rec.polygons.push(activePoly.slice());
  if (!rec.hole_flags) rec.hole_flags = [];
  while (rec.hole_flags.length < rec.polygons.length - 1) rec.hole_flags.push(false);
  rec.hole_flags.push(false);
  selectedPolyIdx = rec.polygons.length - 1;
  rec.annotated = true;
  rec.edited_by_human = true;
  activePoly = [];
  setMode("edit");
  saveStorage();
  renderSidebar();
  draw();
}

function confirmCurrentAndNext() {
  const rec = annotations[FRAMES[currentIdx].sample_id];
  if (activePoly.length >= 3) closeActivePolygon();
  rec.annotated = true;
  saveStorage();
  renderSidebar();
  // Jump to next unverified frame if available, else next index
  let nextIdx = (currentIdx + 1) % FRAMES.length;
  for (let off = 1; off <= FRAMES.length; off++) {
    const cand = (currentIdx + off) % FRAMES.length;
    if (!annotations[FRAMES[cand].sample_id].annotated) {
      nextIdx = cand;
      break;
    }
  }
  selectFrame(nextIdx);
}

canvasEl.addEventListener("mousedown", (ev) => {
  if (ev.button === 1 || (ev.button === 0 && ev.shiftKey)) {
    isPanning = true;
    panStartX = ev.clientX - panX;
    panStartY = ev.clientY - panY;
    ev.preventDefault();
    return;
  }
  const pt = getCanvasCoords(ev);
  const rec = annotations[FRAMES[currentIdx].sample_id];

  if (mode === "edit" && ev.button === 0) {
    const hv = findHitVertex(pt);
    if (hv) {
      dragging = hv;
      selectedPolyIdx = hv.polyIdx;
      rec.edited_by_human = true;
      draw();
      return;
    }
    const he = findHitEdge(pt);
    if (he) {
      rec.polygons[he.polyIdx].splice(he.insertIdx, 0, he.pt);
      selectedPolyIdx = he.polyIdx;
      dragging = { polyIdx: he.polyIdx, ptIdx: he.insertIdx };
      rec.edited_by_human = true;
      saveStorage();
      draw();
      return;
    }
  } else if (mode === "draw" && ev.button === 0) {
    activePoly.push(pt);
    draw();
  }
});

canvasEl.addEventListener("mousemove", (ev) => {
  if (isPanning) {
    panX = ev.clientX - panStartX;
    panY = ev.clientY - panStartY;
    applyTransform();
    return;
  }
  const pt = getCanvasCoords(ev);
  const rec = annotations[FRAMES[currentIdx].sample_id];
  if (dragging) {
    rec.polygons[dragging.polyIdx][dragging.ptIdx] = pt;
    rec.edited_by_human = true;
    draw();
    return;
  }
  if (mode === "edit") {
    hoverVertex = findHitVertex(pt);
    hoverEdge = hoverVertex ? null : findHitEdge(pt);
    canvasEl.style.cursor = hoverVertex ? "grab" : (hoverEdge ? "copy" : "default");
    draw();
  }
});

window.addEventListener("mouseup", () => {
  isPanning = false;
  if (dragging) {
    dragging = null;
    saveStorage();
  }
});

canvasEl.addEventListener("dblclick", (ev) => {
  if (mode === "draw") {
    ev.preventDefault();
    if (activePoly.length >= 4) {
      const a = activePoly[activePoly.length - 1], b = activePoly[activePoly.length - 2];
      if (Math.hypot(a[0] - b[0], a[1] - b[1]) < 4) activePoly.pop();
    }
    closeActivePolygon();
  }
});

canvasEl.addEventListener("contextmenu", (ev) => {
  ev.preventDefault();
  if (mode === "draw" && activePoly.length > 0) {
    activePoly.pop();
    draw();
    return;
  }
  if (mode === "edit") {
    const pt = getCanvasCoords(ev);
    const hv = findHitVertex(pt);
    const rec = annotations[FRAMES[currentIdx].sample_id];
    if (hv) {
      const poly = rec.polygons[hv.polyIdx];
      if (poly.length > 3) {
        poly.splice(hv.ptIdx, 1);
      } else {
        rec.polygons.splice(hv.polyIdx, 1);
        if (rec.hole_flags) rec.hole_flags.splice(hv.polyIdx, 1);
        selectedPolyIdx = Math.max(0, rec.polygons.length - 1);
      }
      rec.edited_by_human = true;
      hoverVertex = null;
      saveStorage();
      renderSidebar();
      draw();
    }
  }
});

wrapEl.addEventListener("wheel", (ev) => {
  ev.preventDefault();
  const factor = ev.deltaY < 0 ? 1.15 : 1 / 1.15;
  const newScale = Math.max(0.25, Math.min(6.0, scale * factor));
  const rect = wrapEl.getBoundingClientRect();
  const mx = ev.clientX - rect.left;
  const my = ev.clientY - rect.top;
  panX = mx - (mx - panX) * (newScale / scale);
  panY = my - (my - panY) * (newScale / scale);
  scale = newScale;
  applyTransform();
  draw();
}, { passive: false });

document.getElementById("prevBtn").onclick = () => selectFrame(currentIdx - 1);
document.getElementById("nextBtn").onclick = () => selectFrame(currentIdx + 1);
document.getElementById("modeEditBtn").onclick = () => { setMode("edit"); draw(); };
document.getElementById("modeDrawBtn").onclick = () => { setMode("draw"); draw(); };
document.getElementById("closePolyBtn").onclick = closeActivePolygon;
document.getElementById("undoPtBtn").onclick = () => { if (activePoly.length > 0) { activePoly.pop(); draw(); } };
document.getElementById("delPolyBtn").onclick = () => {
  const rec = annotations[FRAMES[currentIdx].sample_id];
  if (rec.polygons.length > 0) {
    const idx = Math.min(selectedPolyIdx, rec.polygons.length - 1);
    rec.polygons.splice(idx, 1);
    if (rec.hole_flags) rec.hole_flags.splice(idx, 1);
    selectedPolyIdx = Math.max(0, rec.polygons.length - 1);
    rec.edited_by_human = true;
    saveStorage();
    renderSidebar();
    draw();
  }
};
document.getElementById("resetDraftBtn").onclick = () => {
  const f = FRAMES[currentIdx];
  const rec = annotations[f.sample_id];
  const draft = PREFILL[f.sample_id] || { polygons: [], hole_flags: [] };
  rec.polygons = clonePolys(draft.polygons || []);
  rec.hole_flags = (draft.hole_flags || []).slice();
  rec.annotated = false;
  rec.edited_by_human = false;
  selectedPolyIdx = Math.max(0, rec.polygons.length - 1);
  setMode(rec.polygons.length > 0 ? "edit" : "draw");
  saveStorage();
  renderSidebar();
  draw();
};
document.getElementById("markEmptyBtn").onclick = () => {
  const rec = annotations[FRAMES[currentIdx].sample_id];
  activePoly = [];
  rec.polygons = [];
  rec.hole_flags = [];
  rec.annotated = true;
  rec.edited_by_human = true;
  saveStorage();
  renderSidebar();
  draw();
};
document.getElementById("confirmBtn").onclick = confirmCurrentAndNext;
document.getElementById("toggleY120Btn").onclick = (ev) => {
  showY120 = !showY120;
  ev.target.textContent = `y=120: ${showY120 ? "ON" : "OFF"}`;
  draw();
};
document.getElementById("zoomInBtn").onclick = () => { scale = Math.min(6.0, scale * 1.25); applyTransform(); draw(); };
document.getElementById("zoomOutBtn").onclick = () => { scale = Math.max(0.25, scale / 1.25); applyTransform(); draw(); };
document.getElementById("zoomResetBtn").onclick = () => { fitToViewport(); draw(); };

document.getElementById("exportBtn").onclick = () => {
  const payload = {
    schema: "vlidar_floor_gt_v2_hitl",
    target_grid: [320, 256],
    scan_band_y_min_320x256: 120,
    prefill_model: "facebook/mask2former-swin-base-IN21k-ade-semantic",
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
          if (item.annotated) {
            annotations[item.sample_id].polygons = clonePolys(item.polygons || []);
            annotations[item.sample_id].hole_flags = (item.hole_flags || []).slice();
            annotations[item.sample_id].annotated = true;
            annotations[item.sample_id].edited_by_human = Boolean(item.edited_by_human);
            imported++;
          }
        }
      }
      saveStorage();
      selectFrame(currentIdx);
      alert(`Imported ${imported} human-verified frames.`);
    } catch (err) {
      alert("Invalid JSON: " + err.message);
    }
  };
  reader.readAsText(file);
});

window.addEventListener("keydown", (ev) => {
  if (ev.key === " ") { ev.preventDefault(); confirmCurrentAndNext(); }
  else if (ev.key === "Enter") { ev.preventDefault(); closeActivePolygon(); }
  else if (ev.key === "e" || ev.key === "E") { setMode("edit"); draw(); }
  else if (ev.key === "n" || ev.key === "N") { setMode("draw"); draw(); }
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


def mask_to_polygons(mask_bin: np.ndarray) -> tuple[list[list[list[float]]], list[bool]]:
    """Convert binary HxW mask to simplified polygons and hole flags via RETR_CCOMP."""
    contours, hierarchy = cv2.findContours(
        mask_bin.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
    )
    polys: list[list[list[float]]] = []
    hole_flags: list[bool] = []
    if hierarchy is None:
        return polys, hole_flags
    hier = hierarchy[0]
    for i, cnt in enumerate(contours):
        is_hole = int(hier[i][3]) >= 0
        min_area = 120.0 if is_hole else MIN_CONTOUR_AREA_PX
        if cv2.contourArea(cnt) < min_area:
            continue
        approx = cv2.approxPolyDP(cnt, POLY_EPSILON_PX, True)
        if len(approx) < 3:
            continue
        pts = [[float(p[0][0]), float(p[0][1])] for p in approx]
        polys.append(pts)
        hole_flags.append(is_hole)
    return polys, hole_flags


def main() -> None:
    with MANIFEST_CSV.open("r", encoding="utf-8", newline="") as f:
        manifest_rows = list(csv.DictReader(f))
    for r in manifest_rows:
        r["sample_num"] = int(r["sample_num"])
        r["bag_total_frames"] = int(r["bag_total_frames"])
        r["frame_index"] = int(r["frame_index"])
        r["timestamp_ns"] = int(r["timestamp_ns"])
        r["orig_width"] = int(r["orig_width"])
        r["orig_height"] = int(r["orig_height"])
        r["y120_orig"] = float(r["y120_orig"])

    proc = AutoImageProcessor.from_pretrained(MODEL_ID, local_files_only=True)
    model = Mask2FormerForUniversalSegmentation.from_pretrained(MODEL_ID, local_files_only=True).eval()

    prefill_map = {}
    summary_records = []
    for r in manifest_rows:
        img_path = LABEL_DIR / r["file"]
        pil_img = Image.open(img_path).convert("RGB")
        inputs = proc(images=pil_img, return_tensors="pt")
        with torch.no_grad():
            outputs = model(**inputs)
        sem = proc.post_process_semantic_segmentation(outputs, target_sizes=[pil_img.size[::-1]])[0].numpy()
        floor_mask = sem == FLOOR_CLASS_ID
        polys, hole_flags = mask_to_polygons(floor_mask)
        prefill_map[r["sample_id"]] = {"polygons": polys, "hole_flags": hole_flags}
        n_pts = sum(len(p) for p in polys)
        summary_records.append({
            "sample_id": r["sample_id"],
            "cohort_id": r["cohort_id"],
            "bag_name": r["bag_name"],
            "frame_index": r["frame_index"],
            "file": r["file"],
            "orig_width": r["orig_width"],
            "orig_height": r["orig_height"],
            "polygons": polys,
            "hole_flags": hole_flags,
            "annotated": False,
            "prefill_floor_pct": round(100.0 * float(floor_mask.mean()), 2),
            "n_polys": len(polys),
            "n_holes": sum(1 for h in hole_flags if h),
            "n_vertices": n_pts,
        })
        print(
            f"[{r['sample_num']:02d}/36] {r['sample_id']}: floor={100*floor_mask.mean():.1f}%, "
            f"polys={len(polys)} (holes={sum(1 for h in hole_flags if h)}), vertices={n_pts}"
        )

    PREFILL_JSON.write_text(
        json.dumps(
            {
                "schema": "vlidar_floor_gt_draft_v2",
                "prefill_model": MODEL_ID,
                "ade20k_floor_class_id": FLOOR_CLASS_ID,
                "note": "UNVERIFIED AI draft polygons; require frame-by-frame human confirmation in label_tool.html.",
                "frames": summary_records,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )

    html = EDITABLE_HTML_TEMPLATE.replace("__FRAMES_JSON__", json.dumps(manifest_rows, indent=2))
    html = html.replace("__PREFILL_JSON__", json.dumps(prefill_map))
    TOOL_HTML.write_text(html, encoding="utf-8")
    print(f"Wrote {PREFILL_JSON}")
    print(f"Updated interactive HITL tool: {TOOL_HTML}")


if __name__ == "__main__":
    main()
