"use strict";

const $ = (id) => document.getElementById(id);
const names = {station: "ステーション", a: "地点A", b: "地点B"};
const canvas = $("map");
const ctx = canvas.getContext("2d");
const cellsCanvas = document.createElement("canvas");
const cellsContext = cellsCanvas.getContext("2d");
const colors = [[242, 246, 238], [37, 59, 53], [147, 163, 159]];
let map, grid, image, status, placement = null;
let zoom = 1, paintFrame = 0, rasterDirty = false, mapOverlay = null;

async function api(path, data, signal) {
  const response = await fetch(path, data === undefined ? {
    headers: {"X-Navigation-Operator": "1"}, signal
  } : {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data)
  });
  const body = await response.json();
  if (!response.ok) throw new Error(body.error);
  return body;
}

function feedback(message, isError = false) {
  $("feedback").textContent = message;
  $("feedback").classList.toggle("error", isError);
}

async function operation(work, message) {
  try {
    await work();
    feedback(message);
    await afterAction();
  } catch (error) {
    feedback(error.message, true);
  }
}

async function loadMap() {
  map = await api("/api/map");
  grid = Uint8Array.from(atob(map.cells), (v) => v.charCodeAt(0));
  canvas.width = map.width;
  canvas.height = map.height;
  cellsCanvas.width = map.width;
  cellsCanvas.height = map.height;
  image = cellsContext.createImageData(map.width, map.height);
  for (let i = 0; i < grid.length; i++) colorCell(i);
  $("map-source").textContent = "保存済み地図 " + map.path;
  $("dimensions").textContent = map.width + " × " + map.height + " セル · " + map.resolution + " m / セル";
  mapLoaded();
  refresh();
  redraw();
}

function colorCell(index) {
  const color = colors[grid[index]];
  const offset = 4 * index;
  image.data[offset] = color[0];
  image.data[offset + 1] = color[1];
  image.data[offset + 2] = color[2];
  image.data[offset + 3] = 255;
  rasterDirty = true;
}

function drawMarker(point, label, color, centered = false) {
  const px = point.column + (centered ? 0 : 0.5);
  const py = point.row + (centered ? 0 : 0.5);
  const size = Math.max(2.1, map.width / 65);
  ctx.beginPath();
  ctx.arc(px, py, size, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = Math.max(0.42, size / 5);
  ctx.stroke();
  const angle = point.heading ?? 0;
  ctx.beginPath();
  ctx.moveTo(px, py);
  ctx.lineTo(px + Math.cos(angle) * size * 1.85, py - Math.sin(angle) * size * 1.85);
  ctx.stroke();
  if (!label) return;
  ctx.font = "600 " + Math.max(3.2, map.width / 43) + "px sans-serif";
  ctx.textBaseline = "middle";
  ctx.lineWidth = size / 2;
  ctx.strokeText(label, px + size + 0.8, py + size * 1.5);
  ctx.fillStyle = "#172e26";
  ctx.fillText(label, px + size + 0.8, py + size * 1.5);
}

function redraw() {
  if (paintFrame || !map) return;
  paintFrame = requestAnimationFrame(() => {
    paintFrame = 0;
    const desired = Math.ceil(canvas.clientWidth * window.devicePixelRatio / map.width);
    const limit = Math.floor(Math.sqrt(6_000_000 / (map.width * map.height)));
    const resolution = Math.max(1, Math.min(8, limit, desired));
    if (canvas.width !== map.width * resolution) {
      canvas.width = map.width * resolution;
      canvas.height = map.height * resolution;
    }
    ctx.setTransform(resolution, 0, 0, resolution, 0, 0);
    ctx.imageSmoothingEnabled = false;
    if (rasterDirty) {
      cellsContext.putImageData(image, 0, 0);
      rasterDirty = false;
    }
    ctx.drawImage(cellsCanvas, 0, 0);
    mapOverlay?.(ctx);
    if (status?.path?.length) {
      ctx.strokeStyle = "#c15d38";
      ctx.lineWidth = Math.max(1, map.width / 95);
      ctx.lineJoin = "round";
      ctx.beginPath();
      for (const [index, point] of status.path.entries()) {
        if (index === 0) ctx.moveTo(point.column, point.row);
        else ctx.lineTo(point.column, point.row);
      }
      ctx.stroke();
    }
    for (const [name, point] of Object.entries(map.goals))
      drawMarker(point, names[name], name === "station" ? "#175949" : "#34729b");
    if (placement?.point) drawMarker(placement.point, "", "#c15d38");
    if (status?.robot) drawMarker(status.robot, "機体", "#7951a4", true);
  });
}

for (const [id, factor] of [["zoom-in", 1.25], ["zoom-out", 0.8]]) {
  $(id).addEventListener("click", () => {
    zoom = Math.max(0.8, Math.min(4, zoom * factor));
    canvas.style.width = 100 * zoom + "%";
    $("zoom").textContent = Math.round(zoom * 100) + "%";
    redraw();
  });
}

window.addEventListener("resize", redraw);
