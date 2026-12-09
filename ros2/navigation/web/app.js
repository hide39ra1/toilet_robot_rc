"use strict";

const $ = (id) => document.getElementById(id);
const names = {station: "ステーション", a: "地点A", b: "地点B"};
const canvas = $("map");
const ctx = canvas.getContext("2d");
const cellsCanvas = document.createElement("canvas");
const cellsContext = cellsCanvas.getContext("2d");
const paintButtons = [...document.querySelectorAll("[data-ink]")];
const destinationButtons = [...document.querySelectorAll("[data-go]")];
const colors = [[242, 246, 238], [37, 59, 53], [147, 163, 159]];
let map, grid, image, status, ink = null, placement = null, stroke = null;
let previous = null, zoom = 1, paintFrame = 0, undo = [], saved = null;
let editingRequest = false, changed = 0;

async function api(path, data) {
  const response = await fetch(path, data === undefined ? {
    headers: {"X-Navigation-Operator": "1"}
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
    await poll();
  } catch (error) {
    feedback(error.message, true);
  }
}

async function loadMap() {
  map = await api("/api/map");
  grid = Uint8Array.from(atob(map.cells), (v) => v.charCodeAt(0));
  saved = grid.slice();
  changed = 0;
  undo = [];
  canvas.width = map.width;
  canvas.height = map.height;
  cellsCanvas.width = map.width;
  cellsCanvas.height = map.height;
  image = cellsContext.createImageData(map.width, map.height);
  for (let i = 0; i < grid.length; i++) colorCell(i);
  $("map-source").textContent = map.source;
  $("dimensions").textContent = map.width + " × " + map.height + " セル · " + map.resolution + " m / セル";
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
}

function changeCell(index, value) {
  if (grid[index] !== saved[index]) changed--;
  grid[index] = value;
  if (grid[index] !== saved[index]) changed++;
  colorCell(index);
}

function refresh() {
  if (!map) return;
  const busy = !status || status.busy || editingRequest;
  const allowed = Boolean(status && (!status.live || status.ready && !status.map_pending));
  const available = (name) => {
    const p = map.goals[name];
    return p && grid[p.row * map.width + p.column] === 0;
  };
  $("save-map").disabled = busy || changed === 0;
  $("undo").disabled = busy || undo.length === 0;
  $("place").disabled = busy || changed !== 0;
  $("station").disabled = busy;
  $("initial").disabled = busy || changed !== 0 || !available("station") || status.map_pending;
  for (const button of paintButtons) {
    button.disabled = busy;
    button.setAttribute("aria-pressed", String(ink === Number(button.dataset.ink)));
  }
  for (const button of destinationButtons) {
    const name = button.dataset.go;
    button.disabled = busy || !allowed || changed !== 0 || !available(name) || (!status.live && !available("station"));
    button.setAttribute("aria-current", String(status && status.goal === name));
  }
  canvas.classList.toggle("editing", !busy && (ink !== null || placement !== null));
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
    cellsContext.putImageData(image, 0, 0);
    ctx.drawImage(cellsCanvas, 0, 0);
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

function coordinates(event) {
  const bounds = canvas.getBoundingClientRect();
  return {column: Math.floor((event.clientX - bounds.left) * map.width / bounds.width),
          row: Math.floor((event.clientY - bounds.top) * map.height / bounds.height)};
}

function paint(point) {
  const radius = (Number($("brush").value) - 1) / 2;
  for (let dy = -radius; dy <= radius; dy++) {
    for (let dx = -radius; dx <= radius; dx++) {
      const x = point.column + dx, y = point.row + dy;
      if (x < 0 || x >= map.width || y < 0 || y >= map.height || dx * dx + dy * dy > radius * radius) continue;
      const index = y * map.width + x;
      if (grid[index] === ink) continue;
      if (!stroke.has(index)) stroke.set(index, grid[index]);
      changeCell(index, ink);
    }
  }
  redraw();
}

async function locate(point) {
  if (!placement.point) {
    if (grid[point.row * map.width + point.column] !== 0) {
      feedback("通行できるセルを選んでください", true);
      return;
    }
    placement.point = point;
    $("placement").textContent = "停止したときの正面方向をクリックしてください";
    redraw();
    return;
  }
  const {column, row} = placement.point;
  if (column === point.column && row === point.row) return;
  const name = placement.name;
  const heading = Math.atan2(row - point.row, point.column - column);
  await operation(async () => {
    await api("/api/station", {name, column, row, heading, revision: map.revision});
    placement = null;
    $("placement").textContent = "";
    await loadMap();
  }, names[name] + "を登録しました");
}

canvas.addEventListener("pointerdown", (event) => {
  if (!map || status?.busy || editingRequest || event.button !== 0) return;
  const point = coordinates(event);
  if (placement) return void locate(point);
  if (ink === null) return;
  canvas.setPointerCapture(event.pointerId);
  stroke = new Map();
  previous = point;
  paint(point);
});
canvas.addEventListener("pointermove", (event) => {
  if (!stroke) return;
  const point = coordinates(event);
  const dx = point.column - previous.column, dy = point.row - previous.row;
  const steps = Math.max(Math.abs(dx), Math.abs(dy));
  for (let i = 1; i <= steps; i++) {
    paint({column: previous.column + Math.round(dx * i / steps), row: previous.row + Math.round(dy * i / steps)});
  }
  previous = point;
});
function finishStroke() {
  if (stroke?.size) undo.push(stroke);
  stroke = null;
  refresh();
}
canvas.addEventListener("pointerup", finishStroke);
canvas.addEventListener("pointercancel", finishStroke);

for (const button of paintButtons) {
  button.addEventListener("click", () => {
    const color = Number(button.dataset.ink);
    ink = ink === color ? null : color;
    placement = null;
    $("placement").textContent = "";
    refresh();
    redraw();
  });
}
$("brush").addEventListener("input", () => { $("brush-value").textContent = $("brush").value + "セル"; });
$("undo").addEventListener("click", () => {
  for (const [index, value] of undo.pop()) changeCell(index, value);
  redraw();
  refresh();
});
$("save-map").addEventListener("click", async () => {
  editingRequest = true;
  refresh();
  await operation(async () => {
    const chunks = [];
    for (let i = 0; i < grid.length; i += 8192)
      chunks.push(String.fromCharCode(...grid.subarray(i, i + 8192)));
    await api("/api/map", {revision: map.revision, cells: btoa(chunks.join(""))});
    await loadMap();
  }, "編集した地図を保存しました");
  editingRequest = false;
  refresh();
});
$("place").addEventListener("click", () => {
  ink = null;
  placement = {name: $("station").value, point: null};
  $("placement").textContent = names[placement.name] + "の位置をクリックしてください";
  refresh();
  redraw();
});
$("initial").addEventListener("click", () => operation(() => api("/api/initial", {}), "初期位置を指定しました"));
$("stop").addEventListener("click", () => operation(() => api("/api/stop", {}), "停止を要求しました"));
for (const button of destinationButtons) {
  button.addEventListener("click", () => {
    const name = button.dataset.go;
    operation(() => api("/api/go", {name}), names[name] + "を指定しました");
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

async function poll() {
  const previousStatus = status;
  status = await api("/api/status");
  $("mode").textContent = status.live ? "実機接続" : "プレビュー";
  $("status").textContent = status.state;
  $("detail").textContent = status.detail;
  refresh();
  if (JSON.stringify(previousStatus) !== JSON.stringify(status)) redraw();
}

async function startup() {
  try {
    await loadMap();
    await poll();
    const update = async () => {
      try {
        await poll();
      } catch {
        status = null;
        $("status").textContent = "接続が切れました";
        refresh();
      } finally {
        setTimeout(update, 500);
      }
    };
    setTimeout(update, 500);
  } catch (error) {
    feedback(error.message, true);
  }
}
startup();
window.addEventListener("resize", redraw);
