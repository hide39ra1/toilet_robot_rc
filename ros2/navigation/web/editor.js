"use strict";

const paintButtons = [...document.querySelectorAll("[data-ink]")];
let ink = null, stroke = null, previous = null, undo = [], saved = null;
let editingRequest = false, changed = 0;

function mapLoaded() {
  saved = grid.slice();
  undo = [];
  changed = 0;
}

async function afterAction() {}

function changeCell(index, value) {
  if (grid[index] !== saved[index]) changed--;
  grid[index] = value;
  if (grid[index] !== saved[index]) changed++;
  colorCell(index);
}

function refresh() {
  if (!map) return;
  $("save-map").disabled = editingRequest || changed === 0;
  $("undo").disabled = editingRequest || undo.length === 0;
  $("place").disabled = editingRequest || changed !== 0;
  $("station").disabled = editingRequest;
  for (const button of paintButtons) {
    button.disabled = editingRequest;
    button.setAttribute("aria-pressed", String(ink === Number(button.dataset.ink)));
  }
  canvas.classList.toggle("editing", !editingRequest && (ink !== null || placement !== null));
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
  editingRequest = true;
  refresh();
  const heading = Math.atan2(row - point.row, point.column - column);
  await operation(async () => {
    await api("/api/station", {name, column, row, heading, revision: map.revision});
    placement = null;
    $("placement").textContent = "";
    await loadMap();
  }, names[name] + "を登録しました");
  editingRequest = false;
  refresh();
}

canvas.addEventListener("pointerdown", (event) => {
  if (!map || editingRequest || event.button !== 0) return;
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

loadMap().catch((error) => feedback(error.message, true));
