"use strict";

const destinationButtons = [...document.querySelectorAll("[data-go]")];
const lidarCanvas = $("lidar");
const lidarContext = lidarCanvas.getContext("2d");
const lidarColors = ["#0075c2", "#79488c"];
let scan = null;

function mapLoaded() {}

mapOverlay = (context) => {
  if (!scan?.pose) return;
  const {column, row, heading} = scan.pose;
  const cos = Math.cos(heading) / map.resolution;
  const sin = Math.sin(heading) / map.resolution;
  const size = Math.max(1, 1.8 * map.width / (canvas.clientWidth || map.width));
  for (const [forward, left, excluded] of scan.points) {
    const x = column + forward * cos - left * sin;
    const y = row - forward * sin - left * cos;
    context.fillStyle = lidarColors[Number(excluded)];
    context.fillRect(x - size / 2, y - size / 2, size, size);
  }
};

function drawLidar() {
  const context = lidarContext;
  const center = lidarCanvas.width / 2;
  const scale = (center - 17) / 4;
  context.clearRect(0, 0, lidarCanvas.width, lidarCanvas.height);
  context.strokeStyle = "#dbe3db";
  context.fillStyle = "#526960";
  context.font = "12px sans-serif";
  context.textAlign = "center";
  context.fillText("前", center, 13);
  context.textAlign = "left";
  for (let metres = 1; metres <= 4; metres++) {
    context.beginPath();
    context.arc(center, center, metres * scale, 0, 2 * Math.PI);
    context.stroke();
    context.fillText(metres + " m", center + metres * scale / Math.SQRT2 + 3, center + metres * scale / Math.SQRT2);
  }
  for (const [forward, left, excluded] of scan?.points ?? []) {
    if (forward ** 2 + left ** 2 > 16) continue;
    context.fillStyle = lidarColors[Number(excluded)];
    context.fillRect(center - left * scale - 1, center - forward * scale - 1, 2, 2);
  }
  context.fillStyle = "#185947";
  context.beginPath();
  context.moveTo(center, center - 7);
  context.lineTo(center + 5, center + 5);
  context.lineTo(center - 5, center + 5);
  context.closePath();
  context.fill();
}

async function pollScan() {
  let message;
  try {
    const response = await fetch("/api/scan", {signal: AbortSignal.timeout(900)});
    if (!response.ok) throw new Error();
    scan = await response.json();
    if (scan.state === "waiting") message = "測距データを待っています";
    else if (scan.state === "mounting") message = "LiDARの取付座標を待っています";
    else if (!scan.points.length) message = "有効な測距点がありません";
    else message = scan.pose ? "受信中 · 地図に重ねて表示" : "受信中 · 機体基準で表示";
  } catch {
    scan = null;
    message = "LiDAR表示の通信が切れました";
  }
  const detail = $("lidar-status");
  if (detail.textContent !== message) detail.textContent = message;
  drawLidar();
  redraw();
  setTimeout(pollScan, 200);
}

async function afterAction() {
  await poll();
}

function refresh() {
  if (!map) return;
  const busy = !status || status.busy;
  const allowed = Boolean(status?.ready);
  const available = (name) => {
    const p = map.goals[name];
    return p && grid[p.row * map.width + p.column] === 0;
  };
  $("initial").disabled = busy || !status?.initial_available || !available("station");
  for (const button of destinationButtons) {
    const name = button.dataset.go;
    button.disabled = busy || !allowed || !available(name);
    button.setAttribute("aria-current", String(status && status.goal === name));
  }
}

$("initial").addEventListener("click", () => operation(() => api("/api/initial", {}), "初期位置を指定しました"));
$("stop").addEventListener("click", () => operation(() => api("/api/stop", {}), "停止を要求しました"));
for (const button of destinationButtons) {
  button.addEventListener("click", () => {
    const name = button.dataset.go;
    operation(() => api("/api/go", {name}), names[name] + "への走行を要求しました");
  });
}

async function poll() {
  const previousStatus = status;
  status = await api("/api/status", undefined, AbortSignal.timeout(900));
  $("status").textContent = status.state;
  $("detail").textContent = status.detail;
  refresh();
  if (JSON.stringify(previousStatus) !== JSON.stringify(status)) redraw();
}

async function startup() {
  try {
    await loadMap();
  } catch (error) {
    feedback(error.message, true);
    return;
  }
  updateStatus();
}

async function updateStatus() {
  try {
    await poll();
  } catch {
    status = null;
    $("status").textContent = "接続が切れました";
    $("detail").textContent = "再接続を待っています";
    refresh();
    redraw();
  } finally {
    setTimeout(updateStatus, 500);
  }
}
drawLidar();
pollScan();
startup();
