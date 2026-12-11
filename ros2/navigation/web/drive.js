"use strict";

const destinationButtons = [...document.querySelectorAll("[data-go]")];
const lidarCanvas = $("lidar");
const lidarContext = lidarCanvas.getContext("2d");
const lidarColors = ["#0075c2", "#79488c"];
const lidarRange = 4;
let scan = null, rearHalfAngle = 0;

function mapLoaded() {}

function drawRearSector(context, x, y, radius, heading, lineWidth) {
  if (!rearHalfAngle) return;
  const rear = Math.PI - heading;
  context.beginPath();
  context.moveTo(x, y);
  context.arc(x, y, radius, rear - rearHalfAngle, rear + rearHalfAngle);
  context.closePath();
  context.fillStyle = "#79488c28";
  context.fill();
  context.strokeStyle = lidarColors[1];
  context.lineWidth = lineWidth;
  context.stroke();
}

mapOverlay = (context) => {
  if (!scan?.pose) return;
  const {column, row, heading} = scan.pose;
  const cos = Math.cos(heading) / map.resolution;
  const sin = Math.sin(heading) / map.resolution;
  const size = Math.max(1, 1.8 * map.width / (canvas.clientWidth || map.width));
  const [sensorForward, sensorLeft] = scan.sensor ?? [0, 0];
  drawRearSector(context, column + sensorForward * cos - sensorLeft * sin,
    row - sensorForward * sin - sensorLeft * cos, lidarRange / map.resolution, heading, size / 2);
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
  const scale = (center - 17) / lidarRange;
  const [sensorForward, sensorLeft] = scan?.sensor ?? [0, 0];
  context.clearRect(0, 0, lidarCanvas.width, lidarCanvas.height);
  drawRearSector(context, center, center, lidarRange * scale, Math.PI / 2, 1.2);
  context.strokeStyle = "#dbe3db";
  context.lineWidth = 1;
  context.fillStyle = "#526960";
  context.font = "12px sans-serif";
  context.textAlign = "center";
  context.fillText("前", center, 13);
  context.textAlign = "left";
  for (let metres = 1; metres <= lidarRange; metres++) {
    context.beginPath();
    context.arc(center, center, metres * scale, 0, 2 * Math.PI);
    context.stroke();
    context.fillText(metres + " m", center + metres * scale / Math.SQRT2 + 3, center + metres * scale / Math.SQRT2);
  }
  for (const [forward, left, excluded] of scan?.points ?? []) {
    const x = forward - sensorForward, y = left - sensorLeft;
    if (x ** 2 + y ** 2 > lidarRange ** 2) continue;
    context.fillStyle = lidarColors[Number(excluded)];
    context.fillRect(center - y * scale - 1, center - x * scale - 1, 2, 2);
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
    if (Number.isFinite(scan.rear_half_angle) && scan.rear_half_angle !== rearHalfAngle) {
      rearHalfAngle = scan.rear_half_angle;
      const degrees = Math.round(rearHalfAngle * 360 / Math.PI);
      $("lidar-sector-label").textContent = "走行判定から除外する後方" + degrees + "°";
    }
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
  $("retry").hidden = !status?.retry_available;
  for (const button of destinationButtons) {
    const name = button.dataset.go;
    button.disabled = busy || !allowed || !available(name);
    button.setAttribute("aria-current", String(status && status.goal === name));
  }
}

$("initial").addEventListener("click", () => operation(() => api("/api/initial", {}), "初期位置を指定しました"));
$("stop").addEventListener("click", () => operation(() => api("/api/stop", {}), "停止を要求しました"));
$("retry").addEventListener("click", () => operation(() => api("/api/retry", {}), "同じ行き先への再試行を要求しました"));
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
  renderDriveOutput(status.output);
  refresh();
  if (JSON.stringify(previousStatus) !== JSON.stringify(status)) redraw();
}

function renderDriveOutput(output) {
  const show = (id, value) => {
    const field = $(id);
    field.textContent = value ?? "";
    field.hidden = value == null;
  };
  const axes = output?.axes;
  show("drive-command", axes && "自動指令　前進 " + axes[0] + "% · 横 " + axes[1] + "% · 旋回 " + axes[2] + "%");
  show("motor-pwm", output?.pwm && "車輪PWM　" + output.pwm.join("% / ") + "%");
  const speed = output?.forward_speed;
  show("forward-speed", speed == null ? null : "推定前進速度　" + speed.toFixed(2) + " m/s");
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
    renderDriveOutput(null);
    refresh();
    redraw();
  } finally {
    setTimeout(updateStatus, 500);
  }
}
drawLidar();
pollScan();
startup();
