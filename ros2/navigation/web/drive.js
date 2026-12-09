"use strict";

const destinationButtons = [...document.querySelectorAll("[data-go]")];

function mapLoaded() {}

async function afterAction() {
  await poll();
}

function refresh() {
  if (!map) return;
  const busy = !status || status.busy;
  const allowed = Boolean(status && (!status.live || status.ready));
  const available = (name) => {
    const p = map.goals[name];
    return p && grid[p.row * map.width + p.column] === 0;
  };
  $("initial").disabled = busy || !available("station");
  for (const button of destinationButtons) {
    const name = button.dataset.go;
    button.disabled = busy || !allowed || !available(name) || (!status.live && !available("station"));
    button.setAttribute("aria-current", String(status && status.goal === name));
  }
}

$("initial").addEventListener("click", () => operation(() => api("/api/initial", {}), "初期位置を指定しました"));
$("stop").addEventListener("click", () => operation(() => api("/api/stop", {}), "停止を要求しました"));
for (const button of destinationButtons) {
  button.addEventListener("click", () => {
    const name = button.dataset.go;
    operation(() => api("/api/go", {name}), names[name] + "を指定しました");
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
