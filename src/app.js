import { ADPEngine } from "./engine.js";
import { clamp } from "./core.js";

const $ = (selector) => document.querySelector(selector);
const $$ = (selector) => [...document.querySelectorAll(selector)];
const engine = new ADPEngine();

const camera = $("#cameraCanvas");
const lidar = $("#lidarCanvas");
const imu = $("#imuCanvas");
const cameraCtx = camera.getContext("2d");
const lidarCtx = lidar.getContext("2d");
const imuCtx = imu.getContext("2d");
let lastUi = 0;

function formatBytes(bytes) {
  if (bytes >= 1_000_000_000) return `${(bytes / 1_000_000_000).toFixed(2)} GB`;
  if (bytes >= 1_000_000) return `${(bytes / 1_000_000).toFixed(1)} MB`;
  if (bytes >= 1_000) return `${(bytes / 1_000).toFixed(1)} KB`;
  return `${bytes} B`;
}

function formatTime(ms) {
  return `${(ms / 1000).toFixed(3)} s`;
}

function drawCamera(message, mode) {
  const { width: w, height: h } = camera;
  const phase = message?.signal?.phase || 0;
  const gradient = cameraCtx.createLinearGradient(0, 0, 0, h);
  gradient.addColorStop(0, "#c6e2f2");
  gradient.addColorStop(0.48, "#e9edf0");
  gradient.addColorStop(0.49, "#778b68");
  gradient.addColorStop(1, "#283039");
  cameraCtx.fillStyle = gradient;
  cameraCtx.fillRect(0, 0, w, h);

  cameraCtx.fillStyle = "rgba(31,48,42,.46)";
  for (let i = 0; i < 11; i += 1) {
    const x = i * 82 - ((phase * 7) % 82);
    cameraCtx.beginPath();
    cameraCtx.arc(x, h * 0.47, 52 + (i % 3) * 9, Math.PI, 0);
    cameraCtx.fill();
  }

  cameraCtx.fillStyle = "#343a40";
  cameraCtx.beginPath();
  cameraCtx.moveTo(w * 0.37, h * 0.47);
  cameraCtx.lineTo(w * 0.63, h * 0.47);
  cameraCtx.lineTo(w * 0.95, h);
  cameraCtx.lineTo(w * 0.05, h);
  cameraCtx.closePath();
  cameraCtx.fill();

  cameraCtx.strokeStyle = "rgba(255,255,255,.92)";
  cameraCtx.lineWidth = 5;
  cameraCtx.setLineDash([24, 18]);
  cameraCtx.lineDashOffset = phase * 55;
  for (const x of [0.44, 0.56]) {
    cameraCtx.beginPath();
    cameraCtx.moveTo(w * x, h * 0.52);
    cameraCtx.lineTo(w * (x + (x < 0.5 ? -0.13 : 0.13)), h);
    cameraCtx.stroke();
  }
  cameraCtx.setLineDash([]);

  const carX = w * 0.49 + Math.sin(phase * 0.8) * 24;
  const carY = h * 0.58;
  cameraCtx.fillStyle = "#ff7a45";
  cameraCtx.fillRect(carX - 28, carY, 56, 28);
  cameraCtx.fillStyle = "#26323b";
  cameraCtx.fillRect(carX - 18, carY - 12, 36, 14);
  cameraCtx.fillStyle = "#dff4ff";
  cameraCtx.fillRect(carX - 14, carY - 9, 28, 8);

  cameraCtx.strokeStyle = mode === "replay" ? "#5b7cfa" : "#ff7a45";
  cameraCtx.lineWidth = 2;
  cameraCtx.strokeRect(carX - 38, carY - 22, 76, 58);
  cameraCtx.fillStyle = cameraCtx.strokeStyle;
  cameraCtx.font = "600 13px system-ui";
  cameraCtx.fillText(mode === "replay" ? "REPLAY TARGET" : "TRACKED OBJECT", carX - 38, carY - 29);

  cameraCtx.fillStyle = "rgba(14,22,28,.74)";
  cameraCtx.fillRect(18, 18, 210, 56);
  cameraCtx.fillStyle = "#fff";
  cameraCtx.font = "600 15px ui-monospace, monospace";
  cameraCtx.fillText(`CAM #${message?.sequence ?? "—"}`, 32, 42);
  cameraCtx.fillStyle = "#b9c5cd";
  cameraCtx.font = "12px ui-monospace, monospace";
  cameraCtx.fillText(`sensor ${message ? formatTime(message.sensorTime) : "—"}`, 32, 62);
}

function drawLidar(message) {
  const { width: w, height: h } = lidar;
  lidarCtx.fillStyle = "#071a20";
  lidarCtx.fillRect(0, 0, w, h);
  const cx = w / 2;
  const cy = h * 0.7;
  lidarCtx.strokeStyle = "rgba(87,202,189,.14)";
  lidarCtx.lineWidth = 1;
  for (let r = 45; r < 300; r += 45) {
    lidarCtx.beginPath();
    lidarCtx.arc(cx, cy, r, Math.PI, Math.PI * 2);
    lidarCtx.stroke();
  }
  for (let a = 0; a <= 180; a += 15) {
    const rad = (Math.PI * a) / 180;
    lidarCtx.beginPath();
    lidarCtx.moveTo(cx, cy);
    lidarCtx.lineTo(cx + Math.cos(rad) * 360, cy - Math.sin(rad) * 360);
    lidarCtx.stroke();
  }

  const seed = message?.sequence ?? 0;
  for (let i = 0; i < 520; i += 1) {
    const angle = Math.PI + ((i * 37 + seed * 2) % 180) * Math.PI / 180;
    const lane = i % 9;
    const radius = 35 + ((i * 61 + seed * 17) % 275);
    const x = cx + Math.cos(angle) * radius;
    const y = cy + Math.sin(angle) * radius * 0.72;
    const alpha = 0.28 + (1 - radius / 320) * 0.65;
    lidarCtx.fillStyle = lane < 2 ? `rgba(255,122,69,${alpha})` : `rgba(62,220,194,${alpha})`;
    lidarCtx.fillRect(x, y, lane < 2 ? 3 : 2, lane < 2 ? 3 : 2);
  }
  lidarCtx.fillStyle = "#e9fffb";
  lidarCtx.beginPath();
  lidarCtx.moveTo(cx, cy - 10);
  lidarCtx.lineTo(cx - 8, cy + 8);
  lidarCtx.lineTo(cx + 8, cy + 8);
  lidarCtx.closePath();
  lidarCtx.fill();
}

function drawImu(history) {
  const { width: w, height: h } = imu;
  imuCtx.fillStyle = "#f8fafb";
  imuCtx.fillRect(0, 0, w, h);
  imuCtx.strokeStyle = "#e4eaee";
  imuCtx.lineWidth = 1;
  for (let y = 30; y < h; y += 40) {
    imuCtx.beginPath();
    imuCtx.moveTo(0, y);
    imuCtx.lineTo(w, y);
    imuCtx.stroke();
  }
  for (let x = 0; x < w; x += 76) {
    imuCtx.beginPath();
    imuCtx.moveTo(x, 0);
    imuCtx.lineTo(x, h);
    imuCtx.stroke();
  }
  if (history.length < 2) return;
  const series = [
    { key: "x", color: "#ff7a45" },
    { key: "y", color: "#22b8a7" },
    { key: "z", color: "#5b7cfa" }
  ];
  series.forEach(({ key, color }) => {
    imuCtx.strokeStyle = color;
    imuCtx.lineWidth = 2;
    imuCtx.beginPath();
    history.forEach((item, index) => {
      const x = (index / (history.length - 1)) * w;
      const y = h / 2 - item[key] * h * 0.36;
      if (index === 0) imuCtx.moveTo(x, y);
      else imuCtx.lineTo(x, y);
    });
    imuCtx.stroke();
  });
}

function renderTimeline(group, windowMs) {
  const container = $("#syncTimeline");
  if (!group) {
    container.innerHTML = `<div class="timeline-empty">等待 Camera、LiDAR、IMU 落入 ±${windowMs} ms 窗口</div>`;
    return;
  }
  const center = group.camera.sensorTime;
  const range = Math.max(120, windowMs * 2.4);
  const nodes = [group.camera, group.lidar, group.imu].map((item) => {
    const x = clamp(50 + ((item.sensorTime - center) / range) * 100, 5, 95);
    return `<div class="timeline-node ${item.sensor}" style="left:${x}%"><b>${item.sensor.toUpperCase()}</b><span>${(item.sensorTime - center).toFixed(1)} ms</span></div>`;
  }).join("");
  container.innerHTML = `<div class="window-zone" style="left:${50 - windowMs / range * 100}%;width:${windowMs / range * 200}%"></div><div class="timeline-axis"></div>${nodes}`;
}

function updatePipeline(snapshot) {
  const queueWarn = snapshot.queueRatio > 0.58;
  $("[data-stage='queue']").classList.toggle("warning", queueWarn);
  $("[data-stage='writer']").classList.toggle("warning", snapshot.faults.congestion);
  $("[data-stage='dds']").classList.toggle("warning", snapshot.faults.network);
  $("[data-stage='sync']").classList.toggle("warning", snapshot.sync.rate < 0.8);
  $("#transportState").textContent = snapshot.faults.network ? "3% 丢包 + 抖动" : "延迟 2–8 ms";
  $("#queueState").textContent = `水位 ${(snapshot.queueRatio * 100).toFixed(0)}%`;
  $("#writerState").textContent = snapshot.faults.congestion ? "拥堵 20 MB/s" : "稳定 120 MB/s";
  $("#syncState").textContent = `窗口 ±${snapshot.sync.windowMs} ms`;
}

function updateFaultCards(snapshot) {
  $$(".fault-card").forEach((card) => {
    const name = card.dataset.fault;
    const active = name === "imuStop" ? snapshot.faults.imuStopActive : snapshot.faults[name];
    card.classList.toggle("active", active);
    card.querySelector("em").textContent = name === "imuStop" ? (active ? "ACTIVE" : "TRIGGER") : (active ? "ON" : "OFF");
  });
}

function render(snapshot) {
  const modeBadge = $("#modeBadge");
  const replaying = snapshot.mode === "replay";
  modeBadge.className = `mode-badge ${replaying ? "replay" : "live"}`;
  modeBadge.innerHTML = `<span></span>${replaying ? "REPLAY · LOG TIME" : snapshot.running ? "LIVE · RECORDING" : "PIPELINE · PAUSED"}`;
  $("#pauseBtn").textContent = snapshot.running ? (replaying ? "暂停回放" : "暂停采集") : "继续运行";
  $("#replayBtn").textContent = replaying ? "返回实时采集" : "回放录制";

  $("#recordedCount").textContent = snapshot.recordedCount.toLocaleString();
  $("#recordedBytes").textContent = formatBytes(snapshot.recordedBytes);
  $("#recordedDuration").textContent = `${snapshot.recordedDuration.toFixed(1)} s`;
  $("#throughput").textContent = snapshot.mode === "live" ? snapshot.throughputMBps.toFixed(1) : "0.0";
  $("#queueWater").textContent = `${(snapshot.queueRatio * 100).toFixed(0)}%`;
  $("#queueBytes").textContent = `${formatBytes(snapshot.queueBytes)} / ${formatBytes(snapshot.queueMaxBytes)}`;
  $("#dropCount").textContent = (snapshot.stats.ddsDropped + snapshot.stats.queueDropped).toLocaleString();
  $("#dropDetail").textContent = `DDS ${snapshot.stats.ddsDropped} · Queue ${snapshot.stats.queueDropped}`;
  $("#writeP99").textContent = snapshot.writeP99.toFixed(1);
  $("#syncRate").textContent = `${(snapshot.sync.rate * 100).toFixed(1)}%`;
  $("#syncDetail").textContent = `P99 ${snapshot.sync.p99.toFixed(1)} ms`;
  $("#replayClock").textContent = replaying ? `${(snapshot.replay.time / 1000).toFixed(1)}s` : "—";
  $("#replayDetail").textContent = replaying ? `${snapshot.replay.speed}× · ${snapshot.replay.index} / ${snapshot.recordedCount}` : "等待录制数据";

  for (const sensor of ["camera", "lidar", "imu"]) {
    const message = snapshot.latest[sensor];
    $(`#${sensor}Seq`).textContent = `seq ${message?.sequence ?? "—"}`;
    $(`#${sensor}Time`).textContent = `sensor ${message ? formatTime(message.sensorTime) : "—"}`;
  }
  $("#cameraSource").textContent = replaying ? "REPLAY SOURCE" : "LIVE INPUT";

  const group = snapshot.sync.latestGroup;
  $("#syncGroup").textContent = group ? `group #${group.camera.sequence}` : "等待匹配";
  $("#syncCamera").textContent = group ? `#${group.camera.sequence}` : "—";
  $("#syncLidar").textContent = group ? `#${group.lidar.sequence}` : "—";
  $("#syncImu").textContent = group ? `#${group.imu.sequence}` : "—";
  $("#syncSpread").textContent = group ? `${group.spread.toFixed(1)} ms` : "—";
  renderTimeline(group, snapshot.sync.windowMs);

  $("#seekRange").value = snapshot.replay.duration ? Math.round(snapshot.replay.time / snapshot.replay.duration * 1000) : 0;
  $("#seekEnd").textContent = `${(snapshot.recordedDuration).toFixed(1)}s`;
  $("#eventLog").innerHTML = snapshot.events.length
    ? snapshot.events.slice(0, 7).map((item) => `<div class="event ${item.type}"><time>${item.at}</time><span>${item.text}</span></div>`).join("")
    : `<div class="event info"><time>—</time><span>流水线已启动，等待故障事件</span></div>`;

  updatePipeline(snapshot);
  updateFaultCards(snapshot);
  drawCamera(snapshot.latest.camera, snapshot.mode);
  drawLidar(snapshot.latest.lidar);
  drawImu(snapshot.imuHistory);
}

engine.addEventListener("tick", (event) => {
  const timestamp = performance.now();
  if (timestamp - lastUi > 80) {
    render(event.detail);
    lastUi = timestamp;
  }
});

$("#pauseBtn").addEventListener("click", () => engine.togglePause());
$("#clearBtn").addEventListener("click", () => engine.clearRecording());
$("#replayBtn").addEventListener("click", () => {
  const snapshot = engine.snapshot();
  if (snapshot.mode === "replay") engine.resumeLive();
  else engine.startReplay();
});
$("#speedSelect").addEventListener("change", (event) => engine.setReplaySpeed(event.target.value));
$("#syncWindow").addEventListener("input", (event) => {
  $("#syncWindowValue").textContent = `${event.target.value} ms`;
  engine.setSyncWindow(event.target.value);
});
$("#seekRange").addEventListener("input", (event) => engine.seekReplay(Number(event.target.value) / 1000));
$$(".fault-card").forEach((card) => card.addEventListener("click", () => engine.toggleFault(card.dataset.fault)));

engine.log("实时采集已启动，Writer 正在异步记录", "ok");
engine.start();
