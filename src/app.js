import { ADPEngine } from "./engine.js";
import { clamp } from "./core.js";
import { cameraPayloadToImageData } from "./payload/camera-payload.js";
import { crc32Hex } from "./payload/crc32.js";
import { lidarPayloadView } from "./payload/lidar-payload.js";

const $ = (selector) => document.querySelector(selector);
const $$ = (selector) => [...document.querySelectorAll(selector)];
const engine = new ADPEngine();

const camera = $("#cameraCanvas");
const lidar = $("#lidarCanvas");
const imu = $("#imuCanvas");
const cameraCtx = camera.getContext("2d");
const lidarCtx = lidar.getContext("2d");
const imuCtx = imu.getContext("2d");
const cameraFrame = document.createElement("canvas");
const cameraFrameCtx = cameraFrame.getContext("2d");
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
  cameraCtx.fillStyle = "#10252d";
  cameraCtx.fillRect(0, 0, w, h);
  if (message?.payload) {
    const descriptor = message.descriptor;
    cameraFrame.width = descriptor.width;
    cameraFrame.height = descriptor.height;
    cameraFrameCtx.putImageData(cameraPayloadToImageData(message.payload, descriptor), 0, 0);
    cameraCtx.drawImage(cameraFrame, 0, 0, w, h);
  }

  const integrity = message?.integrity;
  const crcLabel = integrity ? (integrity.ok ? "CRC PASS" : "CRC FAIL") : (message ? `CRC ${crc32Hex(message.crc32)}` : "CRC —");
  cameraCtx.fillStyle = "rgba(14,22,28,.78)";
  cameraCtx.fillRect(18, 18, 250, 72);
  cameraCtx.fillStyle = "#fff";
  cameraCtx.font = "600 15px ui-monospace, monospace";
  cameraCtx.fillText(`CAM #${message?.sequence ?? "—"} · ${mode.toUpperCase()}`, 32, 42);
  cameraCtx.fillStyle = integrity?.ok === false ? "#ff8f70" : "#8be2d5";
  cameraCtx.font = "600 12px ui-monospace, monospace";
  cameraCtx.fillText(crcLabel, 32, 62);
  cameraCtx.fillStyle = "#b9c5cd";
  cameraCtx.font = "11px ui-monospace, monospace";
  cameraCtx.fillText(`sensor ${message ? formatTime(message.sensorTime) : "—"}`, 32, 80);
}

function drawLidar(message) {
  const { width: w, height: h } = lidar;
  lidarCtx.fillStyle = "#071a20";
  lidarCtx.fillRect(0, 0, w, h);
  const cx = w / 2;
  const cy = h * 0.88;
  const scale = 7.2;
  lidarCtx.strokeStyle = "rgba(87,202,189,.14)";
  lidarCtx.lineWidth = 1;
  for (let range = 10; range <= 40; range += 10) {
    lidarCtx.beginPath();
    lidarCtx.arc(cx, cy, range * scale, Math.PI, Math.PI * 2);
    lidarCtx.stroke();
  }
  lidarCtx.strokeStyle = "rgba(87,202,189,.10)";
  lidarCtx.beginPath();
  lidarCtx.moveTo(cx, cy);
  lidarCtx.lineTo(cx, 0);
  lidarCtx.stroke();

  if (message?.payload) {
    const points = lidarPayloadView(message.payload);
    const pointCount = points.length / 4;
    const stride = Math.max(1, Math.floor(pointCount / 1800));
    for (let point = 0; point < pointCount; point += stride) {
      const offset = point * 4;
      const forward = points[offset];
      const lateral = points[offset + 1];
      const height = points[offset + 2];
      const intensity = points[offset + 3];
      const x = cx + lateral * scale;
      const y = cy - forward * scale;
      if (x < 0 || x >= w || y < 0 || y >= h) continue;
      const alpha = 0.35 + intensity * 0.65;
      lidarCtx.fillStyle = height > -0.8 ? `rgba(255,122,69,${alpha})` : `rgba(62,220,194,${alpha})`;
      const size = intensity > 0.8 ? 2.4 : 1.5;
      lidarCtx.fillRect(x, y, size, size);
    }
  }

  lidarCtx.fillStyle = "#e9fffb";
  lidarCtx.beginPath();
  lidarCtx.moveTo(cx, cy - 11);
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
  $("#storageState").textContent = `${snapshot.storage.chunkCount} Chunk · ${formatBytes(snapshot.storage.pendingBytes)} pending`;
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
  $("#dropCount").textContent = (snapshot.stats.ddsDropped + snapshot.stats.queueDropped + snapshot.stats.poolDropped).toLocaleString();
  $("#dropDetail").textContent = `DDS ${snapshot.stats.ddsDropped} · Queue ${snapshot.stats.queueDropped} · Pool ${snapshot.stats.poolDropped}`;
  $("#writeP99").textContent = snapshot.writeP99.toFixed(1);
  $("#crcFailures").textContent = snapshot.stats.crcFailures.toLocaleString();
  $("#crcDetail").textContent = `注入 ${snapshot.stats.corruptedInjected} · 已校验回放`;
  $("#chunkCount").textContent = snapshot.storage.chunkCount.toLocaleString();
  $("#chunkDetail").textContent = `${formatBytes(snapshot.storage.storageBytes)} · 淘汰 ${snapshot.storage.evictedChunks}`;
  $("#syncRate").textContent = `${(snapshot.sync.rate * 100).toFixed(1)}%`;
  $("#syncDetail").textContent = `P99 ${snapshot.sync.p99.toFixed(1)} ms`;
  $("#replayClock").textContent = replaying ? `${(snapshot.replay.time / 1000).toFixed(1)}s` : "—";
  $("#replayDetail").textContent = replaying ? `${snapshot.replay.speed}× · ${snapshot.replay.index} / ${snapshot.replay.total}` : "等待录制数据";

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
