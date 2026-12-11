import { BoundedByteRingBuffer } from "./ring-buffer.js";

export const SENSOR_CONFIGS = Object.freeze({
  camera: { label: "Camera", topic: "/sensor/camera", rateHz: 30, payloadBytes: 640 * 360 * 3, color: "#ff7a45", queueBytes: 24 * 1024 * 1024 },
  lidar: { label: "LiDAR", topic: "/sensor/lidar", rateHz: 10, payloadBytes: 12_000 * 16, color: "#22b8a7", queueBytes: 8 * 1024 * 1024 },
  imu: { label: "IMU", topic: "/sensor/imu", rateHz: 100, payloadBytes: 37 * 8, color: "#5b7cfa", queueBytes: 64 * 1024 }
});

export function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

export function percentile(values, p) {
  if (!values.length) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const index = Math.min(sorted.length - 1, Math.max(0, Math.ceil((p / 100) * sorted.length) - 1));
  return sorted[index];
}

export function deterministicChecksum(sensor, sequence) {
  let hash = 2166136261;
  const text = `${sensor}:${sequence}:adp`;
  for (let i = 0; i < text.length; i += 1) {
    hash ^= text.charCodeAt(i);
    hash = Math.imul(hash, 16777619);
  }
  return hash >>> 0;
}

export class BoundedByteQueue extends BoundedByteRingBuffer {}

function closestIndex(items, timestamp) {
  let best = -1;
  let bestDelta = Infinity;
  for (let i = 0; i < items.length; i += 1) {
    const delta = Math.abs(items[i].sensorTime - timestamp);
    if (delta < bestDelta) {
      best = i;
      bestDelta = delta;
    }
  }
  return { index: best, delta: bestDelta };
}

export class ApproximateSynchronizer {
  constructor(windowMs = 55) {
    this.windowMs = windowMs;
    this.buffers = { camera: [], lidar: [], imu: [] };
    this.pendingCameras = [];
    this.matched = 0;
    this.expired = 0;
    this.errors = [];
    this.latestGroup = null;
  }

  reset() {
    Object.values(this.buffers).forEach((items) => { items.length = 0; });
    this.pendingCameras.length = 0;
    this.matched = 0;
    this.expired = 0;
    this.errors.length = 0;
    this.latestGroup = null;
  }

  setWindow(windowMs) {
    this.windowMs = windowMs;
  }

  feed(message) {
    const buffer = this.buffers[message.sensor];
    if (!buffer) return null;
    buffer.push(message);
    buffer.sort((a, b) => a.sensorTime - b.sensorTime);
    if (buffer.length > 300) buffer.splice(0, buffer.length - 300);
    if (message.sensor === "camera") this.pendingCameras.push(message);
    return this.tryMatch(message.sensorTime);
  }

  tryMatch(nowSensorTime) {
    let output = null;
    const keep = [];
    for (const camera of this.pendingCameras) {
      const lidarMatch = closestIndex(this.buffers.lidar, camera.sensorTime);
      const imuMatch = closestIndex(this.buffers.imu, camera.sensorTime);
      if (lidarMatch.delta <= this.windowMs && imuMatch.delta <= this.windowMs) {
        const lidar = this.buffers.lidar[lidarMatch.index];
        const imu = this.buffers.imu[imuMatch.index];
        const spread = Math.max(camera.sensorTime, lidar.sensorTime, imu.sensorTime)
          - Math.min(camera.sensorTime, lidar.sensorTime, imu.sensorTime);
        output = { camera, lidar, imu, spread };
        this.latestGroup = output;
        this.matched += 1;
        this.errors.push(spread);
        if (this.errors.length > 500) this.errors.shift();
      } else if (nowSensorTime - camera.sensorTime > this.windowMs * 2.5) {
        this.expired += 1;
      } else {
        keep.push(camera);
      }
    }
    this.pendingCameras = keep;
    return output;
  }

  get successRate() {
    const total = this.matched + this.expired;
    return total ? this.matched / total : 1;
  }

  get p99Error() {
    return percentile(this.errors, 99);
  }
}

export function mergeByTime(messages, field = "logTime") {
  return [...messages].sort((a, b) => {
    const delta = a[field] - b[field];
    if (delta !== 0) return delta;
    const sensorDelta = a.sensor.localeCompare(b.sensor);
    return sensorDelta || a.sequence - b.sequence;
  });
}
