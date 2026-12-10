import {
  ApproximateSynchronizer,
  BoundedByteQueue,
  SENSOR_CONFIGS,
  clamp,
  deterministicChecksum,
  mergeByTime,
  percentile
} from "./core.js";

const randomBetween = (min, max) => min + Math.random() * (max - min);
const now = () => performance.now();

function createStats() {
  return {
    published: { camera: 0, lidar: 0, imu: 0 },
    received: { camera: 0, lidar: 0, imu: 0 },
    written: { camera: 0, lidar: 0, imu: 0 },
    replayed: { camera: 0, lidar: 0, imu: 0 },
    ddsDropped: 0,
    queueDropped: 0,
    logicalBytesInWindow: 0,
    writeLatencies: []
  };
}

export class ADPEngine extends EventTarget {
  constructor() {
    super();
    this.mode = "live";
    this.running = true;
    this.recording = true;
    this.simTime = 0;
    this.realLast = now();
    this.startedAt = this.realLast;
    this.nextDue = { camera: 0, lidar: 0, imu: 0 };
    this.sequences = { camera: 0, lidar: 0, imu: 0 };
    this.transport = [];
    this.queues = Object.fromEntries(Object.entries(SENSOR_CONFIGS).map(([sensor, config]) => [
      sensor,
      new BoundedByteQueue({ maxItems: sensor === "imu" ? 512 : 64, maxBytes: config.queueBytes, policy: "drop-oldest" })
    ]));
    this.writerCredit = 0;
    this.writerCursor = 0;
    this.recorded = [];
    this.recordedBytes = 0;
    this.recordingStart = null;
    this.recordingEnd = null;
    this.replay = { index: 0, time: 0, speed: 1, baseLogTime: 0, messages: [], duration: 0 };
    this.synchronizer = new ApproximateSynchronizer(55);
    this.stats = createStats();
    this.latest = { camera: null, lidar: null, imu: null };
    this.imuHistory = [];
    this.events = [];
    this.faults = { congestion: false, network: false, clock: false, imuStopUntil: 0 };
    this.metrics = { throughputMBps: 0, lastThroughputAt: now(), lastSnapshotBytes: 0 };
    this.frame = null;
  }

  start() {
    if (this.frame) return;
    this.realLast = now();
    const loop = (timestamp) => {
      const delta = Math.min(0.1, Math.max(0, (timestamp - this.realLast) / 1000));
      this.realLast = timestamp;
      this.tick(delta);
      this.frame = requestAnimationFrame(loop);
    };
    this.frame = requestAnimationFrame(loop);
  }

  stop() {
    if (this.frame) cancelAnimationFrame(this.frame);
    this.frame = null;
  }

  tick(realDelta) {
    if (this.running) {
      if (this.mode === "live") this.tickLive(realDelta);
      else this.tickReplay(realDelta);
    }
    this.updateMetrics();
    this.dispatchEvent(new CustomEvent("tick", { detail: this.snapshot() }));
  }

  tickLive(delta) {
    this.simTime += delta * 1000;
    for (const [sensor, config] of Object.entries(SENSOR_CONFIGS)) {
      const interval = 1000 / config.rateHz;
      let guard = 0;
      while (this.nextDue[sensor] <= this.simTime && guard < 20) {
        if (!(sensor === "imu" && this.simTime < this.faults.imuStopUntil)) {
          this.publishSensor(sensor, this.nextDue[sensor]);
        }
        this.nextDue[sensor] += interval;
        guard += 1;
      }
    }
    this.deliverTransport();
    this.drainWriter(delta);
  }

  publishSensor(sensor, idealTime) {
    const config = SENSOR_CONFIGS[sensor];
    const sequence = this.sequences[sensor]++;
    const jitter = randomBetween(-0.7, 0.7);
    let offset = sensor === "camera" ? 3 : sensor === "lidar" ? -2 : 0;
    if (this.faults.clock && sensor === "lidar") offset += 120;
    const sensorTime = idealTime + offset + jitter;
    const message = {
      sensor,
      topic: config.topic,
      sequence,
      sensorTime,
      publishTime: this.simTime,
      logTime: null,
      enqueueTime: null,
      writeTime: null,
      payloadBytes: config.payloadBytes,
      checksum: deterministicChecksum(sensor, sequence),
      source: "live",
      signal: this.makeSignal(sensor, sensorTime)
    };
    this.stats.published[sensor] += 1;
    this.stats.logicalBytesInWindow += config.payloadBytes;

    if (this.faults.network && Math.random() < 0.03) {
      this.stats.ddsDropped += 1;
      this.log(`DDS 丢弃 ${sensor} #${sequence}`, "warn");
      return;
    }

    const latency = randomBetween(2, 8) + (this.faults.network ? randomBetween(0, 16) : 0);
    this.transport.push({ deliverAt: this.simTime + latency, message });
  }

  makeSignal(sensor, time) {
    const t = time / 1000;
    if (sensor === "imu") {
      return {
        x: Math.sin(t * 2.1) * 0.7 + Math.sin(t * 8) * 0.08,
        y: Math.cos(t * 1.4) * 0.45,
        z: Math.sin(t * 0.75) * 0.28
      };
    }
    return { phase: t };
  }

  deliverTransport() {
    const pending = [];
    for (const packet of this.transport) {
      if (packet.deliverAt <= this.simTime) this.receive(packet.message);
      else pending.push(packet);
    }
    this.transport = pending;
  }

  receive(message) {
    message.logTime = this.simTime;
    message.enqueueTime = this.simTime;
    this.stats.received[message.sensor] += 1;
    this.latest[message.sensor] = message;
    this.synchronizer.feed(message);
    if (message.sensor === "imu") {
      this.imuHistory.push({ ...message.signal, time: message.sensorTime });
      if (this.imuHistory.length > 220) this.imuHistory.shift();
    }

    const result = this.queues[message.sensor].push(message);
    if (!result.accepted || result.dropped) {
      this.stats.queueDropped += 1;
      const dropped = result.dropped || message;
      this.log(`Queue 丢弃 ${dropped.sensor} #${dropped.sequence}`, "warn");
    }
  }

  drainWriter(delta) {
    const mbps = this.faults.congestion ? 20 : 120;
    this.writerCredit += mbps * 1_000_000 * delta;
    const sensors = Object.keys(SENSOR_CONFIGS);
    let guard = 0;
    while (guard < 1000) {
      let wrote = false;
      for (let i = 0; i < sensors.length; i += 1) {
        const sensor = sensors[(this.writerCursor + i) % sensors.length];
        const queue = this.queues[sensor];
        const next = queue.items[0];
        if (next && next.payloadBytes <= this.writerCredit) {
          const message = queue.shift();
          this.writerCredit -= message.payloadBytes;
          message.writeTime = this.simTime;
          this.stats.written[sensor] += 1;
          const latency = message.writeTime - message.publishTime;
          this.stats.writeLatencies.push(latency);
          if (this.stats.writeLatencies.length > 800) this.stats.writeLatencies.shift();
          if (this.recording) this.record(message);
          this.writerCursor = (this.writerCursor + i + 1) % sensors.length;
          wrote = true;
          break;
        }
      }
      if (!wrote) break;
      guard += 1;
    }
    this.writerCredit = Math.min(this.writerCredit, 12_000_000);
  }

  record(message) {
    const copy = {
      sensor: message.sensor,
      topic: message.topic,
      sequence: message.sequence,
      sensorTime: message.sensorTime,
      publishTime: message.publishTime,
      logTime: message.logTime,
      writeTime: message.writeTime,
      payloadBytes: message.payloadBytes,
      checksum: message.checksum,
      signal: message.signal
    };
    if (this.recordingStart === null) this.recordingStart = copy.logTime;
    this.recordingEnd = copy.logTime;
    this.recorded.push(copy);
    this.recordedBytes += copy.payloadBytes;
    if (this.recorded.length > 30_000) {
      const removed = this.recorded.splice(0, 1000);
      this.recordedBytes -= removed.reduce((sum, item) => sum + item.payloadBytes, 0);
      this.recordingStart = this.recorded[0]?.logTime ?? null;
    }
  }

  tickReplay(delta) {
    if (!this.replay.messages.length) return;
    this.replay.time += delta * 1000 * this.replay.speed;
    while (this.replay.index < this.replay.messages.length) {
      const message = this.replay.messages[this.replay.index];
      const offset = message.logTime - this.replay.baseLogTime;
      if (offset > this.replay.time) break;
      const replayed = { ...message, source: "replay" };
      this.latest[replayed.sensor] = replayed;
      this.stats.replayed[replayed.sensor] += 1;
      this.synchronizer.feed(replayed);
      if (replayed.sensor === "imu") {
        this.imuHistory.push({ ...replayed.signal, time: replayed.sensorTime });
        if (this.imuHistory.length > 220) this.imuHistory.shift();
      }
      this.replay.index += 1;
    }
    if (this.replay.index >= this.replay.messages.length) {
      this.running = false;
      this.log("回放完成：已按 log_time 发布全部消息", "ok");
    }
  }

  startReplay() {
    if (this.recorded.length < 3) {
      this.log("录制数据不足，至少等待几秒后再回放", "warn");
      return false;
    }
    this.mode = "replay";
    this.running = true;
    this.recording = false;
    this.transport.length = 0;
    Object.values(this.queues).forEach((queue) => queue.clear());
    this.synchronizer.reset();
    this.imuHistory.length = 0;
    this.replay.messages = mergeByTime(this.recorded, "logTime");
    this.replay.baseLogTime = this.replay.messages[0].logTime;
    this.replay.duration = this.replay.messages.at(-1).logTime - this.replay.baseLogTime;
    this.replay.index = 0;
    this.replay.time = 0;
    this.stats.replayed = { camera: 0, lidar: 0, imu: 0 };
    this.log(`开始回放 ${this.replay.messages.length} 条消息`, "ok");
    return true;
  }

  resumeLive() {
    this.mode = "live";
    this.running = true;
    this.recording = true;
    this.synchronizer.reset();
    this.log("切回实时采集并继续录制", "ok");
  }

  togglePause() {
    this.running = !this.running;
    this.log(this.running ? "流水线继续运行" : "流水线已暂停", this.running ? "ok" : "info");
  }

  clearRecording() {
    this.recorded.length = 0;
    this.recordedBytes = 0;
    this.recordingStart = null;
    this.recordingEnd = null;
    this.log("已清空内存录制数据集", "info");
  }

  setReplaySpeed(speed) {
    this.replay.speed = Number(speed);
    this.log(`回放速度调整为 ${this.replay.speed}×`, "info");
  }

  seekReplay(ratio) {
    if (this.mode !== "replay" || !this.replay.messages.length) return;
    const clamped = clamp(ratio, 0, 1);
    this.replay.time = this.replay.duration * clamped;
    const target = this.replay.baseLogTime + this.replay.time;
    let low = 0;
    let high = this.replay.messages.length;
    while (low < high) {
      const mid = (low + high) >> 1;
      if (this.replay.messages[mid].logTime < target) low = mid + 1;
      else high = mid;
    }
    this.replay.index = low;
    this.synchronizer.reset();
    this.imuHistory.length = 0;
    this.log(`跳转到 ${(this.replay.time / 1000).toFixed(1)}s`, "info");
  }

  setSyncWindow(value) {
    this.synchronizer.setWindow(Number(value));
  }

  toggleFault(name) {
    if (name === "imuStop") {
      this.faults.imuStopUntil = this.simTime + 3000;
      this.log("已注入 IMU 停发 3 秒", "warn");
      return true;
    }
    this.faults[name] = !this.faults[name];
    const labels = { congestion: "磁盘拥堵", network: "DDS 丢包", clock: "LiDAR 时钟漂移" };
    this.log(`${labels[name]} ${this.faults[name] ? "已开启" : "已关闭"}`, this.faults[name] ? "warn" : "ok");
    return this.faults[name];
  }

  updateMetrics() {
    const current = now();
    if (current - this.metrics.lastThroughputAt >= 1000) {
      const elapsed = (current - this.metrics.lastThroughputAt) / 1000;
      const bytes = this.stats.logicalBytesInWindow - this.metrics.lastSnapshotBytes;
      this.metrics.throughputMBps = bytes / elapsed / 1_000_000;
      this.metrics.lastSnapshotBytes = this.stats.logicalBytesInWindow;
      this.metrics.lastThroughputAt = current;
    }
  }

  log(text, type = "info") {
    this.events.unshift({ text, type, at: new Date().toLocaleTimeString("zh-CN", { hour12: false }) });
    if (this.events.length > 24) this.events.pop();
  }

  snapshot() {
    const totalBytes = Object.values(this.queues).reduce((sum, queue) => sum + queue.bytes, 0);
    const maxBytes = Object.values(this.queues).reduce((sum, queue) => sum + queue.maxBytes, 0);
    const duration = this.recordingStart === null ? 0 : Math.max(0, (this.recordingEnd - this.recordingStart) / 1000);
    return {
      mode: this.mode,
      running: this.running,
      recording: this.recording,
      simTime: this.simTime,
      latest: this.latest,
      imuHistory: this.imuHistory,
      queues: Object.fromEntries(Object.entries(this.queues).map(([sensor, queue]) => [sensor, {
        bytes: queue.bytes,
        maxBytes: queue.maxBytes,
        fillRatio: queue.fillRatio,
        length: queue.length,
        highWaterBytes: queue.highWaterBytes,
        dropped: queue.dropped
      }])),
      queueBytes: totalBytes,
      queueMaxBytes: maxBytes,
      queueRatio: totalBytes / maxBytes,
      recordedCount: this.recorded.length,
      recordedBytes: this.recordedBytes,
      recordedDuration: duration,
      stats: this.stats,
      throughputMBps: this.metrics.throughputMBps,
      writeP99: percentile(this.stats.writeLatencies, 99),
      sync: {
        latestGroup: this.synchronizer.latestGroup,
        rate: this.synchronizer.successRate,
        p99: this.synchronizer.p99Error,
        windowMs: this.synchronizer.windowMs
      },
      replay: { ...this.replay, messages: undefined },
      faults: { ...this.faults, imuStopActive: this.simTime < this.faults.imuStopUntil },
      events: this.events
    };
  }
}
