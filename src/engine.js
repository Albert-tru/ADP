import {
  ApproximateSynchronizer,
  BoundedByteQueue,
  SENSOR_CONFIGS,
  clamp,
  percentile
} from "./core.js";
import { BufferPool } from "./payload/buffer-pool.js";
import { CameraPayloadGenerator, CAMERA_PAYLOAD_BYTES } from "./payload/camera-payload.js";
import { createFrameEnvelope, FAULT_FLAGS } from "./payload/envelope.js";
import { ImuPayloadGenerator, IMU_PAYLOAD_BYTES, decodeImuPayload } from "./payload/imu-payload.js";
import { LidarPayloadGenerator, LIDAR_PAYLOAD_BYTES } from "./payload/lidar-payload.js";
import { DeterministicRandom, SensorClock } from "./payload/sensor-clock.js";
import { ChunkReader } from "./storage/chunk-reader.js";
import { ChunkStore } from "./storage/chunk-store.js";
import { ChunkWriter } from "./storage/chunk-writer.js";

const now = () => performance.now();

function createStats() {
  return {
    published: { camera: 0, lidar: 0, imu: 0 },
    received: { camera: 0, lidar: 0, imu: 0 },
    written: { camera: 0, lidar: 0, imu: 0 },
    replayed: { camera: 0, lidar: 0, imu: 0 },
    ddsDropped: 0,
    queueDropped: 0,
    poolDropped: 0,
    crcFailures: 0,
    corruptedInjected: 0,
    actualBytesInWindow: 0,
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
    this.nextDue = { camera: 0, lidar: 0, imu: 0 };
    this.sequences = { camera: 0, lidar: 0, imu: 0 };
    this.random = new DeterministicRandom("adp-transport");
    this.transport = [];
    this.clocks = {
      camera: new SensorClock({ sensor: "camera", offsetMs: 3, jitterMs: 0.7, seed: "adp" }),
      lidar: new SensorClock({ sensor: "lidar", offsetMs: -2, jitterMs: 0.7, seed: "adp" }),
      imu: new SensorClock({ sensor: "imu", offsetMs: 0, jitterMs: 0.35, seed: "adp" })
    };
    this.generators = {
      camera: new CameraPayloadGenerator(),
      lidar: new LidarPayloadGenerator(),
      imu: new ImuPayloadGenerator()
    };
    this.pools = {
      camera: new BufferPool({ name: "camera", slotCount: 48, slotBytes: CAMERA_PAYLOAD_BYTES }),
      lidar: new BufferPool({ name: "lidar", slotCount: 48, slotBytes: LIDAR_PAYLOAD_BYTES }),
      imu: new BufferPool({ name: "imu", slotCount: 256, slotBytes: IMU_PAYLOAD_BYTES })
    };
    this.queues = Object.fromEntries(Object.entries(SENSOR_CONFIGS).map(([sensor, config]) => [
      sensor,
      new BoundedByteQueue({ maxItems: sensor === "imu" ? 512 : 64, maxBytes: config.queueBytes, policy: "drop-oldest" })
    ]));
    this.writerCredit = 0;
    this.writerCursor = 0;
    this.chunkStore = new ChunkStore({ maxBytes: 256 * 1024 * 1024 });
    this.chunkWriter = new ChunkWriter({ store: this.chunkStore, targetBytes: 8 * 1024 * 1024 });
    this.reader = null;
    this.replay = {
      cursor: null,
      pending: null,
      index: 0,
      time: 0,
      speed: 1,
      baseLogTime: 0,
      duration: 0,
      total: 0
    };
    this.synchronizer = new ApproximateSynchronizer(55);
    this.stats = createStats();
    this.latest = { camera: null, lidar: null, imu: null };
    this.imuHistory = [];
    this.events = [];
    this.faults = { congestion: false, network: false, clock: false, corruption: false, imuStopUntil: 0 };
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
    const lease = this.pools[sensor].acquire();
    if (!lease) {
      this.stats.poolDropped += 1;
      if (sequence % config.rateHz === 0) this.log(`Buffer Pool 耗尽，跳过 ${sensor} #${sequence}`, "warn");
      return;
    }

    const clock = this.clocks[sensor].sample(idealTime);
    const generated = sensor === "imu"
      ? this.generators.imu.generate({ sensorTimeMs: clock.sensorTimeMs, target: lease.bytes })
      : this.generators[sensor].generate({ sequence, target: lease.bytes });
    const faultFlags = this.faults.clock && sensor === "lidar" ? FAULT_FLAGS.CLOCK_DRIFT : FAULT_FLAGS.NONE;
    const message = createFrameEnvelope({
      sensor,
      topic: config.topic,
      sequence,
      sensorTimeNs: clock.sensorTimeNs,
      publishTimeMs: this.simTime,
      descriptor: generated.descriptor,
      payload: generated.payload,
      faultFlags,
      bufferLease: lease
    });
    lease.markQueued();
    this.stats.published[sensor] += 1;
    this.stats.actualBytesInWindow += message.payload.byteLength;

    if (this.faults.network && this.random.next() < 0.03) {
      this.stats.ddsDropped += 1;
      lease.recycle();
      this.log(`DDS 丢弃 ${sensor} #${sequence}`, "warn");
      return;
    }

    const latency = this.random.between(2, 8) + (this.faults.network ? this.random.between(0, 16) : 0);
    if (this.faults.network) message.faultFlags |= FAULT_FLAGS.NETWORK_DELAY;
    this.transport.push({ deliverAt: this.simTime + latency, message });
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
    message.logTimeMs = this.simTime;
    message.logTime = this.simTime;
    message.enqueueTimeMs = this.simTime;
    message.enqueueTime = this.simTime;
    this.stats.received[message.sensor] += 1;
    this.latest[message.sensor] = message;
    this.synchronizer.feed(message);
    if (message.sensor === "imu") this.appendImuHistory(message);

    const result = this.queues[message.sensor].push(message);
    if (result.dropped) {
      this.stats.queueDropped += 1;
      result.dropped.bufferLease?.recycle();
      this.log(`Queue 丢弃 ${result.dropped.sensor} #${result.dropped.sequence}`, "warn");
    }
  }

  appendImuHistory(message) {
    const decoded = decodeImuPayload(message.payload);
    this.imuHistory.push({
      x: decoded.linearAcceleration.x,
      y: decoded.linearAcceleration.y,
      z: decoded.angularVelocity.z,
      time: message.sensorTime
    });
    if (this.imuHistory.length > 220) this.imuHistory.shift();
  }

  drainWriter(delta) {
    const mbps = this.faults.congestion ? 20 : 120;
    this.writerCredit += mbps * 1_000_000 * delta;
    const sensors = Object.keys(SENSOR_CONFIGS);
    let guard = 0;
    while (guard < 1000) {
      let wrote = false;
      for (let index = 0; index < sensors.length; index += 1) {
        const sensor = sensors[(this.writerCursor + index) % sensors.length];
        const queue = this.queues[sensor];
        const next = queue.peek();
        if (next && next.payload.byteLength <= this.writerCredit) {
          const message = queue.shift();
          message.bufferLease?.markWriting();
          this.writerCredit -= message.payload.byteLength;
          message.writeTimeMs = this.simTime;
          message.writeTime = this.simTime;
          this.maybeCorrupt(message);
          this.stats.written[sensor] += 1;
          this.stats.writeLatencies.push(message.writeTimeMs - message.publishTimeMs);
          if (this.stats.writeLatencies.length > 800) this.stats.writeLatencies.shift();
          if (this.recording) this.chunkWriter.append(message);
          message.bufferLease?.recycle();
          this.writerCursor = (this.writerCursor + index + 1) % sensors.length;
          wrote = true;
          break;
        }
      }
      if (!wrote) break;
      guard += 1;
    }
    this.writerCredit = Math.min(this.writerCredit, 12_000_000);
  }

  maybeCorrupt(message) {
    if (!this.faults.corruption || message.sensor !== "camera" || message.sequence % 30 !== 0) return;
    const index = (message.sequence * 7919) % message.payload.byteLength;
    message.payload[index] ^= 0xff;
    message.faultFlags |= FAULT_FLAGS.PAYLOAD_CORRUPTED;
    this.stats.corruptedInjected += 1;
    this.log(`已篡改 Camera #${message.sequence} 的 1 个字节`, "warn");
  }

  tickReplay(delta) {
    if (!this.replay.pending) return;
    this.replay.time += delta * 1000 * this.replay.speed;
    while (this.replay.pending) {
      const { envelope, integrity } = this.replay.pending;
      const offset = envelope.logTimeMs - this.replay.baseLogTime;
      if (offset > this.replay.time) break;
      envelope.integrity = integrity;
      this.latest[envelope.sensor] = envelope;
      this.stats.replayed[envelope.sensor] += 1;
      if (!integrity.ok) this.stats.crcFailures += 1;
      this.synchronizer.feed(envelope);
      if (envelope.sensor === "imu") this.appendImuHistory(envelope);
      this.replay.index += 1;
      this.replay.pending = this.replay.cursor.next();
    }
    if (!this.replay.pending) {
      this.running = false;
      this.log(`回放完成：CRC 失败 ${this.stats.crcFailures} 条`, this.stats.crcFailures ? "warn" : "ok");
    }
  }

  releaseLiveBuffers() {
    for (const packet of this.transport) packet.message.bufferLease?.recycle();
    this.transport.length = 0;
    for (const queue of Object.values(this.queues)) queue.clear((message) => message.bufferLease?.recycle());
  }

  startReplay() {
    this.chunkWriter.flush();
    this.reader = new ChunkReader(this.chunkStore);
    if (this.reader.messageCount < 3) {
      this.log("录制数据不足，至少等待几秒后再回放", "warn");
      return false;
    }
    this.mode = "replay";
    this.running = true;
    this.recording = false;
    this.releaseLiveBuffers();
    this.synchronizer.reset();
    this.imuHistory.length = 0;
    this.replay.cursor = this.reader.createCursor();
    this.replay.pending = this.replay.cursor.next();
    this.replay.baseLogTime = this.reader.firstLogTimeMs;
    this.replay.duration = this.reader.lastLogTimeMs - this.reader.firstLogTimeMs;
    this.replay.total = this.reader.messageCount;
    this.replay.index = 0;
    this.replay.time = 0;
    this.stats.replayed = { camera: 0, lidar: 0, imu: 0 };
    this.stats.crcFailures = 0;
    this.log(`开始从 ${this.chunkStore.chunks.length} 个 Chunk 流式回放 ${this.replay.total} 条消息`, "ok");
    return true;
  }

  resumeLive() {
    this.mode = "live";
    this.running = true;
    this.recording = true;
    this.replay.cursor = null;
    this.replay.pending = null;
    this.synchronizer.reset();
    this.log("切回实时采集并继续写入 Chunk", "ok");
  }

  togglePause() {
    this.running = !this.running;
    this.log(this.running ? "流水线继续运行" : "流水线已暂停", this.running ? "ok" : "info");
  }

  clearRecording() {
    if (this.mode === "replay") this.resumeLive();
    this.chunkWriter.clear();
    this.reader = null;
    this.stats.crcFailures = 0;
    this.stats.corruptedInjected = 0;
    this.log("已清空 Chunk Store 与消息索引", "info");
  }

  setReplaySpeed(speed) {
    this.replay.speed = Number(speed);
    this.log(`回放速度调整为 ${this.replay.speed}×`, "info");
  }

  seekReplay(ratio) {
    if (this.mode !== "replay" || !this.reader) return;
    const clamped = clamp(ratio, 0, 1);
    this.replay.time = this.replay.duration * clamped;
    const target = this.replay.baseLogTime + this.replay.time;
    this.replay.cursor = this.reader.createCursor(target);
    this.replay.pending = this.replay.cursor.next();
    this.replay.index = this.reader.countBefore(target);
    this.synchronizer.reset();
    this.imuHistory.length = 0;
    this.stats.crcFailures = 0;
    this.log(`索引跳转到 ${(this.replay.time / 1000).toFixed(1)}s`, "info");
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
    if (name === "clock") {
      this.clocks.lidar.setFault(this.faults.clock ? { offsetMs: 60, driftPpm: 20_000 } : {});
    }
    const labels = { congestion: "磁盘拥堵", network: "DDS 丢包", clock: "LiDAR 时钟漂移", corruption: "Payload 单字节篡改" };
    this.log(`${labels[name]} ${this.faults[name] ? "已开启" : "已关闭"}`, this.faults[name] ? "warn" : "ok");
    return this.faults[name];
  }

  updateMetrics() {
    const current = now();
    if (current - this.metrics.lastThroughputAt >= 1000) {
      const elapsed = (current - this.metrics.lastThroughputAt) / 1000;
      const bytes = this.stats.actualBytesInWindow - this.metrics.lastSnapshotBytes;
      this.metrics.throughputMBps = bytes / elapsed / 1_000_000;
      this.metrics.lastSnapshotBytes = this.stats.actualBytesInWindow;
      this.metrics.lastThroughputAt = current;
    }
  }

  recordingSummary() {
    const stored = this.chunkStore.summary();
    const pending = this.chunkWriter.pendingSummary();
    const firstLogTimeMs = stored.firstLogTimeMs ?? pending.firstLogTimeMs;
    const lastLogTimeMs = pending.lastLogTimeMs ?? stored.lastLogTimeMs;
    return {
      chunkCount: stored.chunkCount,
      messageCount: stored.messageCount + pending.messageCount,
      payloadBytes: stored.payloadBytes + pending.payloadBytes,
      storageBytes: stored.storageBytes + pending.payloadBytes,
      pendingBytes: pending.payloadBytes,
      firstLogTimeMs,
      lastLogTimeMs,
      duration: firstLogTimeMs === null || lastLogTimeMs === null ? 0 : Math.max(0, (lastLogTimeMs - firstLogTimeMs) / 1000),
      evictedChunks: stored.evictedChunks,
      evictedMessages: stored.evictedMessages
    };
  }

  log(text, type = "info") {
    this.events.unshift({ text, type, at: new Date().toLocaleTimeString("zh-CN", { hour12: false }) });
    if (this.events.length > 24) this.events.pop();
  }

  snapshot() {
    const queueBytes = Object.values(this.queues).reduce((sum, queue) => sum + queue.bytes, 0);
    const queueMaxBytes = Object.values(this.queues).reduce((sum, queue) => sum + queue.maxBytes, 0);
    const recording = this.recordingSummary();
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
      pools: Object.fromEntries(Object.entries(this.pools).map(([sensor, pool]) => [sensor, pool.snapshot()])),
      queueBytes,
      queueMaxBytes,
      queueRatio: queueMaxBytes ? queueBytes / queueMaxBytes : 0,
      recordedCount: recording.messageCount,
      recordedBytes: recording.payloadBytes,
      recordedDuration: recording.duration,
      storage: recording,
      stats: this.stats,
      throughputMBps: this.metrics.throughputMBps,
      writeP99: percentile(this.stats.writeLatencies, 99),
      sync: {
        latestGroup: this.synchronizer.latestGroup,
        rate: this.synchronizer.successRate,
        p99: this.synchronizer.p99Error,
        windowMs: this.synchronizer.windowMs
      },
      replay: {
        index: this.replay.index,
        time: this.replay.time,
        speed: this.replay.speed,
        baseLogTime: this.replay.baseLogTime,
        duration: this.replay.duration,
        total: this.replay.total
      },
      faults: { ...this.faults, imuStopActive: this.simTime < this.faults.imuStopUntil },
      events: this.events
    };
  }
}
