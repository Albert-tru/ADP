import test from "node:test";
import assert from "node:assert/strict";
import { crc32 } from "../src/payload/crc32.js";
import { createFrameEnvelope, verifyEnvelope } from "../src/payload/envelope.js";
import { SensorClock } from "../src/payload/sensor-clock.js";

test("CRC32 detects a one-byte payload mutation", () => {
  const payload = new Uint8Array([1, 2, 3, 4]);
  const before = crc32(payload);
  payload[2] ^= 0xff;
  assert.notEqual(crc32(payload), before);
});

test("FrameEnvelope uses the real payload byte length and CRC", () => {
  const envelope = createFrameEnvelope({
    sensor: "camera",
    topic: "/sensor/camera",
    sequence: 7,
    sensorTimeNs: 1_250_000,
    publishTimeMs: 1.25,
    descriptor: { width: 2, height: 2, encoding: "rgb8" },
    payload: new Uint8Array(12)
  });
  assert.equal(envelope.payloadBytes, 12);
  assert.equal(envelope.sensorTime, 1.25);
  assert.equal(verifyEnvelope(envelope).ok, true);
});

test("SensorClock models offset, accumulated drift and deterministic jitter", () => {
  const first = new SensorClock({ sensor: "lidar", offsetMs: -2, jitterMs: 0, seed: "fixed" });
  first.setFault({ offsetMs: 60, driftPpm: 20_000 });
  const sample = first.sample(10_000);
  assert.equal(sample.sensorTimeMs, 10_258);
  assert.equal(sample.driftPpm, 20_000);

  const a = new SensorClock({ sensor: "imu", jitterMs: 0.7, seed: "fixed" });
  const b = new SensorClock({ sensor: "imu", jitterMs: 0.7, seed: "fixed" });
  assert.equal(a.sample(10).sensorTimeNs, b.sample(10).sensorTimeNs);
});
