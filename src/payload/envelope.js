import { crc32 } from "./crc32.js";

export const SCHEMA_IDS = Object.freeze({
  camera: "adp.camera.rgb8.v1",
  lidar: "adp.lidar.xyzi.v1",
  imu: "adp.imu.f64.v1"
});

export const FAULT_FLAGS = Object.freeze({
  NONE: 0,
  CLOCK_DRIFT: 1 << 0,
  NETWORK_DELAY: 1 << 1,
  PAYLOAD_CORRUPTED: 1 << 2,
  SENSOR_RECOVERED: 1 << 3
});

export function createFrameEnvelope({
  sensor,
  topic,
  sequence,
  sensorTimeNs,
  publishTimeMs,
  descriptor,
  payload,
  faultFlags = FAULT_FLAGS.NONE,
  source = "live",
  bufferLease = null
}) {
  if (!SCHEMA_IDS[sensor]) throw new Error(`unsupported sensor: ${sensor}`);
  if (!(payload instanceof Uint8Array)) throw new TypeError("payload must be Uint8Array");
  const sensorTime = sensorTimeNs / 1_000_000;
  return {
    schemaId: SCHEMA_IDS[sensor],
    sensor,
    topic,
    sequence,
    sensorTimeNs,
    sensorTime,
    publishTimeMs,
    publishTime: publishTimeMs,
    logTimeMs: null,
    logTime: null,
    enqueueTimeMs: null,
    enqueueTime: null,
    writeTimeMs: null,
    writeTime: null,
    faultFlags,
    descriptor: Object.freeze({ ...descriptor }),
    payload,
    payloadBytes: payload.byteLength,
    crc32: crc32(payload),
    source,
    bufferLease
  };
}

export function envelopeMetadata(envelope) {
  return {
    schemaId: envelope.schemaId,
    sensor: envelope.sensor,
    topic: envelope.topic,
    sequence: envelope.sequence,
    sensorTimeNs: envelope.sensorTimeNs,
    publishTimeMs: envelope.publishTimeMs,
    logTimeMs: envelope.logTimeMs,
    writeTimeMs: envelope.writeTimeMs,
    faultFlags: envelope.faultFlags,
    descriptor: envelope.descriptor,
    payloadBytes: envelope.payload.byteLength,
    crc32: envelope.crc32
  };
}

export function verifyEnvelope(envelope) {
  const actual = crc32(envelope.payload);
  return { ok: actual === envelope.crc32, expected: envelope.crc32 >>> 0, actual };
}
