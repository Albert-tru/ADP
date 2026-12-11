import test from "node:test";
import assert from "node:assert/strict";
import { CameraPayloadGenerator, CAMERA_PAYLOAD_BYTES } from "../src/payload/camera-payload.js";
import { LidarPayloadGenerator, LIDAR_PAYLOAD_BYTES, lidarPayloadView } from "../src/payload/lidar-payload.js";
import { ImuPayloadGenerator, IMU_PAYLOAD_BYTES, decodeImuPayload } from "../src/payload/imu-payload.js";

test("Camera generator fills a 640x360 RGB payload", () => {
  const target = new Uint8Array(CAMERA_PAYLOAD_BYTES);
  const { payload, descriptor } = new CameraPayloadGenerator().generate({ sequence: 1, target });
  assert.equal(payload.byteLength, CAMERA_PAYLOAD_BYTES);
  assert.equal(descriptor.width, 640);
  assert.ok(payload.some((value) => value !== 0));
});

test("LiDAR generator writes interleaved XYZI float32 points", () => {
  const target = new Uint8Array(LIDAR_PAYLOAD_BYTES);
  const { payload, descriptor } = new LidarPayloadGenerator().generate({ sequence: 1, target });
  const view = lidarPayloadView(payload);
  assert.equal(payload.byteLength, LIDAR_PAYLOAD_BYTES);
  assert.equal(view.length, descriptor.pointCount * 4);
  assert.ok(Number.isFinite(view[0]));
  assert.ok(view[3] >= 0 && view[3] <= 1);
});

test("IMU generator writes 37 float64 values with motion and covariance", () => {
  const target = new Uint8Array(IMU_PAYLOAD_BYTES);
  const { payload, descriptor } = new ImuPayloadGenerator().generate({ sensorTimeMs: 2500, target });
  const decoded = decodeImuPayload(payload);
  assert.equal(payload.byteLength, IMU_PAYLOAD_BYTES);
  assert.equal(descriptor.fieldCount, 37);
  assert.ok(decoded.linearAcceleration.z > 9);
  assert.ok(Number.isFinite(decoded.angularVelocity.z));
});
