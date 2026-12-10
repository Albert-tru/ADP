import test from "node:test";
import assert from "node:assert/strict";
import {
  ApproximateSynchronizer,
  BoundedByteQueue,
  deterministicChecksum,
  mergeByTime,
  percentile
} from "../src/core.js";

const message = (sensor, sequence, sensorTime, payloadBytes = 10) => ({
  sensor,
  sequence,
  sensorTime,
  logTime: sensorTime,
  payloadBytes
});

test("BoundedByteQueue 按字节限制并丢弃最旧消息", () => {
  const queue = new BoundedByteQueue({ maxItems: 10, maxBytes: 25, policy: "drop-oldest" });
  queue.push(message("camera", 1, 0, 10));
  queue.push(message("camera", 2, 1, 10));
  const result = queue.push(message("camera", 3, 2, 10));

  assert.equal(result.accepted, true);
  assert.equal(result.dropped.sequence, 1);
  assert.equal(queue.length, 2);
  assert.equal(queue.bytes, 20);
  assert.equal(queue.dropped, 1);
});

test("BoundedByteQueue 的 drop-newest 保留已入队数据", () => {
  const queue = new BoundedByteQueue({ maxItems: 2, maxBytes: 100, policy: "drop-newest" });
  queue.push(message("imu", 1, 0, 10));
  queue.push(message("imu", 2, 1, 10));
  const result = queue.push(message("imu", 3, 2, 10));

  assert.equal(result.accepted, false);
  assert.equal(queue.items[0].sequence, 1);
  assert.equal(queue.items[1].sequence, 2);
});

test("ApproximateSynchronizer 在窗口内组合三类消息", () => {
  const sync = new ApproximateSynchronizer(20);
  sync.feed(message("camera", 10, 100));
  sync.feed(message("imu", 101, 94));
  const group = sync.feed(message("lidar", 20, 108));

  assert.ok(group);
  assert.equal(group.camera.sequence, 10);
  assert.equal(group.lidar.sequence, 20);
  assert.equal(group.imu.sequence, 101);
  assert.equal(group.spread, 14);
  assert.equal(sync.matched, 1);
});

test("ApproximateSynchronizer 不匹配窗口外数据", () => {
  const sync = new ApproximateSynchronizer(10);
  sync.feed(message("camera", 1, 100));
  sync.feed(message("lidar", 2, 140));
  const group = sync.feed(message("imu", 3, 141));

  assert.equal(group, null);
  sync.tryMatch(130);
  assert.equal(sync.expired, 1);
});

test("mergeByTime 使用时间、传感器名和 sequence 稳定排序", () => {
  const merged = mergeByTime([
    { sensor: "imu", sequence: 2, logTime: 10 },
    { sensor: "camera", sequence: 3, logTime: 10 },
    { sensor: "camera", sequence: 1, logTime: 5 }
  ]);

  assert.deepEqual(merged.map((item) => `${item.sensor}:${item.sequence}`), ["camera:1", "camera:3", "imu:2"]);
});

test("percentile 与 checksum 结果可重复", () => {
  assert.equal(percentile([1, 2, 3, 100], 99), 100);
  assert.equal(deterministicChecksum("camera", 42), deterministicChecksum("camera", 42));
  assert.notEqual(deterministicChecksum("camera", 42), deterministicChecksum("camera", 43));
});
