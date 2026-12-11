import test from "node:test";
import assert from "node:assert/strict";
import { createFrameEnvelope } from "../src/payload/envelope.js";
import { ChunkStore } from "../src/storage/chunk-store.js";
import { ChunkWriter } from "../src/storage/chunk-writer.js";
import { ChunkReader } from "../src/storage/chunk-reader.js";

function envelope(sensor, sequence, logTimeMs, payloadValue = sequence) {
  const item = createFrameEnvelope({
    sensor,
    topic: `/sensor/${sensor}`,
    sequence,
    sensorTimeNs: logTimeMs * 1_000_000,
    publishTimeMs: logTimeMs - 1,
    descriptor: { test: true },
    payload: new Uint8Array(6).fill(payloadValue)
  });
  item.logTimeMs = logTimeMs;
  item.logTime = logTimeMs;
  item.writeTimeMs = logTimeMs + 1;
  item.writeTime = logTimeMs + 1;
  return item;
}

test("ChunkWriter packs real bytes and creates message offsets", () => {
  const store = new ChunkStore({ maxBytes: 1024 });
  const writer = new ChunkWriter({ store, targetBytes: 12 });
  writer.append(envelope("camera", 1, 10));
  writer.append(envelope("imu", 2, 11));
  writer.flush();
  assert.equal(store.chunks.length, 1);
  assert.equal(store.chunks[0].entries.length, 2);
  assert.deepEqual(store.chunks[0].entries.map((entry) => entry.offset), [0, 6]);
});

test("ChunkReader performs indexed K-way merge and CRC validation", () => {
  const store = new ChunkStore({ maxBytes: 1024 });
  const writer = new ChunkWriter({ store, targetBytes: 12 });
  writer.append(envelope("imu", 2, 20));
  writer.append(envelope("camera", 1, 10));
  writer.append(envelope("lidar", 3, 15));
  writer.flush();
  const reader = new ChunkReader(store);
  const cursor = reader.createCursor();
  const output = [];
  while (!cursor.done) output.push(cursor.next());
  assert.deepEqual(output.map((item) => item.envelope.logTimeMs), [10, 15, 20]);
  assert.ok(output.every((item) => item.integrity.ok));
});

test("ChunkReader detects corruption and seek starts from indexed target", () => {
  const store = new ChunkStore({ maxBytes: 1024 });
  const writer = new ChunkWriter({ store, targetBytes: 32 });
  writer.append(envelope("camera", 1, 10));
  writer.append(envelope("camera", 2, 30));
  writer.flush();
  store.chunks[0].data[0] ^= 0xff;
  const reader = new ChunkReader(store);
  assert.equal(reader.createCursor().next().integrity.ok, false);
  assert.equal(reader.createCursor(20).next().envelope.sequence, 2);
});
