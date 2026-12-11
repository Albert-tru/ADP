import test from "node:test";
import assert from "node:assert/strict";
import { BufferPool, BUFFER_STATES } from "../src/payload/buffer-pool.js";
import { BoundedByteRingBuffer } from "../src/ring-buffer.js";

test("BufferPool enforces the GENERATING -> QUEUED -> WRITING -> RECYCLED lifecycle", () => {
  const pool = new BufferPool({ name: "camera", slotCount: 1, slotBytes: 16 });
  const lease = pool.acquire();
  assert.equal(lease.state, BUFFER_STATES.GENERATING);
  lease.markQueued().markWriting().recycle();
  assert.equal(pool.snapshot().states.FREE, 1);
  assert.equal(pool.inUse, 0);
});

test("BufferPool reports exhaustion instead of allocating unbounded memory", () => {
  const pool = new BufferPool({ name: "imu", slotCount: 1, slotBytes: 8 });
  assert.ok(pool.acquire());
  assert.equal(pool.acquire(), null);
  assert.equal(pool.exhausted, 1);
});

test("BoundedByteRingBuffer wraps in fixed slots and accounts real payload bytes", () => {
  const ring = new BoundedByteRingBuffer({ maxItems: 3, maxBytes: 8, policy: "drop-oldest" });
  ring.push({ id: 1, payload: new Uint8Array(4) });
  ring.push({ id: 2, payload: new Uint8Array(4) });
  const result = ring.push({ id: 3, payload: new Uint8Array(4) });
  assert.equal(result.dropped.id, 1);
  assert.deepEqual(ring.toArray().map((item) => item.id), [2, 3]);
  assert.equal(ring.bytes, 8);
});
