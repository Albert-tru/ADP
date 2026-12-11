import test from "node:test";
import assert from "node:assert/strict";
import { ADPEngine } from "../src/engine.js";

test("real payload flows through pool, ring, chunks, indexed replay and CRC validation", () => {
  const engine = new ADPEngine();
  engine.toggleFault("corruption");
  for (let tick = 0; tick < 180; tick += 1) engine.tickLive(1 / 60);

  const live = engine.snapshot();
  assert.ok(live.recordedCount > 400);
  assert.ok(live.recordedBytes > 60_000_000);
  assert.equal(live.stats.poolDropped, 0);
  assert.equal(engine.startReplay(), true);

  for (let tick = 0; tick < 400 && engine.replay.pending; tick += 1) engine.tickReplay(1 / 60);
  const replay = engine.snapshot();
  assert.equal(replay.replay.index, replay.replay.total);
  assert.ok(replay.storage.chunkCount >= 8);
  assert.ok(replay.stats.crcFailures >= 1);
});
