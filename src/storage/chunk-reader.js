import { verifyEnvelope } from "../payload/envelope.js";

function compareRefs(left, right) {
  return left.entry.logTimeMs - right.entry.logTimeMs
    || left.entry.sensor.localeCompare(right.entry.sensor)
    || left.entry.sequence - right.entry.sequence;
}

function lowerBound(refs, target) {
  let low = 0;
  let high = refs.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (refs[middle].entry.logTimeMs < target) low = middle + 1;
    else high = middle;
  }
  return low;
}

class MinHeap {
  constructor(compare) {
    this.items = [];
    this.compare = compare;
  }

  push(item) {
    this.items.push(item);
    let index = this.items.length - 1;
    while (index > 0) {
      const parent = (index - 1) >> 1;
      if (this.compare(this.items[parent], item) <= 0) break;
      this.items[index] = this.items[parent];
      index = parent;
    }
    this.items[index] = item;
  }

  pop() {
    if (!this.items.length) return null;
    const root = this.items[0];
    const tail = this.items.pop();
    if (this.items.length) {
      let index = 0;
      while (true) {
        let child = index * 2 + 1;
        if (child >= this.items.length) break;
        if (child + 1 < this.items.length && this.compare(this.items[child + 1], this.items[child]) < 0) child += 1;
        if (this.compare(tail, this.items[child]) <= 0) break;
        this.items[index] = this.items[child];
        index = child;
      }
      this.items[index] = tail;
    }
    return root;
  }

  get length() {
    return this.items.length;
  }
}

export class ChunkReader {
  constructor(store) {
    this.store = store;
    this.topicRefs = new Map();
    this.messageCount = 0;
    this.firstLogTimeMs = null;
    this.lastLogTimeMs = null;
    this.refreshIndex();
  }

  refreshIndex() {
    this.topicRefs.clear();
    this.messageCount = 0;
    this.firstLogTimeMs = null;
    this.lastLogTimeMs = null;
    for (const chunk of this.store.chunks) {
      chunk.entries.forEach((entry, entryIndex) => {
        if (!this.topicRefs.has(entry.sensor)) this.topicRefs.set(entry.sensor, []);
        this.topicRefs.get(entry.sensor).push({ chunkId: chunk.id, entryIndex, entry });
        this.messageCount += 1;
        if (this.firstLogTimeMs === null || entry.logTimeMs < this.firstLogTimeMs) this.firstLogTimeMs = entry.logTimeMs;
        if (this.lastLogTimeMs === null || entry.logTimeMs > this.lastLogTimeMs) this.lastLogTimeMs = entry.logTimeMs;
      });
    }
    for (const refs of this.topicRefs.values()) refs.sort(compareRefs);
  }

  readRef(ref) {
    const chunk = this.store.get(ref.chunkId);
    if (!chunk) return null;
    const entry = chunk.entries[ref.entryIndex];
    const payload = chunk.data.subarray(entry.offset, entry.offset + entry.length);
    const envelope = {
      ...entry,
      sensorTime: entry.sensorTimeNs / 1_000_000,
      publishTime: entry.publishTimeMs,
      logTime: entry.logTimeMs,
      writeTime: entry.writeTimeMs,
      payload,
      payloadBytes: payload.byteLength,
      source: "replay",
      bufferLease: null
    };
    return { envelope, integrity: verifyEnvelope(envelope) };
  }

  countBefore(logTimeMs) {
    let count = 0;
    for (const refs of this.topicRefs.values()) count += lowerBound(refs, logTimeMs);
    return count;
  }

  createCursor(startLogTimeMs = -Infinity) {
    return new ReplayCursor(this, startLogTimeMs);
  }
}

export class ReplayCursor {
  constructor(reader, startLogTimeMs) {
    this.reader = reader;
    this.positions = new Map();
    this.heap = new MinHeap((left, right) => compareRefs(left.ref, right.ref));
    for (const [sensor, refs] of reader.topicRefs) {
      const position = lowerBound(refs, startLogTimeMs);
      this.positions.set(sensor, position);
      if (position < refs.length) this.heap.push({ sensor, ref: refs[position] });
    }
  }

  next() {
    const node = this.heap.pop();
    if (!node) return null;
    const refs = this.reader.topicRefs.get(node.sensor);
    const nextPosition = this.positions.get(node.sensor) + 1;
    this.positions.set(node.sensor, nextPosition);
    if (nextPosition < refs.length) this.heap.push({ sensor: node.sensor, ref: refs[nextPosition] });
    return this.reader.readRef(node.ref);
  }

  get done() {
    return this.heap.length === 0;
  }
}
