export class BoundedByteRingBuffer {
  constructor({ maxItems, maxBytes, policy = "drop-oldest" }) {
    if (!Number.isInteger(maxItems) || maxItems <= 0) throw new RangeError("maxItems must be positive");
    this.maxItems = maxItems;
    this.maxBytes = maxBytes;
    this.policy = policy;
    this.slots = new Array(maxItems);
    this.head = 0;
    this.tail = 0;
    this.count = 0;
    this.bytes = 0;
    this.highWaterBytes = 0;
    this.dropped = 0;
  }

  sizeOf(item) {
    return item?.payload?.byteLength ?? item?.payloadBytes ?? 0;
  }

  push(item) {
    const size = this.sizeOf(item);
    if (size > this.maxBytes) {
      this.dropped += 1;
      return { accepted: false, dropped: item };
    }

    let dropped = null;
    while (this.count >= this.maxItems || this.bytes + size > this.maxBytes) {
      if (this.policy === "drop-newest") {
        this.dropped += 1;
        return { accepted: false, dropped: item };
      }
      dropped = this.shift();
      this.dropped += 1;
    }

    this.slots[this.tail] = item;
    this.tail = (this.tail + 1) % this.maxItems;
    this.count += 1;
    this.bytes += size;
    this.highWaterBytes = Math.max(this.highWaterBytes, this.bytes);
    return { accepted: true, dropped };
  }

  peek() {
    return this.count ? this.slots[this.head] : null;
  }

  shift() {
    if (!this.count) return null;
    const item = this.slots[this.head];
    this.slots[this.head] = undefined;
    this.head = (this.head + 1) % this.maxItems;
    this.count -= 1;
    this.bytes -= this.sizeOf(item);
    return item;
  }

  clear(onRemove) {
    let item;
    while ((item = this.shift())) onRemove?.(item);
  }

  toArray() {
    const output = [];
    for (let offset = 0; offset < this.count; offset += 1) {
      output.push(this.slots[(this.head + offset) % this.maxItems]);
    }
    return output;
  }

  get items() {
    return this.toArray();
  }

  get length() {
    return this.count;
  }

  get fillRatio() {
    return this.maxBytes ? this.bytes / this.maxBytes : 0;
  }
}
