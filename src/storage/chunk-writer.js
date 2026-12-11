import { crc32 } from "../payload/crc32.js";
import { envelopeMetadata } from "../payload/envelope.js";

export class ChunkWriter {
  constructor({ store, targetBytes = 8 * 1024 * 1024 }) {
    this.store = store;
    this.targetBytes = targetBytes;
    this.nextChunkId = 1;
    this.totalMessages = 0;
    this.totalPayloadBytes = 0;
    this.resetPending();
  }

  resetPending() {
    this.buffer = new Uint8Array(this.targetBytes);
    this.offset = 0;
    this.entries = [];
  }

  append(envelope) {
    const payloadBytes = envelope.payload.byteLength;
    if (payloadBytes > this.buffer.byteLength) {
      this.flush();
      this.buffer = new Uint8Array(Math.max(this.targetBytes, payloadBytes));
    } else if (this.offset + payloadBytes > this.buffer.byteLength && this.entries.length) {
      this.flush();
    }

    const offset = this.offset;
    this.buffer.set(envelope.payload, offset);
    this.offset += payloadBytes;
    this.entries.push({
      ...envelopeMetadata(envelope),
      offset,
      length: payloadBytes
    });
    this.totalMessages += 1;
    this.totalPayloadBytes += payloadBytes;
    if (this.offset >= this.targetBytes) this.flush();
  }

  flush() {
    if (!this.entries.length) return null;
    const data = this.buffer;
    const byteLength = this.offset;
    const payloadView = data.subarray(0, byteLength);
    const chunk = Object.freeze({
      id: this.nextChunkId++,
      data,
      byteLength,
      payloadBytes: this.entries.reduce((sum, entry) => sum + entry.length, 0),
      crc32: crc32(payloadView),
      entries: Object.freeze(this.entries.map((entry) => Object.freeze(entry))),
      firstLogTimeMs: Math.min(...this.entries.map((entry) => entry.logTimeMs)),
      lastLogTimeMs: Math.max(...this.entries.map((entry) => entry.logTimeMs))
    });
    this.store.append(chunk);
    this.resetPending();
    return chunk;
  }

  pendingSummary() {
    return {
      messageCount: this.entries.length,
      payloadBytes: this.entries.reduce((sum, entry) => sum + entry.length, 0),
      firstLogTimeMs: this.entries.length ? this.entries[0].logTimeMs : null,
      lastLogTimeMs: this.entries.length ? this.entries.at(-1).logTimeMs : null
    };
  }

  clear() {
    this.store.clear();
    this.nextChunkId = 1;
    this.totalMessages = 0;
    this.totalPayloadBytes = 0;
    this.resetPending();
  }
}
