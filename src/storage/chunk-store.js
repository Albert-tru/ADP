export class ChunkStore {
  constructor({ maxBytes = 256 * 1024 * 1024 } = {}) {
    this.maxBytes = maxBytes;
    this.chunks = [];
    this.byId = new Map();
    this.totalBytes = 0;
    this.evictedChunks = 0;
    this.evictedMessages = 0;
  }

  append(chunk) {
    this.chunks.push(chunk);
    this.byId.set(chunk.id, chunk);
    this.totalBytes += chunk.byteLength;
    const evicted = [];
    while (this.totalBytes > this.maxBytes && this.chunks.length > 1) {
      const removed = this.chunks.shift();
      this.byId.delete(removed.id);
      this.totalBytes -= removed.byteLength;
      this.evictedChunks += 1;
      this.evictedMessages += removed.entries.length;
      evicted.push(removed);
    }
    return evicted;
  }

  get(chunkId) {
    return this.byId.get(chunkId) || null;
  }

  clear() {
    this.chunks.length = 0;
    this.byId.clear();
    this.totalBytes = 0;
  }

  summary() {
    let messageCount = 0;
    let payloadBytes = 0;
    let firstLogTimeMs = null;
    let lastLogTimeMs = null;
    for (const chunk of this.chunks) {
      messageCount += chunk.entries.length;
      payloadBytes += chunk.payloadBytes;
      if (firstLogTimeMs === null || chunk.firstLogTimeMs < firstLogTimeMs) firstLogTimeMs = chunk.firstLogTimeMs;
      if (lastLogTimeMs === null || chunk.lastLogTimeMs > lastLogTimeMs) lastLogTimeMs = chunk.lastLogTimeMs;
    }
    return {
      chunkCount: this.chunks.length,
      messageCount,
      payloadBytes,
      storageBytes: this.totalBytes,
      firstLogTimeMs,
      lastLogTimeMs,
      evictedChunks: this.evictedChunks,
      evictedMessages: this.evictedMessages
    };
  }
}
