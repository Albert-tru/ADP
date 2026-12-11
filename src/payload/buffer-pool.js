export const BUFFER_STATES = Object.freeze({
  FREE: "FREE",
  GENERATING: "GENERATING",
  QUEUED: "QUEUED",
  WRITING: "WRITING",
  RECYCLED: "RECYCLED"
});

const TRANSITIONS = Object.freeze({
  FREE: new Set([BUFFER_STATES.GENERATING]),
  GENERATING: new Set([BUFFER_STATES.QUEUED, BUFFER_STATES.RECYCLED]),
  QUEUED: new Set([BUFFER_STATES.WRITING, BUFFER_STATES.RECYCLED]),
  WRITING: new Set([BUFFER_STATES.RECYCLED]),
  RECYCLED: new Set([BUFFER_STATES.FREE])
});

class BufferLease {
  constructor(pool, slot) {
    this.pool = pool;
    this.slot = slot;
    this.id = `${pool.name}:${slot.index}`;
    this.bytes = slot.bytes;
  }

  transition(nextState) {
    const current = this.slot.state;
    if (!TRANSITIONS[current]?.has(nextState)) {
      throw new Error(`invalid buffer transition ${current} -> ${nextState} for ${this.id}`);
    }
    this.slot.state = nextState;
    this.pool.transitions[nextState] += 1;
    return this;
  }

  markQueued() {
    return this.transition(BUFFER_STATES.QUEUED);
  }

  markWriting() {
    return this.transition(BUFFER_STATES.WRITING);
  }

  recycle() {
    if (this.slot.state === BUFFER_STATES.FREE) return;
    if (this.slot.state !== BUFFER_STATES.RECYCLED) this.transition(BUFFER_STATES.RECYCLED);
    this.transition(BUFFER_STATES.FREE);
    this.pool.inUse -= 1;
  }

  get state() {
    return this.slot.state;
  }
}

export class BufferPool {
  constructor({ name, slotCount, slotBytes }) {
    if (!Number.isInteger(slotCount) || slotCount <= 0) throw new RangeError("slotCount must be positive");
    if (!Number.isInteger(slotBytes) || slotBytes <= 0) throw new RangeError("slotBytes must be positive");
    this.name = name;
    this.slotBytes = slotBytes;
    this.slots = Array.from({ length: slotCount }, (_, index) => ({
      index,
      state: BUFFER_STATES.FREE,
      bytes: new Uint8Array(slotBytes)
    }));
    this.cursor = 0;
    this.inUse = 0;
    this.highWater = 0;
    this.exhausted = 0;
    this.transitions = Object.fromEntries(Object.values(BUFFER_STATES).map((state) => [state, 0]));
  }

  acquire() {
    for (let checked = 0; checked < this.slots.length; checked += 1) {
      const index = (this.cursor + checked) % this.slots.length;
      const slot = this.slots[index];
      if (slot.state === BUFFER_STATES.FREE) {
        this.cursor = (index + 1) % this.slots.length;
        slot.state = BUFFER_STATES.GENERATING;
        this.transitions[BUFFER_STATES.GENERATING] += 1;
        this.inUse += 1;
        this.highWater = Math.max(this.highWater, this.inUse);
        return new BufferLease(this, slot);
      }
    }
    this.exhausted += 1;
    return null;
  }

  reset() {
    for (const slot of this.slots) slot.state = BUFFER_STATES.FREE;
    this.cursor = 0;
    this.inUse = 0;
  }

  snapshot() {
    const states = Object.fromEntries(Object.values(BUFFER_STATES).map((state) => [state, 0]));
    for (const slot of this.slots) states[slot.state] += 1;
    return {
      name: this.name,
      slotCount: this.slots.length,
      slotBytes: this.slotBytes,
      inUse: this.inUse,
      highWater: this.highWater,
      exhausted: this.exhausted,
      states
    };
  }
}
