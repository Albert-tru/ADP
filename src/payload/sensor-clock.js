function hashSeed(text) {
  let value = 2166136261;
  for (let index = 0; index < text.length; index += 1) {
    value ^= text.charCodeAt(index);
    value = Math.imul(value, 16777619);
  }
  return value >>> 0;
}

export class DeterministicRandom {
  constructor(seed = 1) {
    this.state = (typeof seed === "string" ? hashSeed(seed) : seed) >>> 0 || 1;
  }

  next() {
    let value = this.state;
    value ^= value << 13;
    value ^= value >>> 17;
    value ^= value << 5;
    this.state = value >>> 0;
    return this.state / 0x1_0000_0000;
  }

  between(min, max) {
    return min + this.next() * (max - min);
  }
}

export class SensorClock {
  constructor({ sensor, offsetMs = 0, driftPpm = 0, jitterMs = 0, seed = "adp" }) {
    this.sensor = sensor;
    this.baseOffsetMs = offsetMs;
    this.baseDriftPpm = driftPpm;
    this.jitterMs = jitterMs;
    this.faultOffsetMs = 0;
    this.faultDriftPpm = 0;
    this.random = new DeterministicRandom(`${seed}:${sensor}`);
  }

  setFault({ offsetMs = 0, driftPpm = 0 } = {}) {
    this.faultOffsetMs = offsetMs;
    this.faultDriftPpm = driftPpm;
  }

  sample(idealElapsedMs) {
    const offsetMs = this.baseOffsetMs + this.faultOffsetMs;
    const driftPpm = this.baseDriftPpm + this.faultDriftPpm;
    const driftMs = idealElapsedMs * driftPpm / 1_000_000;
    const jitterMs = this.random.between(-this.jitterMs, this.jitterMs);
    const sensorTimeMs = idealElapsedMs + offsetMs + driftMs + jitterMs;
    return {
      sensorTimeMs,
      sensorTimeNs: Math.round(sensorTimeMs * 1_000_000),
      offsetMs,
      driftPpm,
      jitterMs
    };
  }
}
