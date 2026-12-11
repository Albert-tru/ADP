import { DeterministicRandom } from "./sensor-clock.js";

export const LIDAR_POINT_COUNT = 12_000;
export const LIDAR_FIELDS = Object.freeze(["x", "y", "z", "intensity"]);
export const LIDAR_DESCRIPTOR = Object.freeze({
  pointCount: LIDAR_POINT_COUNT,
  pointStrideBytes: 16,
  fields: LIDAR_FIELDS,
  format: "float32-le"
});
export const LIDAR_PAYLOAD_BYTES = LIDAR_POINT_COUNT * LIDAR_DESCRIPTOR.pointStrideBytes;

export class LidarPayloadGenerator {
  constructor(seed = "adp-lidar") {
    this.random = new DeterministicRandom(seed);
    this.staticNoise = new Float32Array(LIDAR_POINT_COUNT * 2);
    for (let index = 0; index < LIDAR_POINT_COUNT; index += 1) {
      this.staticNoise[index * 2] = this.random.between(-0.08, 0.08);
      this.staticNoise[index * 2 + 1] = this.random.between(-0.04, 0.04);
    }
  }

  generate({ sequence, target }) {
    if (!(target instanceof Uint8Array) || target.byteLength < LIDAR_PAYLOAD_BYTES) {
      throw new RangeError(`lidar target needs ${LIDAR_PAYLOAD_BYTES} bytes`);
    }
    const payload = target.subarray(0, LIDAR_PAYLOAD_BYTES);
    const points = new Float32Array(payload.buffer, payload.byteOffset, LIDAR_POINT_COUNT * 4);
    const phase = sequence * 0.035;

    for (let index = 0; index < LIDAR_POINT_COUNT; index += 1) {
      const offset = index * 4;
      const category = index % 10;
      let x;
      let y;
      let z;
      let intensity;

      if (category < 4) {
        const row = Math.floor(index / 10);
        x = 2 + (row % 650) * 0.065;
        y = category < 2 ? -3.5 : 3.5;
        z = -1.5 + ((row * 17) % 12) * 0.025;
        intensity = 0.58;
      } else if (category < 7) {
        const angle = ((index * 47) % 3600) * Math.PI / 1800;
        const radius = 7 + ((index * 29) % 3300) / 100;
        x = Math.cos(angle) * radius;
        y = Math.sin(angle) * radius;
        z = -1.45 + ((index * 13) % 90) / 100;
        intensity = 0.22 + (index % 70) / 100;
      } else {
        const local = index % 900;
        x = 13 + (local % 30) * 0.08 + Math.sin(phase) * 0.7;
        y = -1.1 + (Math.floor(local / 30) % 20) * 0.11;
        z = -1.25 + Math.floor(local / 600) * 0.8 + (local % 7) * 0.06;
        intensity = 0.92;
      }

      points[offset] = x + this.staticNoise[index * 2];
      points[offset + 1] = y + this.staticNoise[index * 2 + 1];
      points[offset + 2] = z;
      points[offset + 3] = intensity;
    }
    return { payload, descriptor: LIDAR_DESCRIPTOR };
  }
}

export function lidarPayloadView(payload) {
  return new Float32Array(payload.buffer, payload.byteOffset, payload.byteLength / Float32Array.BYTES_PER_ELEMENT);
}
