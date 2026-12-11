import { DeterministicRandom } from "./sensor-clock.js";

export const IMU_FIELD_COUNT = 37;
export const IMU_PAYLOAD_BYTES = IMU_FIELD_COUNT * Float64Array.BYTES_PER_ELEMENT;
export const IMU_DESCRIPTOR = Object.freeze({
  fieldCount: IMU_FIELD_COUNT,
  scalarType: "float64-le",
  layout: "orientation[4],orientation_covariance[9],angular_velocity[3],angular_velocity_covariance[9],linear_acceleration[3],linear_acceleration_covariance[9]"
});

const ORIENTATION = 0;
const ORIENTATION_COVARIANCE = 4;
const ANGULAR_VELOCITY = 13;
const ANGULAR_VELOCITY_COVARIANCE = 16;
const LINEAR_ACCELERATION = 25;
const LINEAR_ACCELERATION_COVARIANCE = 28;

function writeDiagonal(values, offset, diagonal) {
  values.fill(0, offset, offset + 9);
  values[offset] = diagonal;
  values[offset + 4] = diagonal;
  values[offset + 8] = diagonal;
}

export class ImuPayloadGenerator {
  constructor(seed = "adp-imu") {
    this.random = new DeterministicRandom(seed);
    this.bias = { ax: 0.015, ay: -0.009, az: 0.022, gz: 0.0015 };
  }

  generate({ sensorTimeMs, target }) {
    if (!(target instanceof Uint8Array) || target.byteLength < IMU_PAYLOAD_BYTES) {
      throw new RangeError(`imu target needs ${IMU_PAYLOAD_BYTES} bytes`);
    }
    const payload = target.subarray(0, IMU_PAYLOAD_BYTES);
    const values = new Float64Array(payload.buffer, payload.byteOffset, IMU_FIELD_COUNT);
    const seconds = sensorTimeMs / 1000;
    const noise = () => this.random.between(-0.008, 0.008);
    this.bias.ax += this.random.between(-0.00002, 0.00002);
    this.bias.ay += this.random.between(-0.00002, 0.00002);
    this.bias.gz += this.random.between(-0.000002, 0.000002);

    const yaw = Math.sin(seconds * 0.22) * 0.12;
    values[ORIENTATION] = 0;
    values[ORIENTATION + 1] = 0;
    values[ORIENTATION + 2] = Math.sin(yaw / 2);
    values[ORIENTATION + 3] = Math.cos(yaw / 2);
    writeDiagonal(values, ORIENTATION_COVARIANCE, 0.0004);

    values[ANGULAR_VELOCITY] = Math.sin(seconds * 1.3) * 0.012 + noise();
    values[ANGULAR_VELOCITY + 1] = Math.cos(seconds * 1.1) * 0.01 + noise();
    values[ANGULAR_VELOCITY + 2] = Math.cos(seconds * 0.22) * 0.0264 + this.bias.gz + noise() * 0.2;
    writeDiagonal(values, ANGULAR_VELOCITY_COVARIANCE, 0.0001);

    values[LINEAR_ACCELERATION] = Math.sin(seconds * 2.1) * 0.7 + this.bias.ax + noise();
    values[LINEAR_ACCELERATION + 1] = Math.cos(seconds * 1.4) * 0.45 + this.bias.ay + noise();
    values[LINEAR_ACCELERATION + 2] = 9.80665 + Math.sin(seconds * 0.75) * 0.28 + this.bias.az + noise();
    writeDiagonal(values, LINEAR_ACCELERATION_COVARIANCE, 0.0025);
    return { payload, descriptor: IMU_DESCRIPTOR };
  }
}

export function decodeImuPayload(payload) {
  const values = new Float64Array(payload.buffer, payload.byteOffset, IMU_FIELD_COUNT);
  return {
    orientation: { x: values[0], y: values[1], z: values[2], w: values[3] },
    angularVelocity: { x: values[13], y: values[14], z: values[15] },
    linearAcceleration: { x: values[25], y: values[26], z: values[27] }
  };
}
