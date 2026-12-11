export const CAMERA_DESCRIPTOR = Object.freeze({
  width: 640,
  height: 360,
  encoding: "rgb8",
  step: 640 * 3,
  channels: 3
});

export const CAMERA_PAYLOAD_BYTES = CAMERA_DESCRIPTOR.width * CAMERA_DESCRIPTOR.height * CAMERA_DESCRIPTOR.channels;

function setRgb(bytes, offset, red, green, blue) {
  bytes[offset] = red;
  bytes[offset + 1] = green;
  bytes[offset + 2] = blue;
}

function createBaseFrame() {
  const { width, height } = CAMERA_DESCRIPTOR;
  const bytes = new Uint8Array(CAMERA_PAYLOAD_BYTES);
  const horizon = Math.floor(height * 0.47);
  for (let y = 0; y < height; y += 1) {
    const sky = y < horizon;
    const skyRatio = sky ? y / horizon : 0;
    const roadRatio = sky ? 0 : (y - horizon) / (height - horizon);
    const roadHalf = sky ? 0 : width * (0.13 + roadRatio * 0.47);
    for (let x = 0; x < width; x += 1) {
      const offset = (y * width + x) * 3;
      if (sky) {
        setRgb(bytes, offset, 170 + skyRatio * 45, 210 + skyRatio * 25, 232 + skyRatio * 15);
      } else if (Math.abs(x - width / 2) <= roadHalf) {
        const shade = 62 + roadRatio * 8;
        setRgb(bytes, offset, shade, shade + 4, shade + 7);
      } else {
        const stripe = ((x >> 4) + (y >> 3)) & 3;
        setRgb(bytes, offset, 45 + stripe * 6, 91 + stripe * 8, 54 + stripe * 5);
      }
    }
  }
  return bytes;
}

function fillRect(bytes, width, height, x0, y0, rectWidth, rectHeight, rgb) {
  const left = Math.max(0, Math.floor(x0));
  const top = Math.max(0, Math.floor(y0));
  const right = Math.min(width, Math.ceil(x0 + rectWidth));
  const bottom = Math.min(height, Math.ceil(y0 + rectHeight));
  for (let y = top; y < bottom; y += 1) {
    for (let x = left; x < right; x += 1) {
      setRgb(bytes, (y * width + x) * 3, rgb[0], rgb[1], rgb[2]);
    }
  }
}

export class CameraPayloadGenerator {
  constructor() {
    this.baseFrame = createBaseFrame();
  }

  generate({ sequence, target }) {
    if (!(target instanceof Uint8Array) || target.byteLength < CAMERA_PAYLOAD_BYTES) {
      throw new RangeError(`camera target needs ${CAMERA_PAYLOAD_BYTES} bytes`);
    }
    const payload = target.subarray(0, CAMERA_PAYLOAD_BYTES);
    payload.set(this.baseFrame);
    const { width, height } = CAMERA_DESCRIPTOR;
    const phase = sequence / 30;

    for (const laneX of [-0.115, 0.115]) {
      for (let stripe = 0; stripe < 7; stripe += 1) {
        const progress = ((stripe / 7 + phase * 0.55) % 1);
        const y = height * (0.5 + progress * 0.48);
        const spread = progress * width * laneX;
        fillRect(payload, width, height, width / 2 + spread - 3, y, 6 + progress * 7, 11 + progress * 24, [238, 238, 228]);
      }
    }

    const carX = width * 0.51 + Math.sin(phase * 0.8) * 22;
    const carY = height * 0.60;
    fillRect(payload, width, height, carX - 28, carY, 56, 28, [230, 76, 43]);
    fillRect(payload, width, height, carX - 18, carY - 12, 36, 14, [38, 50, 59]);
    fillRect(payload, width, height, carX - 14, carY - 9, 28, 8, [196, 231, 244]);
    return { payload, descriptor: CAMERA_DESCRIPTOR };
  }
}

export function cameraPayloadToImageData(payload, descriptor = CAMERA_DESCRIPTOR) {
  const rgba = new Uint8ClampedArray(descriptor.width * descriptor.height * 4);
  for (let source = 0, target = 0; source < payload.byteLength; source += 3, target += 4) {
    rgba[target] = payload[source];
    rgba[target + 1] = payload[source + 1];
    rgba[target + 2] = payload[source + 2];
    rgba[target + 3] = 255;
  }
  return new ImageData(rgba, descriptor.width, descriptor.height);
}
