#include "adp/simulator/payload_generator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <numbers>
#include <string>
#include <utility>

namespace adp::simulator {
namespace {

std::uint8_t to_byte(double value) noexcept {
  return static_cast<std::uint8_t>(std::clamp(value, 0.0, 255.0));
}

void set_rgb(std::vector<std::uint8_t>& bytes, std::size_t offset,
             std::uint8_t red, std::uint8_t green, std::uint8_t blue) {
  bytes[offset] = red;
  bytes[offset + 1U] = green;
  bytes[offset + 2U] = blue;
}

void fill_rect(std::vector<std::uint8_t>& bytes, int x0, int y0, int width,
               int height, const std::array<std::uint8_t, 3>& color) {
  const auto left = std::clamp(x0, 0, static_cast<int>(kCameraWidth));
  const auto top = std::clamp(y0, 0, static_cast<int>(kCameraHeight));
  const auto right =
      std::clamp(x0 + width, 0, static_cast<int>(kCameraWidth));
  const auto bottom =
      std::clamp(y0 + height, 0, static_cast<int>(kCameraHeight));
  for (int y = top; y < bottom; ++y) {
    for (int x = left; x < right; ++x) {
      const auto offset =
          (static_cast<std::size_t>(y) * kCameraWidth +
           static_cast<std::size_t>(x)) *
          kCameraChannels;
      set_rgb(bytes, offset, color[0], color[1], color[2]);
    }
  }
}

void write_float(std::vector<std::uint8_t>& bytes, std::size_t float_index,
                 float value) {
  std::memcpy(bytes.data() + float_index * sizeof(float), &value,
              sizeof(float));
}

void write_double(std::vector<std::uint8_t>& bytes, std::size_t double_index,
                  double value) {
  std::memcpy(bytes.data() + double_index * sizeof(double), &value,
              sizeof(double));
}

void write_covariance(std::array<double, kImuFieldCount>& values,
                      std::size_t offset, double diagonal) {
  std::fill(values.begin() + static_cast<std::ptrdiff_t>(offset),
            values.begin() + static_cast<std::ptrdiff_t>(offset + 9U), 0.0);
  values[offset] = diagonal;
  values[offset + 4U] = diagonal;
  values[offset + 8U] = diagonal;
}

}  // namespace

CameraPayloadGenerator::CameraPayloadGenerator()
    : base_frame_(kCameraPayloadBytes, 0U) {
  constexpr auto horizon = static_cast<int>(kCameraHeight * 47U / 100U);
  for (std::uint32_t y = 0; y < kCameraHeight; ++y) {
    const auto sky = static_cast<int>(y) < horizon;
    const auto sky_ratio = sky ? static_cast<double>(y) / horizon : 0.0;
    const auto road_ratio = sky
                                ? 0.0
                                : (static_cast<double>(y) - horizon) /
                                      (static_cast<double>(kCameraHeight) - horizon);
    const auto road_half =
        sky ? 0.0 : kCameraWidth * (0.13 + road_ratio * 0.47);
    for (std::uint32_t x = 0; x < kCameraWidth; ++x) {
      const auto offset =
          (static_cast<std::size_t>(y) * kCameraWidth + x) * kCameraChannels;
      if (sky) {
        set_rgb(base_frame_, offset, to_byte(170.0 + sky_ratio * 45.0),
                to_byte(210.0 + sky_ratio * 25.0),
                to_byte(232.0 + sky_ratio * 15.0));
      } else if (std::abs(static_cast<double>(x) - kCameraWidth / 2.0) <=
                 road_half) {
        const auto shade = to_byte(62.0 + road_ratio * 8.0);
        set_rgb(base_frame_, offset, shade, static_cast<std::uint8_t>(shade + 4U),
                static_cast<std::uint8_t>(shade + 7U));
      } else {
        const auto stripe = ((x >> 4U) + (y >> 3U)) & 3U;
        set_rgb(base_frame_, offset, static_cast<std::uint8_t>(45U + stripe * 6U),
                static_cast<std::uint8_t>(91U + stripe * 8U),
                static_cast<std::uint8_t>(54U + stripe * 5U));
      }
    }
  }
}

GeneratedPayload CameraPayloadGenerator::generate(
    std::uint64_t sequence) const {
  return generate(sequence, std::vector<std::uint8_t>{});
}

GeneratedPayload CameraPayloadGenerator::generate(
    std::uint64_t sequence, std::vector<std::uint8_t> reusable) const {
  reusable.resize(kCameraPayloadBytes);
  std::copy(base_frame_.begin(), base_frame_.end(), reusable.begin());
  auto& bytes = reusable;
  const auto phase = static_cast<double>(sequence) / 30.0;
  for (const double lane_x : {-0.115, 0.115}) {
    for (int stripe = 0; stripe < 7; ++stripe) {
      const auto progress =
          std::fmod(static_cast<double>(stripe) / 7.0 + phase * 0.55, 1.0);
      const auto y = static_cast<int>(kCameraHeight * (0.5 + progress * 0.48));
      const auto spread = progress * kCameraWidth * lane_x;
      fill_rect(bytes,
                static_cast<int>(kCameraWidth / 2.0 + spread - 3.0), y,
                static_cast<int>(6.0 + progress * 7.0),
                static_cast<int>(11.0 + progress * 24.0),
                {238U, 238U, 228U});
    }
  }

  const auto car_x = static_cast<int>(
      kCameraWidth * 0.51 + std::sin(phase * 0.8) * 22.0);
  const auto car_y = static_cast<int>(kCameraHeight * 0.60);
  fill_rect(bytes, car_x - 28, car_y, 56, 28, {230U, 76U, 43U});
  fill_rect(bytes, car_x - 18, car_y - 12, 36, 14, {38U, 50U, 59U});
  fill_rect(bytes, car_x - 14, car_y - 9, 28, 8, {196U, 231U, 244U});

  return GeneratedPayload{
      .descriptor = common::CameraDescriptor{},
      .bytes = std::move(reusable),
  };
}

LidarPayloadGenerator::LidarPayloadGenerator(std::string_view seed)
    : static_noise_(static_cast<std::size_t>(kLidarPointCount) * 2U, 0.0F) {
  common::DeterministicRandom random(seed);
  for (std::uint32_t index = 0; index < kLidarPointCount; ++index) {
    static_noise_[static_cast<std::size_t>(index) * 2U] =
        static_cast<float>(random.between(-0.08, 0.08));
    static_noise_[static_cast<std::size_t>(index) * 2U + 1U] =
        static_cast<float>(random.between(-0.04, 0.04));
  }
}

GeneratedPayload LidarPayloadGenerator::generate(std::uint64_t sequence) const {
  return generate(sequence, std::vector<std::uint8_t>{});
}

GeneratedPayload LidarPayloadGenerator::generate(
    std::uint64_t sequence, std::vector<std::uint8_t> reusable) const {
  reusable.resize(kLidarPayloadBytes);
  std::fill(reusable.begin(), reusable.end(), 0U);
  auto& bytes = reusable;
  const auto phase = static_cast<double>(sequence) * 0.035;
  for (std::uint32_t index = 0; index < kLidarPointCount; ++index) {
    const auto category = index % 10U;
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float intensity = 0.0F;
    if (category < 4U) {
      const auto row = index / 10U;
      x = 2.0F + static_cast<float>(row % 650U) * 0.065F;
      y = category < 2U ? -3.5F : 3.5F;
      z = -1.5F + static_cast<float>((row * 17U) % 12U) * 0.025F;
      intensity = 0.58F;
    } else if (category < 7U) {
      const auto angle = static_cast<double>((index * 47U) % 3600U) *
                         std::numbers::pi / 1800.0;
      const auto radius = 7.0 + static_cast<double>((index * 29U) % 3300U) / 100.0;
      x = static_cast<float>(std::cos(angle) * radius);
      y = static_cast<float>(std::sin(angle) * radius);
      z = -1.45F + static_cast<float>((index * 13U) % 90U) / 100.0F;
      intensity = 0.22F + static_cast<float>(index % 70U) / 100.0F;
    } else {
      const auto local = index % 900U;
      x = 13.0F + static_cast<float>(local % 30U) * 0.08F +
          static_cast<float>(std::sin(phase) * 0.7);
      y = -1.1F + static_cast<float>((local / 30U) % 20U) * 0.11F;
      z = -1.25F + static_cast<float>(local / 600U) * 0.8F +
          static_cast<float>(local % 7U) * 0.06F;
      intensity = 0.92F;
    }

    const auto point_offset = static_cast<std::size_t>(index) * 4U;
    x += static_noise_[static_cast<std::size_t>(index) * 2U];
    y += static_noise_[static_cast<std::size_t>(index) * 2U + 1U];
    write_float(bytes, point_offset, x);
    write_float(bytes, point_offset + 1U, y);
    write_float(bytes, point_offset + 2U, z);
    write_float(bytes, point_offset + 3U, intensity);
  }

  return GeneratedPayload{
      .descriptor = common::LidarDescriptor{},
      .bytes = std::move(reusable),
  };
}

ImuPayloadGenerator::ImuPayloadGenerator(std::string_view seed)
    : random_(seed) {}

GeneratedPayload ImuPayloadGenerator::generate(std::int64_t sensor_time_ns) {
  return generate(sensor_time_ns, std::vector<std::uint8_t>{});
}

GeneratedPayload ImuPayloadGenerator::generate(
    std::int64_t sensor_time_ns, std::vector<std::uint8_t> reusable) {
  constexpr std::size_t kOrientationCovariance = 4U;
  constexpr std::size_t kAngularVelocity = 13U;
  constexpr std::size_t kAngularVelocityCovariance = 16U;
  constexpr std::size_t kLinearAcceleration = 25U;
  constexpr std::size_t kLinearAccelerationCovariance = 28U;

  std::array<double, kImuFieldCount> values{};
  const auto seconds = static_cast<double>(sensor_time_ns) / 1'000'000'000.0;
  const auto noise = [this]() { return random_.between(-0.008, 0.008); };
  bias_ax_ += random_.between(-0.00002, 0.00002);
  bias_ay_ += random_.between(-0.00002, 0.00002);
  bias_gz_ += random_.between(-0.000002, 0.000002);

  const auto yaw = std::sin(seconds * 0.22) * 0.12;
  values[2] = std::sin(yaw / 2.0);
  values[3] = std::cos(yaw / 2.0);
  write_covariance(values, kOrientationCovariance, 0.0004);

  values[kAngularVelocity] = std::sin(seconds * 1.3) * 0.012 + noise();
  values[kAngularVelocity + 1U] = std::cos(seconds * 1.1) * 0.01 + noise();
  values[kAngularVelocity + 2U] =
      std::cos(seconds * 0.22) * 0.0264 + bias_gz_ + noise() * 0.2;
  write_covariance(values, kAngularVelocityCovariance, 0.0001);

  values[kLinearAcceleration] =
      std::sin(seconds * 2.1) * 0.7 + bias_ax_ + noise();
  values[kLinearAcceleration + 1U] =
      std::cos(seconds * 1.4) * 0.45 + bias_ay_ + noise();
  values[kLinearAcceleration + 2U] =
      9.80665 + std::sin(seconds * 0.75) * 0.28 + bias_az_ + noise();
  write_covariance(values, kLinearAccelerationCovariance, 0.0025);

  reusable.resize(kImuPayloadBytes);
  std::fill(reusable.begin(), reusable.end(), 0U);
  for (std::size_t index = 0; index < values.size(); ++index) {
    write_double(reusable, index, values[index]);
  }
  return GeneratedPayload{
      .descriptor = common::ImuDescriptor{},
      .bytes = std::move(reusable),
  };
}

common::FrameEnvelope make_envelope(
    common::SensorType sensor, std::uint64_t sequence,
    const common::ClockSample& clock, std::int64_t publish_monotonic_ns,
    GeneratedPayload generated, common::FaultFlag fault_flags) {
  common::FrameEnvelope envelope;
  envelope.sensor = sensor;
  envelope.sequence = sequence;
  envelope.sensor_time_ns = clock.sensor_time_ns;
  envelope.publish_monotonic_ns = publish_monotonic_ns;
  envelope.fault_flags = fault_flags;
  envelope.descriptor = std::move(generated.descriptor);
  envelope.payload = std::move(generated.bytes);

  switch (sensor) {
    case common::SensorType::Camera:
      envelope.schema_id = "adp.camera.rgb8.v1";
      envelope.topic = "/sensor/camera";
      break;
    case common::SensorType::Lidar:
      envelope.schema_id = "adp.lidar.xyzi.v1";
      envelope.topic = "/sensor/lidar";
      break;
    case common::SensorType::Imu:
      envelope.schema_id = "adp.imu.f64.v1";
      envelope.topic = "/sensor/imu";
      break;
  }
  envelope.seal();
  return envelope;
}

}  // namespace adp::simulator
