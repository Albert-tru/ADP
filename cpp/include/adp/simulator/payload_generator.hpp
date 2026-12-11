#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/common/sensor_clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace adp::simulator {

inline constexpr std::uint32_t kCameraWidth = 640;
inline constexpr std::uint32_t kCameraHeight = 360;
inline constexpr std::uint32_t kCameraChannels = 3;
inline constexpr std::size_t kCameraPayloadBytes =
    static_cast<std::size_t>(kCameraWidth) * kCameraHeight * kCameraChannels;
inline constexpr std::uint32_t kLidarPointCount = 12'000;
inline constexpr std::size_t kLidarPayloadBytes =
    static_cast<std::size_t>(kLidarPointCount) * 4U * sizeof(float);
inline constexpr std::uint32_t kImuFieldCount = 37;
inline constexpr std::size_t kImuPayloadBytes =
    static_cast<std::size_t>(kImuFieldCount) * sizeof(double);

struct GeneratedPayload {
  common::PayloadDescriptor descriptor;
  std::vector<std::uint8_t> bytes;
};

class CameraPayloadGenerator {
 public:
  CameraPayloadGenerator();
  [[nodiscard]] GeneratedPayload generate(std::uint64_t sequence) const;
  [[nodiscard]] GeneratedPayload generate(
      std::uint64_t sequence, std::vector<std::uint8_t> reusable) const;

 private:
  std::vector<std::uint8_t> base_frame_;
};

class LidarPayloadGenerator {
 public:
  explicit LidarPayloadGenerator(std::string_view seed = "adp-lidar");
  [[nodiscard]] GeneratedPayload generate(std::uint64_t sequence) const;
  [[nodiscard]] GeneratedPayload generate(
      std::uint64_t sequence, std::vector<std::uint8_t> reusable) const;

 private:
  std::vector<float> static_noise_;
};

class ImuPayloadGenerator {
 public:
  explicit ImuPayloadGenerator(std::string_view seed = "adp-imu");
  [[nodiscard]] GeneratedPayload generate(std::int64_t sensor_time_ns);
  [[nodiscard]] GeneratedPayload generate(
      std::int64_t sensor_time_ns, std::vector<std::uint8_t> reusable);

 private:
  common::DeterministicRandom random_;
  double bias_ax_{0.015};
  double bias_ay_{-0.009};
  double bias_az_{0.022};
  double bias_gz_{0.0015};
};

[[nodiscard]] common::FrameEnvelope make_envelope(
    common::SensorType sensor, std::uint64_t sequence,
    const common::ClockSample& clock, std::int64_t publish_monotonic_ns,
    GeneratedPayload generated,
    common::FaultFlag fault_flags = common::FaultFlag::None);

}  // namespace adp::simulator
