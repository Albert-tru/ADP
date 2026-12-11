#pragma once

#include "adp/common/crc32.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace adp::common {

enum class SensorType : std::uint8_t {
  Camera,
  Lidar,
  Imu,
};

enum class FaultFlag : std::uint32_t {
  None = 0,
  ClockDrift = 1U << 0U,
  NetworkDelay = 1U << 1U,
  PayloadCorrupted = 1U << 2U,
  SensorRecovered = 1U << 3U,
};

constexpr FaultFlag operator|(FaultFlag left, FaultFlag right) noexcept {
  return static_cast<FaultFlag>(static_cast<std::uint32_t>(left) |
                                static_cast<std::uint32_t>(right));
}

constexpr FaultFlag& operator|=(FaultFlag& left, FaultFlag right) noexcept {
  left = left | right;
  return left;
}

constexpr bool has_fault(FaultFlag value, FaultFlag flag) noexcept {
  return (static_cast<std::uint32_t>(value) &
          static_cast<std::uint32_t>(flag)) != 0U;
}

struct CameraDescriptor {
  std::uint32_t width{640};
  std::uint32_t height{360};
  std::uint32_t step{640U * 3U};
  std::string encoding{"rgb8"};
};

struct LidarDescriptor {
  std::uint32_t point_count{12'000};
  std::uint32_t point_stride_bytes{16};
  std::string fields{"x,y,z,intensity"};
};

struct ImuDescriptor {
  std::uint32_t field_count{37};
  std::string scalar_type{"float64-le"};
};

using PayloadDescriptor =
    std::variant<CameraDescriptor, LidarDescriptor, ImuDescriptor>;

struct FrameEnvelope {
  std::string schema_id;
  SensorType sensor{SensorType::Camera};
  std::string topic;
  std::uint64_t sequence{0};
  std::int64_t sensor_time_ns{0};
  std::int64_t publish_monotonic_ns{0};
  std::int64_t log_time_ns{0};
  std::int64_t write_time_ns{0};
  FaultFlag fault_flags{FaultFlag::None};
  PayloadDescriptor descriptor{CameraDescriptor{}};
  std::vector<std::uint8_t> payload;
  std::uint32_t payload_crc32{0};

  [[nodiscard]] std::size_t payload_bytes() const noexcept {
    return payload.size();
  }

  void seal() noexcept { payload_crc32 = crc32(payload); }

  [[nodiscard]] bool payload_integrity_ok() const noexcept {
    return payload_crc32 == crc32(payload);
  }
};

[[nodiscard]] inline std::string_view sensor_name(SensorType sensor) noexcept {
  switch (sensor) {
    case SensorType::Camera:
      return "camera";
    case SensorType::Lidar:
      return "lidar";
    case SensorType::Imu:
      return "imu";
  }
  return "unknown";
}

}  // namespace adp::common
