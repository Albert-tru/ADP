#pragma once

#include "adp/common/frame_envelope.hpp"

#include <cstdint>
#include <string_view>

namespace adp::common {

class DeterministicRandom {
 public:
  explicit DeterministicRandom(std::uint32_t seed) noexcept;
  explicit DeterministicRandom(std::string_view seed) noexcept;

  [[nodiscard]] double next() noexcept;
  [[nodiscard]] double between(double minimum, double maximum) noexcept;

 private:
  std::uint32_t state_;
};

struct ClockSample {
  std::int64_t sensor_time_ns{0};
  double offset_ms{0.0};
  double drift_ppm{0.0};
  double jitter_ms{0.0};
};

class SensorClock {
 public:
  SensorClock(SensorType sensor, double offset_ms, double drift_ppm,
              double jitter_ms, std::string_view seed);

  void set_fault(double offset_ms, double drift_ppm) noexcept;
  void clear_fault() noexcept;

  [[nodiscard]] ClockSample sample(std::int64_t ideal_elapsed_ns) noexcept;

 private:
  SensorType sensor_;
  double base_offset_ms_;
  double base_drift_ppm_;
  double jitter_ms_;
  double fault_offset_ms_{0.0};
  double fault_drift_ppm_{0.0};
  DeterministicRandom random_;
};

}  // namespace adp::common
