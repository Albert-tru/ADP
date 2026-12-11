#include "adp/common/sensor_clock.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace adp::common {
namespace {

std::uint32_t hash_seed(std::string_view text) noexcept {
  std::uint32_t value = 2'166'136'261U;
  for (const char character : text) {
    value ^= static_cast<std::uint8_t>(character);
    value *= 16'777'619U;
  }
  return value;
}

std::string compound_seed(std::string_view seed, SensorType sensor) {
  std::string output{seed};
  output.push_back(':');
  output.append(sensor_name(sensor));
  return output;
}

}  // namespace

DeterministicRandom::DeterministicRandom(std::uint32_t seed) noexcept
    : state_(seed == 0U ? 1U : seed) {}

DeterministicRandom::DeterministicRandom(std::string_view seed) noexcept
    : DeterministicRandom(hash_seed(seed)) {}

double DeterministicRandom::next() noexcept {
  auto value = state_;
  value ^= value << 13U;
  value ^= value >> 17U;
  value ^= value << 5U;
  state_ = value;
  return static_cast<double>(state_) /
         (static_cast<double>(std::numeric_limits<std::uint32_t>::max()) + 1.0);
}

double DeterministicRandom::between(double minimum, double maximum) noexcept {
  return minimum + next() * (maximum - minimum);
}

SensorClock::SensorClock(SensorType sensor, double offset_ms, double drift_ppm,
                         double jitter_ms, std::string_view seed)
    : sensor_(sensor),
      base_offset_ms_(offset_ms),
      base_drift_ppm_(drift_ppm),
      jitter_ms_(jitter_ms),
      random_(compound_seed(seed, sensor)) {}

void SensorClock::set_fault(double offset_ms, double drift_ppm) noexcept {
  fault_offset_ms_ = offset_ms;
  fault_drift_ppm_ = drift_ppm;
}

void SensorClock::clear_fault() noexcept {
  fault_offset_ms_ = 0.0;
  fault_drift_ppm_ = 0.0;
}

ClockSample SensorClock::sample(std::int64_t ideal_elapsed_ns) noexcept {
  const auto elapsed_ms = static_cast<double>(ideal_elapsed_ns) / 1'000'000.0;
  const auto offset_ms = base_offset_ms_ + fault_offset_ms_;
  const auto drift_ppm = base_drift_ppm_ + fault_drift_ppm_;
  const auto drift_ms = elapsed_ms * drift_ppm / 1'000'000.0;
  const auto jitter_ms = random_.between(-jitter_ms_, jitter_ms_);
  const auto sensor_time_ms = elapsed_ms + offset_ms + drift_ms + jitter_ms;
  return ClockSample{
      .sensor_time_ns = static_cast<std::int64_t>(std::llround(sensor_time_ms * 1'000'000.0)),
      .offset_ms = offset_ms,
      .drift_ppm = drift_ppm,
      .jitter_ms = jitter_ms,
  };
}

}  // namespace adp::common
