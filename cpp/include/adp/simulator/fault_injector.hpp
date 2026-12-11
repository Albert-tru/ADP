#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/common/sensor_clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace adp::simulator {

struct SensorFaultConfig {
  std::uint64_t drop_every_n{0};
  std::uint64_t corrupt_every_n{0};
  std::int64_t fixed_delay_ns{0};
  std::int64_t jitter_ns{0};
  std::int64_t stop_from_ns{-1};
  std::int64_t stop_until_ns{-1};
};

struct FaultDecision {
  bool dropped{false};
  bool stopped{false};
  bool corrupted{false};
  std::int64_t transport_delay_ns{0};
};

class FaultInjector {
 public:
  struct Snapshot {
    std::array<std::uint64_t, 3> seen{};
    std::array<std::uint64_t, 3> dropped{};
    std::array<std::uint64_t, 3> stopped{};
    std::array<std::uint64_t, 3> corrupted{};
    std::array<std::uint64_t, 3> delayed{};
  };

  explicit FaultInjector(
      std::array<SensorFaultConfig, 3> configs = {},
      std::string_view seed = "adp-faults");

  [[nodiscard]] FaultDecision apply(common::FrameEnvelope& envelope,
                                    std::int64_t elapsed_ns);
  [[nodiscard]] Snapshot snapshot() const noexcept;

 private:
  static constexpr std::size_t sensor_index(
      common::SensorType sensor) noexcept {
    return static_cast<std::size_t>(sensor);
  }

  std::array<SensorFaultConfig, 3> configs_;
  common::DeterministicRandom random_;
  Snapshot snapshot_;
};

}  // namespace adp::simulator
