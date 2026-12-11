#include "adp/simulator/fault_injector.hpp"

#include <algorithm>
#include <cmath>

namespace adp::simulator {

FaultInjector::FaultInjector(std::array<SensorFaultConfig, 3> configs,
                             std::string_view seed)
    : configs_(configs), random_(seed) {}

FaultDecision FaultInjector::apply(common::FrameEnvelope& envelope,
                                   std::int64_t elapsed_ns) {
  const auto index = sensor_index(envelope.sensor);
  if (index >= configs_.size()) {
    return FaultDecision{.dropped = true};
  }
  const auto& config = configs_[index];
  const auto sequence = ++snapshot_.seen[index];
  FaultDecision decision;

  if (config.stop_from_ns >= 0 && config.stop_until_ns > config.stop_from_ns &&
      elapsed_ns >= config.stop_from_ns && elapsed_ns < config.stop_until_ns) {
    decision.dropped = true;
    decision.stopped = true;
    ++snapshot_.stopped[index];
    return decision;
  }
  if (config.drop_every_n > 0U && sequence % config.drop_every_n == 0U) {
    decision.dropped = true;
    ++snapshot_.dropped[index];
    return decision;
  }

  const auto jitter = config.jitter_ns == 0
                          ? 0.0
                          : random_.between(
                                -static_cast<double>(config.jitter_ns),
                                static_cast<double>(config.jitter_ns));
  decision.transport_delay_ns = std::max<std::int64_t>(
      0, config.fixed_delay_ns + static_cast<std::int64_t>(std::llround(jitter)));
  if (decision.transport_delay_ns > 0) {
    envelope.fault_flags |= common::FaultFlag::NetworkDelay;
    envelope.log_time_ns += decision.transport_delay_ns;
    ++snapshot_.delayed[index];
  }

  if (config.corrupt_every_n > 0U &&
      sequence % config.corrupt_every_n == 0U && !envelope.payload.empty()) {
    const auto offset = static_cast<std::size_t>(sequence % envelope.payload.size());
    envelope.payload[offset] ^= 0x01U;
    envelope.fault_flags |= common::FaultFlag::PayloadCorrupted;
    decision.corrupted = true;
    ++snapshot_.corrupted[index];
  }
  return decision;
}

FaultInjector::Snapshot FaultInjector::snapshot() const noexcept {
  return snapshot_;
}

}  // namespace adp::simulator
