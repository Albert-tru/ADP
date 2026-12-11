#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/replay/indexed_replay_reader.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <vector>

namespace adp::replay {

class ReplayScheduler {
 public:
  struct Snapshot {
    std::uint64_t published{0};
    std::uint64_t read_failures{0};
    std::uint64_t publish_failures{0};
    std::int64_t last_log_time_ns{0};
    double speed{1.0};
    bool paused{false};
    bool running{false};
    double timing_error_p50_ms{0.0};
    double timing_error_p95_ms{0.0};
    double timing_error_p99_ms{0.0};
    double timing_error_max_ms{0.0};
  };

  using PublishFunction =
      std::function<bool(common::FrameEnvelope envelope)>;
  using ClockFunction = std::function<void(std::int64_t log_time_ns)>;

  ReplayScheduler(IndexedReplayReader& reader, PublishFunction publish,
                  ClockFunction publish_clock = {});

  void run(std::int64_t start_log_time_ns = 0);
  void pause();
  void resume();
  void set_speed(double speed);
  void seek(std::int64_t log_time_ns);
  void stop();
  [[nodiscard]] Snapshot snapshot() const;

 private:
  [[nodiscard]] static double percentile(std::vector<double> values,
                                         double quantile);

  IndexedReplayReader& reader_;
  PublishFunction publish_;
  ClockFunction publish_clock_;
  mutable std::mutex mutex_;
  std::condition_variable control_;
  double speed_{1.0};
  bool paused_{false};
  bool stop_requested_{false};
  bool running_{false};
  bool reanchor_requested_{false};
  std::optional<std::int64_t> seek_request_;
  std::uint64_t control_revision_{0};
  std::uint64_t published_{0};
  std::uint64_t read_failures_{0};
  std::uint64_t publish_failures_{0};
  std::int64_t last_log_time_ns_{0};
  std::vector<double> timing_error_ms_;
};

}  // namespace adp::replay
