#pragma once

#include "adp/common/frame_envelope.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace adp::synchronizer {

struct SynchronizedSet {
  common::FrameEnvelope camera;
  common::FrameEnvelope lidar;
  common::FrameEnvelope imu;
  std::int64_t lidar_delta_ns{0};
  std::int64_t imu_delta_ns{0};
};

class ApproximateSynchronizer {
 public:
  struct Snapshot {
    std::array<std::size_t, 3> buffered{};
    std::array<std::uint64_t, 3> ingested{};
    std::uint64_t matched{0};
    std::uint64_t camera_timeouts{0};
    std::uint64_t stale_dropped{0};
    std::int64_t window_ns{0};
    std::int64_t max_wait_ns{0};
  };

  ApproximateSynchronizer(std::int64_t window_ns,
                          std::int64_t max_wait_ns,
                          std::int64_t retention_ns);

  [[nodiscard]] std::vector<SynchronizedSet> ingest(
      common::FrameEnvelope envelope);
  [[nodiscard]] Snapshot snapshot() const noexcept;
  void clear();

 private:
  using Buffer = std::deque<common::FrameEnvelope>;

  [[nodiscard]] std::vector<SynchronizedSet> drain_ready();
  [[nodiscard]] std::optional<std::size_t> nearest_index(
      const Buffer& buffer, std::int64_t sensor_time_ns) const;
  void insert_ordered(Buffer& buffer, common::FrameEnvelope envelope);
  void drop_before(Buffer& buffer, std::int64_t sensor_time_ns);
  void prune_retention();

  std::array<Buffer, 3> buffers_;
  std::array<std::uint64_t, 3> ingested_{};
  std::int64_t window_ns_;
  std::int64_t max_wait_ns_;
  std::int64_t retention_ns_;
  std::int64_t newest_log_time_ns_{0};
  std::uint64_t matched_{0};
  std::uint64_t camera_timeouts_{0};
  std::uint64_t stale_dropped_{0};
};

}  // namespace adp::synchronizer
