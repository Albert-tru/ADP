#include "adp/synchronizer/approximate_synchronizer.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <utility>

namespace adp::synchronizer {
namespace {

constexpr std::size_t sensor_index(common::SensorType sensor) noexcept {
  return static_cast<std::size_t>(sensor);
}

std::int64_t distance(std::int64_t left, std::int64_t right) noexcept {
  return std::llabs(left - right);
}

}  // namespace

ApproximateSynchronizer::ApproximateSynchronizer(std::int64_t window_ns,
                                                 std::int64_t max_wait_ns,
                                                 std::int64_t retention_ns)
    : window_ns_(window_ns),
      max_wait_ns_(max_wait_ns),
      retention_ns_(retention_ns) {
  if (window_ns < 0 || max_wait_ns < 0 || retention_ns < max_wait_ns) {
    throw std::invalid_argument("invalid synchronizer timing limits");
  }
}

std::vector<SynchronizedSet> ApproximateSynchronizer::ingest(
    common::FrameEnvelope envelope) {
  const auto index = sensor_index(envelope.sensor);
  if (index >= buffers_.size()) {
    return {};
  }
  newest_log_time_ns_ = std::max(newest_log_time_ns_, envelope.log_time_ns);
  ++ingested_[index];
  insert_ordered(buffers_[index], std::move(envelope));
  auto ready = drain_ready();
  prune_retention();
  return ready;
}

ApproximateSynchronizer::Snapshot ApproximateSynchronizer::snapshot() const
    noexcept {
  return Snapshot{
      .buffered = {buffers_[0].size(), buffers_[1].size(), buffers_[2].size()},
      .ingested = ingested_,
      .matched = matched_,
      .camera_timeouts = camera_timeouts_,
      .stale_dropped = stale_dropped_,
      .window_ns = window_ns_,
      .max_wait_ns = max_wait_ns_,
  };
}

void ApproximateSynchronizer::clear() {
  for (auto& buffer : buffers_) {
    buffer.clear();
  }
  newest_log_time_ns_ = 0;
}

std::vector<SynchronizedSet> ApproximateSynchronizer::drain_ready() {
  constexpr auto camera_index = sensor_index(common::SensorType::Camera);
  constexpr auto lidar_index = sensor_index(common::SensorType::Lidar);
  constexpr auto imu_index = sensor_index(common::SensorType::Imu);
  std::vector<SynchronizedSet> ready;
  auto& cameras = buffers_[camera_index];
  auto& lidars = buffers_[lidar_index];
  auto& imus = buffers_[imu_index];

  while (!cameras.empty()) {
    const auto camera_time = cameras.front().sensor_time_ns;
    drop_before(lidars, camera_time - window_ns_);
    drop_before(imus, camera_time - window_ns_);
    const auto lidar_match = nearest_index(lidars, camera_time);
    const auto imu_match = nearest_index(imus, camera_time);
    const auto lidar_ready =
        lidar_match.has_value() &&
        distance(lidars[*lidar_match].sensor_time_ns, camera_time) <= window_ns_;
    const auto imu_ready =
        imu_match.has_value() &&
        distance(imus[*imu_match].sensor_time_ns, camera_time) <= window_ns_;

    if (lidar_ready && imu_ready) {
      auto camera = std::move(cameras.front());
      cameras.pop_front();
      auto lidar = std::move(lidars[*lidar_match]);
      const auto lidar_delta = lidar.sensor_time_ns - camera_time;
      lidars.erase(lidars.begin() + static_cast<std::ptrdiff_t>(*lidar_match));
      auto imu = std::move(imus[*imu_match]);
      const auto imu_delta = imu.sensor_time_ns - camera_time;
      imus.erase(imus.begin() + static_cast<std::ptrdiff_t>(*imu_match));
      ready.push_back(SynchronizedSet{
          .camera = std::move(camera),
          .lidar = std::move(lidar),
          .imu = std::move(imu),
          .lidar_delta_ns = lidar_delta,
          .imu_delta_ns = imu_delta,
      });
      ++matched_;
      continue;
    }

    if (newest_log_time_ns_ - cameras.front().log_time_ns >= max_wait_ns_) {
      cameras.pop_front();
      ++camera_timeouts_;
      continue;
    }
    break;
  }
  return ready;
}

std::optional<std::size_t> ApproximateSynchronizer::nearest_index(
    const Buffer& buffer, std::int64_t sensor_time_ns) const {
  if (buffer.empty()) {
    return std::nullopt;
  }
  const auto after = std::lower_bound(
      buffer.begin(), buffer.end(), sensor_time_ns,
      [](const common::FrameEnvelope& item, std::int64_t target) {
        return item.sensor_time_ns < target;
      });
  if (after == buffer.begin()) {
    return 0U;
  }
  if (after == buffer.end()) {
    return buffer.size() - 1U;
  }
  const auto after_index =
      static_cast<std::size_t>(std::distance(buffer.begin(), after));
  const auto before_index = after_index - 1U;
  return distance(buffer[before_index].sensor_time_ns, sensor_time_ns) <=
                 distance(buffer[after_index].sensor_time_ns, sensor_time_ns)
             ? before_index
             : after_index;
}

void ApproximateSynchronizer::insert_ordered(
    Buffer& buffer, common::FrameEnvelope envelope) {
  const auto position = std::upper_bound(
      buffer.begin(), buffer.end(), envelope.sensor_time_ns,
      [](std::int64_t target, const common::FrameEnvelope& item) {
        return target < item.sensor_time_ns;
      });
  buffer.insert(position, std::move(envelope));
}

void ApproximateSynchronizer::drop_before(Buffer& buffer,
                                          std::int64_t sensor_time_ns) {
  while (!buffer.empty() && buffer.front().sensor_time_ns < sensor_time_ns) {
    buffer.pop_front();
    ++stale_dropped_;
  }
}

void ApproximateSynchronizer::prune_retention() {
  const auto oldest_log_time = newest_log_time_ns_ - retention_ns_;
  for (auto& buffer : buffers_) {
    const auto old_size = buffer.size();
    buffer.erase(std::remove_if(buffer.begin(), buffer.end(),
                                [&](const common::FrameEnvelope& item) {
                                  return item.log_time_ns < oldest_log_time;
                                }),
                 buffer.end());
    stale_dropped_ += old_size - buffer.size();
  }
}

}  // namespace adp::synchronizer
