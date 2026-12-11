#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/recorder/bounded_ring_buffer.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace adp::recorder {

class AsyncRecorder {
 public:
  struct QueueConfig {
    std::size_t max_items{1};
    std::size_t max_bytes{1};
    OverflowPolicy overflow_policy{OverflowPolicy::DropOldest};
  };

  struct Snapshot {
    std::array<std::uint64_t, 3> submitted{};
    std::array<std::uint64_t, 3> written{};
    std::array<std::uint64_t, 3> dropped{};
    std::uint64_t submitted_bytes{0};
    std::uint64_t written_bytes{0};
    std::uint64_t write_failures{0};
    std::size_t pending_items{0};
    bool running{false};
  };

  using WriteFunction = std::function<bool(const common::FrameEnvelope&)>;
  using FlushFunction = std::function<bool()>;
  using RecycleFunction =
      std::function<void(std::vector<std::uint8_t> buffer)>;

  AsyncRecorder(std::array<QueueConfig, 3> queue_configs,
                WriteFunction write_function,
                FlushFunction flush_function = {},
                RecycleFunction recycle_function = {});
  ~AsyncRecorder();

  AsyncRecorder(const AsyncRecorder&) = delete;
  AsyncRecorder& operator=(const AsyncRecorder&) = delete;

  void start();
  [[nodiscard]] bool submit(common::FrameEnvelope envelope);
  void stop();
  [[nodiscard]] Snapshot snapshot() const noexcept;

 private:
  using Queue = BoundedByteRingBuffer<common::FrameEnvelope>;

  static constexpr std::size_t sensor_index(
      common::SensorType sensor) noexcept {
    return static_cast<std::size_t>(sensor);
  }

  void worker_loop();
  [[nodiscard]] bool drain_one(std::size_t queue_index);
  void recycle(common::FrameEnvelope& envelope);

  std::array<std::unique_ptr<Queue>, 3> queues_;
  WriteFunction write_function_;
  FlushFunction flush_function_;
  RecycleFunction recycle_function_;
  mutable std::mutex lifecycle_mutex_;
  std::condition_variable wakeup_;
  std::mutex wakeup_mutex_;
  std::jthread worker_;
  std::atomic<bool> accepting_{false};
  std::atomic<bool> running_{false};
  std::atomic<std::size_t> pending_items_{0};
  std::array<std::atomic<std::uint64_t>, 3> submitted_{};
  std::array<std::atomic<std::uint64_t>, 3> written_{};
  std::array<std::atomic<std::uint64_t>, 3> dropped_{};
  std::atomic<std::uint64_t> submitted_bytes_{0};
  std::atomic<std::uint64_t> written_bytes_{0};
  std::atomic<std::uint64_t> write_failures_{0};
};

}  // namespace adp::recorder
