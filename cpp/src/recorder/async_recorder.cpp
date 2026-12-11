#include "adp/recorder/async_recorder.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace adp::recorder {

AsyncRecorder::AsyncRecorder(std::array<QueueConfig, 3> queue_configs,
                             WriteFunction write_function,
                             FlushFunction flush_function,
                             RecycleFunction recycle_function)
    : write_function_(std::move(write_function)),
      flush_function_(std::move(flush_function)),
      recycle_function_(std::move(recycle_function)) {
  if (!write_function_) {
    throw std::invalid_argument("async recorder requires a write function");
  }
  const auto payload_size = [](const common::FrameEnvelope& envelope) {
    return envelope.payload_bytes();
  };
  for (std::size_t index = 0; index < queues_.size(); ++index) {
    const auto& config = queue_configs[index];
    queues_[index] = std::make_unique<Queue>(
        config.max_items, config.max_bytes, payload_size,
        config.overflow_policy);
  }
}

AsyncRecorder::~AsyncRecorder() { stop(); }

void AsyncRecorder::start() {
  std::scoped_lock lock(lifecycle_mutex_);
  if (running_.load(std::memory_order_acquire)) {
    return;
  }
  accepting_.store(true, std::memory_order_release);
  running_.store(true, std::memory_order_release);
  worker_ = std::jthread([this] { worker_loop(); });
}

bool AsyncRecorder::submit(common::FrameEnvelope envelope) {
  std::scoped_lock lock(lifecycle_mutex_);
  if (!accepting_.load(std::memory_order_acquire)) {
    recycle(envelope);
    return false;
  }
  const auto index = sensor_index(envelope.sensor);
  if (index >= queues_.size()) {
    recycle(envelope);
    return false;
  }
  submitted_[index].fetch_add(1U, std::memory_order_relaxed);
  submitted_bytes_.fetch_add(envelope.payload_bytes(),
                             std::memory_order_relaxed);
  pending_items_.fetch_add(1U, std::memory_order_release);
  auto result = queues_[index]->try_push(std::move(envelope));
  for (auto& dropped : result.dropped) {
    pending_items_.fetch_sub(1U, std::memory_order_release);
    dropped_[sensor_index(dropped.sensor)].fetch_add(1U,
                                                     std::memory_order_relaxed);
    recycle(dropped);
  }
  if (result.accepted) {
    wakeup_.notify_one();
  }
  return result.accepted;
}

void AsyncRecorder::stop() {
  {
    std::scoped_lock lock(lifecycle_mutex_);
    if (!running_.load(std::memory_order_acquire)) {
      return;
    }
    accepting_.store(false, std::memory_order_release);
  }
  wakeup_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

AsyncRecorder::Snapshot AsyncRecorder::snapshot() const noexcept {
  Snapshot value;
  for (std::size_t index = 0; index < queues_.size(); ++index) {
    value.submitted[index] = submitted_[index].load(std::memory_order_relaxed);
    value.written[index] = written_[index].load(std::memory_order_relaxed);
    value.dropped[index] = dropped_[index].load(std::memory_order_relaxed);
  }
  value.submitted_bytes = submitted_bytes_.load(std::memory_order_relaxed);
  value.written_bytes = written_bytes_.load(std::memory_order_relaxed);
  value.write_failures = write_failures_.load(std::memory_order_relaxed);
  value.pending_items = pending_items_.load(std::memory_order_acquire);
  value.running = running_.load(std::memory_order_acquire);
  return value;
}

void AsyncRecorder::worker_loop() {
  while (true) {
    bool drained = false;
    for (std::size_t index = 0; index < queues_.size(); ++index) {
      drained = drain_one(index) || drained;
    }
    if (!accepting_.load(std::memory_order_acquire) &&
        pending_items_.load(std::memory_order_acquire) == 0U) {
      break;
    }
    if (!drained) {
      std::unique_lock lock(wakeup_mutex_);
      wakeup_.wait_for(lock, std::chrono::milliseconds{2}, [this] {
        return pending_items_.load(std::memory_order_acquire) > 0U ||
               !accepting_.load(std::memory_order_acquire);
      });
    }
  }
  if (flush_function_ && !flush_function_()) {
    write_failures_.fetch_add(1U, std::memory_order_relaxed);
  }
  running_.store(false, std::memory_order_release);
}

bool AsyncRecorder::drain_one(std::size_t queue_index) {
  auto envelope = queues_[queue_index]->try_pop();
  if (!envelope.has_value()) {
    return false;
  }
  pending_items_.fetch_sub(1U, std::memory_order_release);
  const auto bytes = envelope->payload_bytes();
  if (write_function_(*envelope)) {
    written_[queue_index].fetch_add(1U, std::memory_order_relaxed);
    written_bytes_.fetch_add(bytes, std::memory_order_relaxed);
  } else {
    write_failures_.fetch_add(1U, std::memory_order_relaxed);
  }
  recycle(*envelope);
  return true;
}

void AsyncRecorder::recycle(common::FrameEnvelope& envelope) {
  if (recycle_function_ && !envelope.payload.empty()) {
    recycle_function_(std::move(envelope.payload));
  }
}

}  // namespace adp::recorder
