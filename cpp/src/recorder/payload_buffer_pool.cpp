#include "adp/recorder/payload_buffer_pool.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace adp::recorder {

PayloadBufferPool::PayloadBufferPool(std::size_t max_buffers,
                                     std::size_t max_reserved_bytes)
    : max_buffers_(max_buffers), max_reserved_bytes_(max_reserved_bytes) {
  if (max_buffers == 0U || max_reserved_bytes == 0U) {
    throw std::invalid_argument("buffer pool limits must be positive");
  }
}

bool PayloadBufferPool::preallocate(std::size_t count,
                                    std::size_t buffer_bytes) {
  std::scoped_lock lock(mutex_);
  if (count == 0U || buffer_bytes == 0U ||
      allocated_buffers_ + count > max_buffers_ ||
      buffer_bytes > (max_reserved_bytes_ - reserved_bytes_) / count) {
    return false;
  }
  std::vector<std::vector<std::uint8_t>> pending;
  pending.reserve(count);
  std::size_t pending_bytes = 0;
  for (std::size_t index = 0; index < count; ++index) {
    std::vector<std::uint8_t> buffer;
    buffer.reserve(buffer_bytes);
    pending_bytes += buffer.capacity();
    pending.push_back(std::move(buffer));
  }
  if (pending_bytes > max_reserved_bytes_ - reserved_bytes_) {
    return false;
  }
  for (auto& buffer : pending) {
    available_.push_back(std::move(buffer));
    ++allocated_buffers_;
  }
  reserved_bytes_ += pending_bytes;
  return true;
}

std::optional<std::vector<std::uint8_t>> PayloadBufferPool::acquire(
    std::size_t payload_bytes) {
  std::scoped_lock lock(mutex_);
  auto best = available_.end();
  for (auto iterator = available_.begin(); iterator != available_.end();
       ++iterator) {
    if (iterator->capacity() >= payload_bytes &&
        (best == available_.end() || iterator->capacity() < best->capacity())) {
      best = iterator;
    }
  }
  if (best != available_.end()) {
    auto buffer = std::move(*best);
    available_.erase(best);
    buffer.resize(payload_bytes);
    ++in_use_buffers_;
    ++acquired_;
    return buffer;
  }

  if (allocated_buffers_ >= max_buffers_ ||
      payload_bytes > max_reserved_bytes_ - reserved_bytes_) {
    ++exhausted_;
    return std::nullopt;
  }
  std::vector<std::uint8_t> buffer(payload_bytes);
  if (buffer.capacity() > max_reserved_bytes_ - reserved_bytes_) {
    ++exhausted_;
    return std::nullopt;
  }
  reserved_bytes_ += buffer.capacity();
  ++allocated_buffers_;
  ++in_use_buffers_;
  ++acquired_;
  return buffer;
}

void PayloadBufferPool::recycle(std::vector<std::uint8_t> buffer) {
  std::scoped_lock lock(mutex_);
  buffer.clear();
  available_.push_back(std::move(buffer));
  if (in_use_buffers_ > 0U) {
    --in_use_buffers_;
  }
  ++recycled_;
}

PayloadBufferPool::Snapshot PayloadBufferPool::snapshot() const {
  std::scoped_lock lock(mutex_);
  return Snapshot{
      .allocated_buffers = allocated_buffers_,
      .available_buffers = available_.size(),
      .in_use_buffers = in_use_buffers_,
      .reserved_bytes = reserved_bytes_,
      .max_buffers = max_buffers_,
      .max_reserved_bytes = max_reserved_bytes_,
      .acquired = acquired_,
      .recycled = recycled_,
      .exhausted = exhausted_,
  };
}

}  // namespace adp::recorder
