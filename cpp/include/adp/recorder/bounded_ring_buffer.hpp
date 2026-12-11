#pragma once

#include <algorithm>
#include <cstddef>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace adp::recorder {

enum class OverflowPolicy {
  DropOldest,
  DropNewest,
};

template <typename T, typename SizeFunction = std::function<std::size_t(const T&)>>
class BoundedByteRingBuffer {
 public:
  struct PushResult {
    bool accepted{false};
    std::vector<T> dropped;
  };

  struct Snapshot {
    std::size_t items{0};
    std::size_t bytes{0};
    std::size_t max_items{0};
    std::size_t max_bytes{0};
    std::size_t high_water_bytes{0};
    std::size_t dropped{0};
  };

  BoundedByteRingBuffer(std::size_t max_items, std::size_t max_bytes,
                        SizeFunction size_function,
                        OverflowPolicy policy = OverflowPolicy::DropOldest)
      : slots_(max_items),
        max_bytes_(max_bytes),
        size_function_(std::move(size_function)),
        policy_(policy) {
    if (max_items == 0U || max_bytes == 0U) {
      throw std::invalid_argument("ring buffer limits must be positive");
    }
  }

  BoundedByteRingBuffer(const BoundedByteRingBuffer&) = delete;
  BoundedByteRingBuffer& operator=(const BoundedByteRingBuffer&) = delete;

  [[nodiscard]] PushResult try_push(T item) {
    std::scoped_lock lock(mutex_);
    PushResult result;
    const auto item_bytes = size_function_(item);
    if (item_bytes > max_bytes_) {
      result.dropped.push_back(std::move(item));
      ++dropped_;
      return result;
    }

    while (count_ >= slots_.size() || bytes_ + item_bytes > max_bytes_) {
      if (policy_ == OverflowPolicy::DropNewest) {
        result.dropped.push_back(std::move(item));
        ++dropped_;
        return result;
      }
      auto dropped = pop_unlocked();
      if (dropped.has_value()) {
        result.dropped.push_back(std::move(*dropped));
        ++dropped_;
      }
    }

    slots_[tail_] = std::move(item);
    tail_ = (tail_ + 1U) % slots_.size();
    ++count_;
    bytes_ += item_bytes;
    high_water_bytes_ = std::max(high_water_bytes_, bytes_);
    result.accepted = true;
    return result;
  }

  [[nodiscard]] std::optional<T> try_pop() {
    std::scoped_lock lock(mutex_);
    return pop_unlocked();
  }

  void clear() {
    std::scoped_lock lock(mutex_);
    while (count_ > 0U) {
      static_cast<void>(pop_unlocked());
    }
  }

  [[nodiscard]] Snapshot snapshot() const {
    std::scoped_lock lock(mutex_);
    return Snapshot{
        .items = count_,
        .bytes = bytes_,
        .max_items = slots_.size(),
        .max_bytes = max_bytes_,
        .high_water_bytes = high_water_bytes_,
        .dropped = dropped_,
    };
  }

 private:
  [[nodiscard]] std::optional<T> pop_unlocked() {
    if (count_ == 0U) {
      return std::nullopt;
    }
    auto item = std::move(slots_[head_]);
    const auto item_bytes = size_function_(*item);
    slots_[head_].reset();
    head_ = (head_ + 1U) % slots_.size();
    --count_;
    bytes_ -= item_bytes;
    return item;
  }

  mutable std::mutex mutex_;
  std::vector<std::optional<T>> slots_;
  std::size_t max_bytes_;
  SizeFunction size_function_;
  OverflowPolicy policy_;
  std::size_t head_{0};
  std::size_t tail_{0};
  std::size_t count_{0};
  std::size_t bytes_{0};
  std::size_t high_water_bytes_{0};
  std::size_t dropped_{0};
};

}  // namespace adp::recorder
