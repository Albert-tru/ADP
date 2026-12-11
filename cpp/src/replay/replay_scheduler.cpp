#include "adp/replay/replay_scheduler.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace adp::replay {

ReplayScheduler::ReplayScheduler(IndexedReplayReader& reader,
                                 PublishFunction publish,
                                 ClockFunction publish_clock)
    : reader_(reader),
      publish_(std::move(publish)),
      publish_clock_(std::move(publish_clock)) {
  if (!publish_) {
    throw std::invalid_argument("replay scheduler requires a publisher");
  }
}

void ReplayScheduler::run(std::int64_t start_log_time_ns) {
  using Clock = std::chrono::steady_clock;
  {
    std::scoped_lock lock(mutex_);
    if (running_) {
      throw std::logic_error("replay scheduler is already running");
    }
    stop_requested_ = false;
    running_ = true;
    seek_request_ = start_log_time_ns;
  }

  std::optional<ReadResult> current;
  auto real_anchor = Clock::now();
  std::int64_t log_anchor = start_log_time_ns;
  bool anchor_valid = false;
  std::uint64_t observed_revision = 0;

  while (true) {
    {
      std::unique_lock lock(mutex_);
      if (stop_requested_) {
        break;
      }
      if (seek_request_.has_value()) {
        reader_.seek(*seek_request_);
        log_anchor = *seek_request_;
        seek_request_.reset();
        current.reset();
        anchor_valid = false;
      }
      control_.wait(lock, [this] { return !paused_ || stop_requested_ ||
                                          seek_request_.has_value(); });
      if (stop_requested_) {
        break;
      }
      if (seek_request_.has_value()) {
        continue;
      }
      if (reanchor_requested_) {
        anchor_valid = false;
        reanchor_requested_ = false;
      }
      observed_revision = control_revision_;
    }

    if (!current.has_value()) {
      auto result = reader_.next();
      if (result.status == ReadStatus::End) {
        break;
      }
      if (!result) {
        std::scoped_lock lock(mutex_);
        ++read_failures_;
        continue;
      }
      current = std::move(result);
    }

    std::unique_lock lock(mutex_);
    if (!anchor_valid) {
      log_anchor = current->envelope.log_time_ns;
      real_anchor = Clock::now();
      anchor_valid = true;
    }
    const auto delta_ns = current->envelope.log_time_ns - log_anchor;
    const auto scaled_ns = static_cast<std::int64_t>(
        std::llround(static_cast<double>(delta_ns) / speed_));
    const auto target = real_anchor + std::chrono::nanoseconds{scaled_ns};
    const auto interrupted = control_.wait_until(lock, target, [&] {
      return stop_requested_ || paused_ || seek_request_.has_value() ||
             control_revision_ != observed_revision;
    });
    if (interrupted) {
      if (!stop_requested_ && !paused_ && !seek_request_.has_value() &&
          control_revision_ != observed_revision) {
        log_anchor = current->envelope.log_time_ns;
        real_anchor = Clock::now();
        anchor_valid = true;
      }
      continue;
    }
    lock.unlock();

    const auto current_log_time_ns = current->envelope.log_time_ns;
    if (publish_clock_) {
      publish_clock_(current_log_time_ns);
    }
    const auto published = publish_(std::move(current->envelope));
    const auto timing_error = std::chrono::duration<double, std::milli>(
                                  Clock::now() - target)
                                  .count();
    lock.lock();
    if (published) {
      ++published_;
      last_log_time_ns_ = current_log_time_ns;
      if (timing_error_ms_.size() >= 10'000U) {
        timing_error_ms_.erase(timing_error_ms_.begin(),
                               timing_error_ms_.begin() + 1'000);
      }
      timing_error_ms_.push_back(std::abs(timing_error));
    } else {
      ++publish_failures_;
    }
    current.reset();
  }

  std::scoped_lock lock(mutex_);
  running_ = false;
}

void ReplayScheduler::pause() {
  std::scoped_lock lock(mutex_);
  paused_ = true;
  ++control_revision_;
  control_.notify_all();
}

void ReplayScheduler::resume() {
  std::scoped_lock lock(mutex_);
  paused_ = false;
  reanchor_requested_ = true;
  ++control_revision_;
  control_.notify_all();
}

void ReplayScheduler::set_speed(double speed) {
  if (!std::isfinite(speed) || speed <= 0.0) {
    throw std::invalid_argument("replay speed must be positive and finite");
  }
  std::scoped_lock lock(mutex_);
  speed_ = speed;
  ++control_revision_;
  control_.notify_all();
}

void ReplayScheduler::seek(std::int64_t log_time_ns) {
  std::scoped_lock lock(mutex_);
  seek_request_ = log_time_ns;
  ++control_revision_;
  control_.notify_all();
}

void ReplayScheduler::stop() {
  std::scoped_lock lock(mutex_);
  stop_requested_ = true;
  ++control_revision_;
  control_.notify_all();
}

ReplayScheduler::Snapshot ReplayScheduler::snapshot() const {
  std::scoped_lock lock(mutex_);
  Snapshot value{
      .published = published_,
      .read_failures = read_failures_,
      .publish_failures = publish_failures_,
      .last_log_time_ns = last_log_time_ns_,
      .speed = speed_,
      .paused = paused_,
      .running = running_,
  };
  value.timing_error_p50_ms = percentile(timing_error_ms_, 0.50);
  value.timing_error_p95_ms = percentile(timing_error_ms_, 0.95);
  value.timing_error_p99_ms = percentile(timing_error_ms_, 0.99);
  value.timing_error_max_ms =
      timing_error_ms_.empty()
          ? 0.0
          : *std::max_element(timing_error_ms_.begin(), timing_error_ms_.end());
  return value;
}

double ReplayScheduler::percentile(std::vector<double> values,
                                   double quantile) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const auto position = quantile * static_cast<double>(values.size() - 1U);
  const auto lower = static_cast<std::size_t>(std::floor(position));
  const auto upper = static_cast<std::size_t>(std::ceil(position));
  const auto fraction = position - static_cast<double>(lower);
  return values[lower] * (1.0 - fraction) + values[upper] * fraction;
}

}  // namespace adp::replay
