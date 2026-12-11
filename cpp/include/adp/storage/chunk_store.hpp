#pragma once

#include "adp/common/frame_envelope.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>

namespace adp::storage {

struct MessageIndexEntry {
  common::SensorType sensor{common::SensorType::Camera};
  std::uint64_t sequence{0};
  std::int64_t sensor_time_ns{0};
  std::int64_t log_time_ns{0};
  std::uint64_t offset{0};
  std::uint32_t record_bytes{0};
  std::uint32_t payload_bytes{0};
  std::uint32_t payload_crc32{0};
  std::uint32_t record_crc32{0};
};

struct Chunk {
  std::uint64_t id{0};
  std::int64_t min_log_time_ns{0};
  std::int64_t max_log_time_ns{0};
  std::vector<std::uint8_t> data;
  std::vector<MessageIndexEntry> messages;
};

class ChunkSink {
 public:
  virtual ~ChunkSink() = default;
  [[nodiscard]] virtual bool append(
      std::shared_ptr<const Chunk> chunk) = 0;
};

class InMemoryChunkStore : public ChunkSink {
 public:
  struct Snapshot {
    std::size_t chunks{0};
    std::size_t messages{0};
    std::size_t bytes{0};
    std::size_t max_bytes{0};
    std::size_t evicted_chunks{0};
    std::size_t rejected_chunks{0};
  };

  explicit InMemoryChunkStore(std::size_t max_bytes);

  [[nodiscard]] bool append(
      std::shared_ptr<const Chunk> chunk) override;
  [[nodiscard]] std::vector<std::shared_ptr<const Chunk>> chunks() const;
  [[nodiscard]] Snapshot snapshot() const;
  void clear();

 private:
  mutable std::mutex mutex_;
  std::deque<std::shared_ptr<const Chunk>> chunks_;
  std::size_t max_bytes_;
  std::size_t bytes_{0};
  std::size_t messages_{0};
  std::size_t evicted_chunks_{0};
  std::size_t rejected_chunks_{0};
};

}  // namespace adp::storage
