#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/storage/chunk_store.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <queue>
#include <string>
#include <vector>

namespace adp::replay {

enum class ReadStatus {
  Ok,
  End,
  InvalidIndex,
  RecordCrcMismatch,
  DecodeError,
  PayloadCrcMismatch,
};

struct ReadResult {
  ReadStatus status{ReadStatus::End};
  common::FrameEnvelope envelope;
  std::uint64_t chunk_id{0};
  std::uint64_t offset{0};
  std::string error;

  [[nodiscard]] explicit operator bool() const noexcept {
    return status == ReadStatus::Ok;
  }
};

class IndexedReplayReader {
 public:
  explicit IndexedReplayReader(
      std::vector<std::shared_ptr<const storage::Chunk>> chunks);
  explicit IndexedReplayReader(const storage::InMemoryChunkStore& store);

  void seek(std::int64_t log_time_ns);
  [[nodiscard]] ReadResult next();
  [[nodiscard]] bool empty() const noexcept;
  [[nodiscard]] std::size_t message_count() const noexcept;

 private:
  struct Reference {
    std::shared_ptr<const storage::Chunk> chunk;
    std::size_t message_index{0};
  };

  struct Cursor {
    std::vector<Reference> references;
    std::size_t position{0};
  };

  struct HeapEntry {
    std::int64_t log_time_ns{0};
    std::uint64_t sequence{0};
    std::size_t cursor_index{0};
  };

  struct HeapLater {
    [[nodiscard]] bool operator()(const HeapEntry& left,
                                  const HeapEntry& right) const noexcept;
  };

  void build(std::vector<std::shared_ptr<const storage::Chunk>> chunks);
  void rebuild_heap();
  [[nodiscard]] const storage::MessageIndexEntry& current(
      const Cursor& cursor) const;

  std::array<Cursor, 3> cursors_;
  std::priority_queue<HeapEntry, std::vector<HeapEntry>, HeapLater> heap_;
  std::size_t message_count_{0};
};

}  // namespace adp::replay
