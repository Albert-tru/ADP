#pragma once

#include "adp/common/frame_envelope.hpp"
#include "adp/storage/chunk_store.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>

namespace adp::storage {

class ChunkWriter {
 public:
  struct Snapshot {
    std::size_t pending_messages{0};
    std::size_t pending_bytes{0};
    std::size_t committed_chunks{0};
    std::size_t committed_messages{0};
    std::size_t committed_bytes{0};
    std::size_t rejected_chunks{0};
  };

  ChunkWriter(ChunkSink& sink, std::size_t target_chunk_bytes,
              std::uint64_t initial_chunk_id = 0);
  ~ChunkWriter();

  ChunkWriter(const ChunkWriter&) = delete;
  ChunkWriter& operator=(const ChunkWriter&) = delete;

  [[nodiscard]] bool write(const common::FrameEnvelope& envelope);
  [[nodiscard]] bool flush();
  [[nodiscard]] Snapshot snapshot() const noexcept;

 private:
  void reset_pending();

  ChunkSink& sink_;
  std::size_t target_chunk_bytes_;
  std::shared_ptr<Chunk> pending_;
  std::uint64_t next_chunk_id_{0};
  std::size_t committed_chunks_{0};
  std::size_t committed_messages_{0};
  std::size_t committed_bytes_{0};
  std::size_t rejected_chunks_{0};
};

}  // namespace adp::storage
