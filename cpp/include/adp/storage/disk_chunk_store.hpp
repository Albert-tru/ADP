#pragma once

#include "adp/storage/chunk_store.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <vector>

namespace adp::storage {

class DiskChunkStore : public ChunkSink {
 public:
  struct Snapshot {
    std::size_t chunks{0};
    std::size_t messages{0};
    std::uint64_t bytes{0};
    std::size_t invalid_files{0};
    std::size_t manifest_failures{0};
    std::int64_t first_log_time_ns{0};
    std::int64_t last_log_time_ns{0};
  };

  explicit DiskChunkStore(std::filesystem::path directory);

  [[nodiscard]] bool append(
      std::shared_ptr<const Chunk> chunk) override;
  [[nodiscard]] std::vector<std::shared_ptr<const Chunk>> chunks() const;
  [[nodiscard]] Snapshot snapshot() const;
  [[nodiscard]] std::uint64_t next_chunk_id() const;
  [[nodiscard]] const std::filesystem::path& directory() const noexcept;

 private:
  [[nodiscard]] static std::vector<std::uint8_t> encode_chunk(
      const Chunk& chunk);
  [[nodiscard]] static bool decode_chunk(
      const std::vector<std::uint8_t>& bytes, Chunk& chunk);
  [[nodiscard]] std::filesystem::path chunk_path(std::uint64_t id) const;
  [[nodiscard]] bool write_atomic(const std::filesystem::path& final_path,
                                  const std::vector<std::uint8_t>& bytes) const;
  [[nodiscard]] bool write_manifest_locked();
  void recover();

  std::filesystem::path directory_;
  mutable std::mutex mutex_;
  Snapshot snapshot_;
  std::uint64_t manifest_version_{0};
  std::uint64_t next_chunk_id_{0};
};

class CompositeChunkSink : public ChunkSink {
 public:
  explicit CompositeChunkSink(std::vector<ChunkSink*> sinks);
  [[nodiscard]] bool append(
      std::shared_ptr<const Chunk> chunk) override;

 private:
  std::vector<ChunkSink*> sinks_;
};

}  // namespace adp::storage
