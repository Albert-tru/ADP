#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

namespace adp::recorder {

class PayloadBufferPool {
 public:
  struct Snapshot {
    std::size_t allocated_buffers{0};
    std::size_t available_buffers{0};
    std::size_t in_use_buffers{0};
    std::size_t reserved_bytes{0};
    std::size_t max_buffers{0};
    std::size_t max_reserved_bytes{0};
    std::uint64_t acquired{0};
    std::uint64_t recycled{0};
    std::uint64_t exhausted{0};
  };

  PayloadBufferPool(std::size_t max_buffers,
                    std::size_t max_reserved_bytes);

  [[nodiscard]] bool preallocate(std::size_t count,
                                 std::size_t buffer_bytes);
  [[nodiscard]] std::optional<std::vector<std::uint8_t>> acquire(
      std::size_t payload_bytes);
  void recycle(std::vector<std::uint8_t> buffer);
  [[nodiscard]] Snapshot snapshot() const;

 private:
  mutable std::mutex mutex_;
  std::vector<std::vector<std::uint8_t>> available_;
  std::size_t max_buffers_;
  std::size_t max_reserved_bytes_;
  std::size_t allocated_buffers_{0};
  std::size_t in_use_buffers_{0};
  std::size_t reserved_bytes_{0};
  std::uint64_t acquired_{0};
  std::uint64_t recycled_{0};
  std::uint64_t exhausted_{0};
};

}  // namespace adp::recorder
