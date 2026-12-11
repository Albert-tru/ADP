#include "adp/storage/chunk_store.hpp"

#include <stdexcept>
#include <utility>

namespace adp::storage {

InMemoryChunkStore::InMemoryChunkStore(std::size_t max_bytes)
    : max_bytes_(max_bytes) {
  if (max_bytes == 0U) {
    throw std::invalid_argument("chunk store capacity must be positive");
  }
}

bool InMemoryChunkStore::append(std::shared_ptr<const Chunk> chunk) {
  if (!chunk) {
    return false;
  }
  std::scoped_lock lock(mutex_);
  if (chunk->data.size() > max_bytes_) {
    ++rejected_chunks_;
    return false;
  }
  while (!chunks_.empty() && bytes_ + chunk->data.size() > max_bytes_) {
    bytes_ -= chunks_.front()->data.size();
    messages_ -= chunks_.front()->messages.size();
    chunks_.pop_front();
    ++evicted_chunks_;
  }
  bytes_ += chunk->data.size();
  messages_ += chunk->messages.size();
  chunks_.push_back(std::move(chunk));
  return true;
}

std::vector<std::shared_ptr<const Chunk>> InMemoryChunkStore::chunks() const {
  std::scoped_lock lock(mutex_);
  return {chunks_.begin(), chunks_.end()};
}

InMemoryChunkStore::Snapshot InMemoryChunkStore::snapshot() const {
  std::scoped_lock lock(mutex_);
  return Snapshot{
      .chunks = chunks_.size(),
      .messages = messages_,
      .bytes = bytes_,
      .max_bytes = max_bytes_,
      .evicted_chunks = evicted_chunks_,
      .rejected_chunks = rejected_chunks_,
  };
}

void InMemoryChunkStore::clear() {
  std::scoped_lock lock(mutex_);
  chunks_.clear();
  bytes_ = 0;
  messages_ = 0;
}

}  // namespace adp::storage
