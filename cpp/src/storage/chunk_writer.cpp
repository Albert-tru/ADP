#include "adp/storage/chunk_writer.hpp"

#include "adp/common/crc32.hpp"
#include "adp/storage/frame_codec.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace adp::storage {

ChunkWriter::ChunkWriter(ChunkSink& sink,
                         std::size_t target_chunk_bytes,
                         std::uint64_t initial_chunk_id)
    : sink_(sink),
      target_chunk_bytes_(target_chunk_bytes),
      next_chunk_id_(initial_chunk_id) {
  if (target_chunk_bytes == 0U) {
    throw std::invalid_argument("target chunk size must be positive");
  }
  reset_pending();
}

ChunkWriter::~ChunkWriter() { static_cast<void>(flush()); }

bool ChunkWriter::write(const common::FrameEnvelope& envelope) {
  auto record = FrameCodec::encode(envelope);
  if (!pending_->messages.empty() &&
      pending_->data.size() + record.size() > target_chunk_bytes_) {
    if (!flush()) {
      return false;
    }
  }
  if (record.size() > std::numeric_limits<std::uint32_t>::max() ||
      envelope.payload_bytes() > std::numeric_limits<std::uint32_t>::max()) {
    return false;
  }

  const auto offset = pending_->data.size();
  pending_->data.insert(pending_->data.end(), record.begin(), record.end());
  pending_->messages.push_back(MessageIndexEntry{
      .sensor = envelope.sensor,
      .sequence = envelope.sequence,
      .sensor_time_ns = envelope.sensor_time_ns,
      .log_time_ns = envelope.log_time_ns,
      .offset = static_cast<std::uint64_t>(offset),
      .record_bytes = static_cast<std::uint32_t>(record.size()),
      .payload_bytes = static_cast<std::uint32_t>(envelope.payload_bytes()),
      .payload_crc32 = envelope.payload_crc32,
      .record_crc32 = common::crc32(record),
  });
  if (pending_->messages.size() == 1U) {
    pending_->min_log_time_ns = envelope.log_time_ns;
    pending_->max_log_time_ns = envelope.log_time_ns;
  } else {
    pending_->min_log_time_ns =
        std::min(pending_->min_log_time_ns, envelope.log_time_ns);
    pending_->max_log_time_ns =
        std::max(pending_->max_log_time_ns, envelope.log_time_ns);
  }
  return true;
}

bool ChunkWriter::flush() {
  if (pending_->messages.empty()) {
    return true;
  }
  const auto messages = pending_->messages.size();
  const auto bytes = pending_->data.size();
  std::shared_ptr<const Chunk> committed = pending_;
  const auto accepted = sink_.append(std::move(committed));
  if (accepted) {
    ++committed_chunks_;
    committed_messages_ += messages;
    committed_bytes_ += bytes;
  } else {
    ++rejected_chunks_;
  }
  reset_pending();
  return accepted;
}

ChunkWriter::Snapshot ChunkWriter::snapshot() const noexcept {
  return Snapshot{
      .pending_messages = pending_->messages.size(),
      .pending_bytes = pending_->data.size(),
      .committed_chunks = committed_chunks_,
      .committed_messages = committed_messages_,
      .committed_bytes = committed_bytes_,
      .rejected_chunks = rejected_chunks_,
  };
}

void ChunkWriter::reset_pending() {
  pending_ = std::make_shared<Chunk>();
  pending_->id = next_chunk_id_++;
}

}  // namespace adp::storage
