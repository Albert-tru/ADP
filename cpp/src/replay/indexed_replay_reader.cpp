#include "adp/replay/indexed_replay_reader.hpp"

#include "adp/common/crc32.hpp"
#include "adp/storage/frame_codec.hpp"

#include <algorithm>
#include <cstddef>
#include <span>
#include <utility>

namespace adp::replay {
namespace {

constexpr std::size_t sensor_index(common::SensorType sensor) noexcept {
  return static_cast<std::size_t>(sensor);
}

}  // namespace

IndexedReplayReader::IndexedReplayReader(
    std::vector<std::shared_ptr<const storage::Chunk>> chunks) {
  build(std::move(chunks));
}

IndexedReplayReader::IndexedReplayReader(
    const storage::InMemoryChunkStore& store)
    : IndexedReplayReader(store.chunks()) {}

bool IndexedReplayReader::HeapLater::operator()(
    const HeapEntry& left, const HeapEntry& right) const noexcept {
  if (left.log_time_ns != right.log_time_ns) {
    return left.log_time_ns > right.log_time_ns;
  }
  if (left.sequence != right.sequence) {
    return left.sequence > right.sequence;
  }
  return left.cursor_index > right.cursor_index;
}

void IndexedReplayReader::build(
    std::vector<std::shared_ptr<const storage::Chunk>> chunks) {
  for (auto& cursor : cursors_) {
    cursor.references.clear();
    cursor.position = 0;
  }
  message_count_ = 0;
  for (auto& chunk : chunks) {
    if (!chunk) {
      continue;
    }
    for (std::size_t index = 0; index < chunk->messages.size(); ++index) {
      const auto sensor = sensor_index(chunk->messages[index].sensor);
      if (sensor >= cursors_.size()) {
        continue;
      }
      cursors_[sensor].references.push_back(
          Reference{.chunk = chunk, .message_index = index});
      ++message_count_;
    }
  }

  for (auto& cursor : cursors_) {
    std::sort(cursor.references.begin(), cursor.references.end(),
              [](const Reference& left, const Reference& right) {
                const auto& left_index =
                    left.chunk->messages[left.message_index];
                const auto& right_index =
                    right.chunk->messages[right.message_index];
                if (left_index.log_time_ns != right_index.log_time_ns) {
                  return left_index.log_time_ns < right_index.log_time_ns;
                }
                return left_index.sequence < right_index.sequence;
              });
  }
  rebuild_heap();
}

void IndexedReplayReader::seek(std::int64_t log_time_ns) {
  for (auto& cursor : cursors_) {
    cursor.position = static_cast<std::size_t>(std::lower_bound(
                          cursor.references.begin(), cursor.references.end(),
                          log_time_ns,
                          [](const Reference& reference, std::int64_t target) {
                            return reference.chunk
                                       ->messages[reference.message_index]
                                       .log_time_ns < target;
                          }) -
                      cursor.references.begin());
  }
  rebuild_heap();
}

ReadResult IndexedReplayReader::next() {
  if (heap_.empty()) {
    return ReadResult{.status = ReadStatus::End};
  }

  const auto top = heap_.top();
  heap_.pop();
  auto& cursor = cursors_[top.cursor_index];
  const auto reference = cursor.references[cursor.position];
  const auto& index = reference.chunk->messages[reference.message_index];
  ++cursor.position;
  if (cursor.position < cursor.references.size()) {
    const auto& next_index = current(cursor);
    heap_.push(HeapEntry{
        .log_time_ns = next_index.log_time_ns,
        .sequence = next_index.sequence,
        .cursor_index = top.cursor_index,
    });
  }

  if (index.offset > reference.chunk->data.size() ||
      index.record_bytes > reference.chunk->data.size() - index.offset) {
    return ReadResult{
        .status = ReadStatus::InvalidIndex,
        .chunk_id = reference.chunk->id,
        .offset = index.offset,
        .error = "message index exceeds chunk bounds",
    };
  }
  const auto begin = static_cast<std::size_t>(index.offset);
  const auto record = std::span<const std::uint8_t>(
      reference.chunk->data.data() + begin, index.record_bytes);
  if (common::crc32(record) != index.record_crc32) {
    return ReadResult{
        .status = ReadStatus::RecordCrcMismatch,
        .chunk_id = reference.chunk->id,
        .offset = index.offset,
        .error = "serialized frame CRC mismatch",
    };
  }

  common::FrameEnvelope envelope;
  std::string error;
  if (!storage::FrameCodec::decode(record, envelope, &error)) {
    return ReadResult{
        .status = ReadStatus::DecodeError,
        .chunk_id = reference.chunk->id,
        .offset = index.offset,
        .error = std::move(error),
    };
  }
  if (!envelope.payload_integrity_ok()) {
    return ReadResult{
        .status = ReadStatus::PayloadCrcMismatch,
        .envelope = std::move(envelope),
        .chunk_id = reference.chunk->id,
        .offset = index.offset,
        .error = "payload CRC mismatch",
    };
  }
  return ReadResult{
      .status = ReadStatus::Ok,
      .envelope = std::move(envelope),
      .chunk_id = reference.chunk->id,
      .offset = index.offset,
  };
}

bool IndexedReplayReader::empty() const noexcept { return heap_.empty(); }

std::size_t IndexedReplayReader::message_count() const noexcept {
  return message_count_;
}

void IndexedReplayReader::rebuild_heap() {
  heap_ = decltype(heap_){};
  for (std::size_t index = 0; index < cursors_.size(); ++index) {
    const auto& cursor = cursors_[index];
    if (cursor.position >= cursor.references.size()) {
      continue;
    }
    const auto& message = current(cursor);
    heap_.push(HeapEntry{
        .log_time_ns = message.log_time_ns,
        .sequence = message.sequence,
        .cursor_index = index,
    });
  }
}

const storage::MessageIndexEntry& IndexedReplayReader::current(
    const Cursor& cursor) const {
  const auto& reference = cursor.references[cursor.position];
  return reference.chunk->messages[reference.message_index];
}

}  // namespace adp::replay
