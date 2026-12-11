#include "adp/storage/disk_chunk_store.hpp"

#include "adp/common/crc32.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <type_traits>
#include <utility>

namespace adp::storage {
namespace {

constexpr std::uint32_t kMagic = 0x43445041U;  // "ADPC" in little endian.
constexpr std::uint16_t kVersion = 1;
constexpr std::size_t kMaximumChunkBytes = 1024U * 1024U * 1024U;
constexpr std::size_t kMaximumMessages = 10U * 1000U * 1000U;

template <typename T>
using Unsigned = std::make_unsigned_t<T>;

template <typename T>
void append_integer(std::vector<std::uint8_t>& output, T value) {
  static_assert(std::is_integral_v<T>);
  const auto bits = std::bit_cast<Unsigned<T>>(value);
  for (std::size_t index = 0; index < sizeof(T); ++index) {
    output.push_back(static_cast<std::uint8_t>((bits >> (index * 8U)) & 0xFFU));
  }
}

class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

  template <typename T>
  [[nodiscard]] bool integer(T& value) {
    static_assert(std::is_integral_v<T>);
    if (remaining() < sizeof(T)) {
      return false;
    }
    Unsigned<T> bits = 0;
    for (std::size_t index = 0; index < sizeof(T); ++index) {
      bits |= static_cast<Unsigned<T>>(bytes_[offset_ + index]) << (index * 8U);
    }
    value = std::bit_cast<T>(bits);
    offset_ += sizeof(T);
    return true;
  }

  [[nodiscard]] bool copy_bytes(std::size_t size,
                                std::vector<std::uint8_t>& output) {
    if (remaining() < size) {
      return false;
    }
    output.assign(bytes_.begin() + static_cast<std::ptrdiff_t>(offset_),
                  bytes_.begin() + static_cast<std::ptrdiff_t>(offset_ + size));
    offset_ += size;
    return true;
  }

  [[nodiscard]] std::size_t remaining() const noexcept {
    return bytes_.size() - offset_;
  }

 private:
  std::span<const std::uint8_t> bytes_;
  std::size_t offset_{0};
};

std::string chunk_filename(std::uint64_t id) {
  std::ostringstream stream;
  stream << "chunk_" << std::setw(10) << std::setfill('0') << id << ".adpc";
  return stream.str();
}

std::string manifest_filename(std::uint64_t version) {
  std::ostringstream stream;
  stream << "manifest_" << std::setw(10) << std::setfill('0') << version
         << ".json";
  return stream.str();
}

}  // namespace

DiskChunkStore::DiskChunkStore(std::filesystem::path directory)
    : directory_(std::move(directory)) {
  std::error_code error;
  std::filesystem::create_directories(directory_, error);
  if (error) {
    throw std::runtime_error("failed to create disk chunk directory: " +
                             error.message());
  }
  recover();
}

bool DiskChunkStore::append(std::shared_ptr<const Chunk> chunk) {
  if (!chunk) {
    return false;
  }
  const auto bytes = encode_chunk(*chunk);
  std::scoped_lock lock(mutex_);
  const auto path = chunk_path(chunk->id);
  if (std::filesystem::exists(path) || !write_atomic(path, bytes)) {
    return false;
  }
  if (snapshot_.chunks == 0U) {
    snapshot_.first_log_time_ns = chunk->min_log_time_ns;
    snapshot_.last_log_time_ns = chunk->max_log_time_ns;
  } else {
    snapshot_.first_log_time_ns =
        std::min(snapshot_.first_log_time_ns, chunk->min_log_time_ns);
    snapshot_.last_log_time_ns =
        std::max(snapshot_.last_log_time_ns, chunk->max_log_time_ns);
  }
  ++snapshot_.chunks;
  snapshot_.messages += chunk->messages.size();
  snapshot_.bytes += bytes.size();
  next_chunk_id_ = std::max(next_chunk_id_, chunk->id + 1U);
  if (!write_manifest_locked()) {
    ++snapshot_.manifest_failures;
  }
  return true;
}

std::vector<std::shared_ptr<const Chunk>> DiskChunkStore::chunks() const {
  std::scoped_lock lock(mutex_);
  std::vector<std::filesystem::path> paths;
  std::error_code error;
  for (std::filesystem::directory_iterator iterator(directory_, error), end;
       !error && iterator != end; iterator.increment(error)) {
    if (iterator->is_regular_file() &&
        iterator->path().extension() == ".adpc") {
      paths.push_back(iterator->path());
    }
  }
  std::sort(paths.begin(), paths.end());

  std::vector<std::shared_ptr<const Chunk>> output;
  output.reserve(paths.size());
  for (const auto& path : paths) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
      continue;
    }
    const auto size = input.tellg();
    if (size <= 0) {
      continue;
    }
    const auto byte_count = static_cast<std::uint64_t>(
        static_cast<std::streamoff>(size));
    if (byte_count > kMaximumChunkBytes) {
      continue;
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(byte_count));
    input.seekg(0);
    input.read(reinterpret_cast<char*>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
    auto chunk = std::make_shared<Chunk>();
    if (input && decode_chunk(bytes, *chunk)) {
      output.push_back(std::move(chunk));
    }
  }
  return output;
}

DiskChunkStore::Snapshot DiskChunkStore::snapshot() const {
  std::scoped_lock lock(mutex_);
  return snapshot_;
}

std::uint64_t DiskChunkStore::next_chunk_id() const {
  std::scoped_lock lock(mutex_);
  return next_chunk_id_;
}

const std::filesystem::path& DiskChunkStore::directory() const noexcept {
  return directory_;
}

std::vector<std::uint8_t> DiskChunkStore::encode_chunk(const Chunk& chunk) {
  std::vector<std::uint8_t> output;
  output.reserve(chunk.data.size() + chunk.messages.size() * 64U + 64U);
  append_integer(output, kMagic);
  append_integer(output, kVersion);
  append_integer(output, static_cast<std::uint16_t>(0));
  append_integer(output, chunk.id);
  append_integer(output, chunk.min_log_time_ns);
  append_integer(output, chunk.max_log_time_ns);
  append_integer(output, static_cast<std::uint64_t>(chunk.messages.size()));
  append_integer(output, static_cast<std::uint64_t>(chunk.data.size()));
  for (const auto& message : chunk.messages) {
    append_integer(output, static_cast<std::uint8_t>(message.sensor));
    append_integer(output, message.sequence);
    append_integer(output, message.sensor_time_ns);
    append_integer(output, message.log_time_ns);
    append_integer(output, message.offset);
    append_integer(output, message.record_bytes);
    append_integer(output, message.payload_bytes);
    append_integer(output, message.payload_crc32);
    append_integer(output, message.record_crc32);
  }
  output.insert(output.end(), chunk.data.begin(), chunk.data.end());
  append_integer(output, common::crc32(output));
  return output;
}

bool DiskChunkStore::decode_chunk(const std::vector<std::uint8_t>& bytes,
                                  Chunk& chunk) {
  if (bytes.size() < 4U || bytes.size() > kMaximumChunkBytes) {
    return false;
  }
  const auto content =
      std::span<const std::uint8_t>(bytes.data(), bytes.size() - 4U);
  Reader trailer(std::span<const std::uint8_t>(bytes.data() + bytes.size() - 4U,
                                               4U));
  std::uint32_t stored_crc = 0;
  if (!trailer.integer(stored_crc) || common::crc32(content) != stored_crc) {
    return false;
  }

  Reader reader(content);
  std::uint32_t magic = 0;
  std::uint16_t version = 0;
  std::uint16_t reserved = 0;
  std::uint64_t message_count = 0;
  std::uint64_t data_bytes = 0;
  Chunk decoded;
  if (!reader.integer(magic) || !reader.integer(version) ||
      !reader.integer(reserved) || !reader.integer(decoded.id) ||
      !reader.integer(decoded.min_log_time_ns) ||
      !reader.integer(decoded.max_log_time_ns) ||
      !reader.integer(message_count) || !reader.integer(data_bytes)) {
    return false;
  }
  if (magic != kMagic || version != kVersion || reserved != 0U ||
      message_count > kMaximumMessages || data_bytes > kMaximumChunkBytes) {
    return false;
  }
  decoded.messages.reserve(static_cast<std::size_t>(message_count));
  for (std::uint64_t index = 0; index < message_count; ++index) {
    std::uint8_t sensor = 0;
    MessageIndexEntry message;
    if (!reader.integer(sensor) || !reader.integer(message.sequence) ||
        !reader.integer(message.sensor_time_ns) ||
        !reader.integer(message.log_time_ns) ||
        !reader.integer(message.offset) ||
        !reader.integer(message.record_bytes) ||
        !reader.integer(message.payload_bytes) ||
        !reader.integer(message.payload_crc32) ||
        !reader.integer(message.record_crc32)) {
      return false;
    }
    if (sensor > static_cast<std::uint8_t>(common::SensorType::Imu)) {
      return false;
    }
    message.sensor = static_cast<common::SensorType>(sensor);
    decoded.messages.push_back(message);
  }
  if (data_bytes != reader.remaining() ||
      !reader.copy_bytes(static_cast<std::size_t>(data_bytes), decoded.data)) {
    return false;
  }
  for (const auto& message : decoded.messages) {
    if (message.offset > decoded.data.size() ||
        message.record_bytes > decoded.data.size() - message.offset) {
      return false;
    }
  }
  chunk = std::move(decoded);
  return true;
}

std::filesystem::path DiskChunkStore::chunk_path(std::uint64_t id) const {
  return directory_ / chunk_filename(id);
}

bool DiskChunkStore::write_atomic(
    const std::filesystem::path& final_path,
    const std::vector<std::uint8_t>& bytes) const {
  auto temporary = final_path;
  temporary += ".tmp";
  std::error_code error;
  std::filesystem::remove(temporary, error);
  error.clear();
  std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
  if (!output) {
    return false;
  }
  output.write(reinterpret_cast<const char*>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
  output.flush();
  const auto healthy = static_cast<bool>(output);
  output.close();
  if (!healthy) {
    std::filesystem::remove(temporary, error);
    return false;
  }
  std::filesystem::rename(temporary, final_path, error);
  if (error) {
    std::filesystem::remove(temporary, error);
    return false;
  }
  return true;
}

bool DiskChunkStore::write_manifest_locked() {
  std::ostringstream stream;
  stream << "{\n"
         << "  \"format\": \"adp-local-chunk\",\n"
         << "  \"version\": 1,\n"
         << "  \"chunks\": " << snapshot_.chunks << ",\n"
         << "  \"messages\": " << snapshot_.messages << ",\n"
         << "  \"bytes\": " << snapshot_.bytes << ",\n"
         << "  \"first_log_time_ns\": " << snapshot_.first_log_time_ns
         << ",\n"
         << "  \"last_log_time_ns\": " << snapshot_.last_log_time_ns << "\n"
         << "}\n";
  const auto text = stream.str();
  const std::vector<std::uint8_t> bytes(text.begin(), text.end());
  const auto path = directory_ / manifest_filename(++manifest_version_);
  return write_atomic(path, bytes);
}

void DiskChunkStore::recover() {
  std::vector<std::filesystem::path> chunk_paths;
  std::error_code error;
  for (std::filesystem::directory_iterator iterator(directory_, error), end;
       !error && iterator != end; iterator.increment(error)) {
    const auto path = iterator->path();
    if (!iterator->is_regular_file()) {
      continue;
    }
    if (path.extension() == ".adpc") {
      chunk_paths.push_back(path);
    } else if (path.extension() == ".json" &&
               path.filename().string().starts_with("manifest_")) {
      const auto stem = path.stem().string();
      try {
        manifest_version_ =
            std::max(manifest_version_, std::stoull(stem.substr(9U)));
      } catch (const std::exception&) {
      }
    }
  }
  std::sort(chunk_paths.begin(), chunk_paths.end());
  for (const auto& path : chunk_paths) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
      ++snapshot_.invalid_files;
      continue;
    }
    const auto size = input.tellg();
    if (size <= 0) {
      ++snapshot_.invalid_files;
      continue;
    }
    const auto byte_count = static_cast<std::uint64_t>(
        static_cast<std::streamoff>(size));
    if (byte_count > kMaximumChunkBytes) {
      ++snapshot_.invalid_files;
      continue;
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(byte_count));
    input.seekg(0);
    input.read(reinterpret_cast<char*>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
    Chunk chunk;
    if (!input || !decode_chunk(bytes, chunk)) {
      ++snapshot_.invalid_files;
      continue;
    }
    if (snapshot_.chunks == 0U) {
      snapshot_.first_log_time_ns = chunk.min_log_time_ns;
      snapshot_.last_log_time_ns = chunk.max_log_time_ns;
    } else {
      snapshot_.first_log_time_ns =
          std::min(snapshot_.first_log_time_ns, chunk.min_log_time_ns);
      snapshot_.last_log_time_ns =
          std::max(snapshot_.last_log_time_ns, chunk.max_log_time_ns);
    }
    ++snapshot_.chunks;
    snapshot_.messages += chunk.messages.size();
    snapshot_.bytes += bytes.size();
    next_chunk_id_ = std::max(next_chunk_id_, chunk.id + 1U);
  }
}

CompositeChunkSink::CompositeChunkSink(std::vector<ChunkSink*> sinks)
    : sinks_(std::move(sinks)) {
  if (sinks_.empty() ||
      std::any_of(sinks_.begin(), sinks_.end(),
                  [](const ChunkSink* sink) { return sink == nullptr; })) {
    throw std::invalid_argument("composite chunk sink requires valid sinks");
  }
}

bool CompositeChunkSink::append(std::shared_ptr<const Chunk> chunk) {
  bool accepted = true;
  for (auto* sink : sinks_) {
    accepted = sink->append(chunk) && accepted;
  }
  return accepted;
}

}  // namespace adp::storage
