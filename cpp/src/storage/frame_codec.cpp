#include "adp/storage/frame_codec.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

namespace adp::storage {
namespace {

constexpr std::uint32_t kMagic = 0x31465041U;  // "APF1" in little endian.
constexpr std::size_t kMaximumStringBytes = 64U * 1024U;
constexpr std::size_t kMaximumPayloadBytes = 512U * 1024U * 1024U;

enum class DescriptorTag : std::uint8_t {
  Camera = 1,
  Lidar = 2,
  Imu = 3,
};

template <typename T>
using Unsigned = std::make_unsigned_t<T>;

template <typename T>
void append_integer(std::vector<std::uint8_t>& output, T value) {
  static_assert(std::is_integral_v<T>);
  auto bits = std::bit_cast<Unsigned<T>>(value);
  for (std::size_t index = 0; index < sizeof(T); ++index) {
    output.push_back(static_cast<std::uint8_t>((bits >> (index * 8U)) & 0xFFU));
  }
}

void append_string(std::vector<std::uint8_t>& output, const std::string& value) {
  append_integer(output, static_cast<std::uint32_t>(value.size()));
  output.insert(output.end(), value.begin(), value.end());
}

class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

  template <typename T>
  [[nodiscard]] bool integer(T& value) {
    static_assert(std::is_integral_v<T>);
    if (remaining() < sizeof(T)) {
      return fail("truncated integer");
    }
    Unsigned<T> bits = 0;
    for (std::size_t index = 0; index < sizeof(T); ++index) {
      bits |= static_cast<Unsigned<T>>(bytes_[offset_ + index]) << (index * 8U);
    }
    value = std::bit_cast<T>(bits);
    offset_ += sizeof(T);
    return true;
  }

  [[nodiscard]] bool string(std::string& value) {
    std::uint32_t size = 0;
    if (!integer(size)) {
      return false;
    }
    if (size > kMaximumStringBytes || remaining() < size) {
      return fail("invalid string length");
    }
    const auto* first = reinterpret_cast<const char*>(bytes_.data() + offset_);
    value.assign(first, first + size);
    offset_ += size;
    return true;
  }

  [[nodiscard]] bool payload(std::vector<std::uint8_t>& value) {
    std::uint64_t size = 0;
    if (!integer(size)) {
      return false;
    }
    if (size > kMaximumPayloadBytes || size > remaining()) {
      return fail("invalid payload length");
    }
    const auto count = static_cast<std::size_t>(size);
    value.assign(bytes_.begin() + static_cast<std::ptrdiff_t>(offset_),
                 bytes_.begin() + static_cast<std::ptrdiff_t>(offset_ + count));
    offset_ += count;
    return true;
  }

  [[nodiscard]] bool finished() const noexcept { return offset_ == bytes_.size(); }
  [[nodiscard]] std::string error() const { return error_; }

 private:
  [[nodiscard]] std::size_t remaining() const noexcept {
    return bytes_.size() - offset_;
  }

  bool fail(std::string message) {
    if (error_.empty()) {
      error_ = std::move(message);
    }
    return false;
  }

  std::span<const std::uint8_t> bytes_;
  std::size_t offset_{0};
  std::string error_;
};

void set_error(std::string* error, std::string message) {
  if (error != nullptr) {
    *error = std::move(message);
  }
}

}  // namespace

std::vector<std::uint8_t> FrameCodec::encode(
    const common::FrameEnvelope& envelope) {
  std::vector<std::uint8_t> output;
  output.reserve(envelope.payload.size() + 160U);
  append_integer(output, kMagic);
  append_integer(output, kVersion);
  append_integer(output, static_cast<std::uint8_t>(envelope.sensor));

  const auto descriptor_tag = std::visit(
      [](const auto& descriptor) -> DescriptorTag {
        using Descriptor = std::decay_t<decltype(descriptor)>;
        if constexpr (std::is_same_v<Descriptor, common::CameraDescriptor>) {
          return DescriptorTag::Camera;
        } else if constexpr (std::is_same_v<Descriptor,
                                            common::LidarDescriptor>) {
          return DescriptorTag::Lidar;
        } else {
          return DescriptorTag::Imu;
        }
      },
      envelope.descriptor);
  append_integer(output, static_cast<std::uint8_t>(descriptor_tag));
  append_integer(output, static_cast<std::uint32_t>(envelope.fault_flags));
  append_integer(output, envelope.sequence);
  append_integer(output, envelope.sensor_time_ns);
  append_integer(output, envelope.publish_monotonic_ns);
  append_integer(output, envelope.log_time_ns);
  append_integer(output, envelope.write_time_ns);
  append_integer(output, envelope.payload_crc32);
  append_string(output, envelope.schema_id);
  append_string(output, envelope.topic);

  std::visit(
      [&](const auto& descriptor) {
        using Descriptor = std::decay_t<decltype(descriptor)>;
        if constexpr (std::is_same_v<Descriptor, common::CameraDescriptor>) {
          append_integer(output, descriptor.width);
          append_integer(output, descriptor.height);
          append_integer(output, descriptor.step);
          append_string(output, descriptor.encoding);
        } else if constexpr (std::is_same_v<Descriptor,
                                            common::LidarDescriptor>) {
          append_integer(output, descriptor.point_count);
          append_integer(output, descriptor.point_stride_bytes);
          append_string(output, descriptor.fields);
        } else {
          append_integer(output, descriptor.field_count);
          append_string(output, descriptor.scalar_type);
        }
      },
      envelope.descriptor);

  append_integer(output, static_cast<std::uint64_t>(envelope.payload.size()));
  output.insert(output.end(), envelope.payload.begin(), envelope.payload.end());
  return output;
}

bool FrameCodec::decode(std::span<const std::uint8_t> bytes,
                        common::FrameEnvelope& envelope, std::string* error) {
  Reader reader(bytes);
  std::uint32_t magic = 0;
  std::uint16_t version = 0;
  std::uint8_t sensor = 0;
  std::uint8_t descriptor_tag = 0;
  std::uint32_t fault_flags = 0;
  if (!reader.integer(magic) || !reader.integer(version) ||
      !reader.integer(sensor) || !reader.integer(descriptor_tag) ||
      !reader.integer(fault_flags)) {
    set_error(error, reader.error());
    return false;
  }
  if (magic != kMagic) {
    set_error(error, "invalid frame magic");
    return false;
  }
  if (version != kVersion) {
    set_error(error, "unsupported frame version");
    return false;
  }
  if (sensor > static_cast<std::uint8_t>(common::SensorType::Imu)) {
    set_error(error, "invalid sensor type");
    return false;
  }

  common::FrameEnvelope decoded;
  decoded.sensor = static_cast<common::SensorType>(sensor);
  decoded.fault_flags = static_cast<common::FaultFlag>(fault_flags);
  if (!reader.integer(decoded.sequence) ||
      !reader.integer(decoded.sensor_time_ns) ||
      !reader.integer(decoded.publish_monotonic_ns) ||
      !reader.integer(decoded.log_time_ns) ||
      !reader.integer(decoded.write_time_ns) ||
      !reader.integer(decoded.payload_crc32) ||
      !reader.string(decoded.schema_id) || !reader.string(decoded.topic)) {
    set_error(error, reader.error());
    return false;
  }

  switch (static_cast<DescriptorTag>(descriptor_tag)) {
    case DescriptorTag::Camera: {
      common::CameraDescriptor descriptor;
      if (!reader.integer(descriptor.width) ||
          !reader.integer(descriptor.height) ||
          !reader.integer(descriptor.step) ||
          !reader.string(descriptor.encoding)) {
        set_error(error, reader.error());
        return false;
      }
      decoded.descriptor = std::move(descriptor);
      break;
    }
    case DescriptorTag::Lidar: {
      common::LidarDescriptor descriptor;
      if (!reader.integer(descriptor.point_count) ||
          !reader.integer(descriptor.point_stride_bytes) ||
          !reader.string(descriptor.fields)) {
        set_error(error, reader.error());
        return false;
      }
      decoded.descriptor = std::move(descriptor);
      break;
    }
    case DescriptorTag::Imu: {
      common::ImuDescriptor descriptor;
      if (!reader.integer(descriptor.field_count) ||
          !reader.string(descriptor.scalar_type)) {
        set_error(error, reader.error());
        return false;
      }
      decoded.descriptor = std::move(descriptor);
      break;
    }
    default:
      set_error(error, "invalid descriptor tag");
      return false;
  }

  if (!reader.payload(decoded.payload)) {
    set_error(error, reader.error());
    return false;
  }
  if (!reader.finished()) {
    set_error(error, "trailing frame bytes");
    return false;
  }
  envelope = std::move(decoded);
  return true;
}

}  // namespace adp::storage
