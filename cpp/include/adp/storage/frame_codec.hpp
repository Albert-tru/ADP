#pragma once

#include "adp/common/frame_envelope.hpp"

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace adp::storage {

class FrameCodec {
 public:
  static constexpr std::uint16_t kVersion = 1;

  [[nodiscard]] static std::vector<std::uint8_t> encode(
      const common::FrameEnvelope& envelope);

  [[nodiscard]] static bool decode(std::span<const std::uint8_t> bytes,
                                   common::FrameEnvelope& envelope,
                                   std::string* error = nullptr);
};

}  // namespace adp::storage
