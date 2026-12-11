#pragma once

#include <cstdint>
#include <span>

namespace adp::common {

[[nodiscard]] std::uint32_t crc32(std::span<const std::uint8_t> bytes) noexcept;

}  // namespace adp::common
