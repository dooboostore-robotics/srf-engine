#pragma once

#include <bit>

namespace srf_engine::net {

// 와이어 형식은 little-endian 고정. little-endian 기기(x86, ARM)에서는 memcpy 한 번으로 쓰고 읽는다.
inline constexpr bool kLittleEndianHost = std::endian::native == std::endian::little;

}  // namespace srf_engine::net
