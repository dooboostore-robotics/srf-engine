#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace srf_engine::base64 {

// RFC 4648 표준 알파벳, '=' 채움.
std::string encode(const std::uint8_t* data, std::size_t size);
inline std::string encode(const std::vector<std::uint8_t>& data) { return encode(data.data(), data.size()); }
// 잘못된 글자가 있으면 nullopt. 공백·줄바꿈은 건너뛴다.
std::optional<std::vector<std::uint8_t>> decode(std::string_view text);

}  // namespace srf_engine::base64
