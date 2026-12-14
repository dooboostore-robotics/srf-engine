#include "srf_engine/util/base64.hpp"

namespace srf_engine::base64 {

namespace {
constexpr char kTable[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
}  // namespace

std::string encode(const std::uint8_t* data, std::size_t size) {
  std::string out;
  out.reserve((size + 2U) / 3U * 4U);
  for (std::size_t i = 0; i < size; i += 3U) {
    const unsigned a = data[i];
    const unsigned b = i + 1U < size ? data[i + 1U] : 0U;
    const unsigned c = i + 2U < size ? data[i + 2U] : 0U;
    out.push_back(kTable[a >> 2U]);
    out.push_back(kTable[((a & 0x03U) << 4U) | (b >> 4U)]);
    out.push_back(i + 1U < size ? kTable[((b & 0x0FU) << 2U) | (c >> 6U)] : '=');
    out.push_back(i + 2U < size ? kTable[c & 0x3FU] : '=');
  }
  return out;
}

std::optional<std::vector<std::uint8_t>> decode(std::string_view text) {
  std::vector<std::uint8_t> out;
  out.reserve(text.size() * 3 / 4);
  unsigned buffer = 0;
  int bits = 0;
  for (const char ch : text) {
    if (ch == '=' || ch == ' ' || ch == '\n' || ch == '\r' || ch == '\t') continue;
    int value = -1;
    if (ch >= 'A' && ch <= 'Z') value = ch - 'A';
    else if (ch >= 'a' && ch <= 'z') value = ch - 'a' + 26;
    else if (ch >= '0' && ch <= '9') value = ch - '0' + 52;
    else if (ch == '+') value = 62;
    else if (ch == '/') value = 63;
    if (value < 0) return std::nullopt;
    buffer = (buffer << 6U) | static_cast<unsigned>(value);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<std::uint8_t>((buffer >> static_cast<unsigned>(bits)) & 0xFFU));
    }
  }
  return out;
}

}  // namespace srf_engine::base64
