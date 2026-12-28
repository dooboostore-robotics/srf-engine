#include "srf_engine/util/strings.hpp"

#include <algorithm>
#include <numeric>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace srf_engine::strings {

std::string trim(std::string_view text) {
  const auto space = [](unsigned char c) { return std::isspace(c) != 0; };
  std::size_t begin = 0, end = text.size();
  while (begin < end && space(static_cast<unsigned char>(text[begin]))) ++begin;
  while (end > begin && space(static_cast<unsigned char>(text[end - 1]))) --end;
  return std::string(text.substr(begin, end - begin));
}

std::string lower(std::string_view text) {
  std::string out(text);
  std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
    return c < 0x80 ? static_cast<char>(std::tolower(c)) : static_cast<char>(c);
  });
  return out;
}

std::vector<std::string> split(std::string_view text, char sep) {
  std::vector<std::string> out;
  std::size_t start = 0;
  while (true) {
    const auto at = text.find(sep, start);
    out.emplace_back(text.substr(start, at == std::string_view::npos ? std::string_view::npos : at - start));
    if (at == std::string_view::npos) return out;
    start = at + 1;
  }
}

std::string unquote(std::string_view text) {
  if (text.size() >= 2 && ((text.front() == '"' && text.back() == '"') || (text.front() == '\'' && text.back() == '\''))) {
    return std::string(text.substr(1, text.size() - 2));
  }
  return std::string(text);
}

std::string fixed(double value, int digits) {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
  return buffer;
}

std::optional<long long> to_int(std::string_view text) {
  const std::string t = trim(text);
  if (t.empty()) return std::nullopt;
  char* end = nullptr;
  errno = 0;
  const long long value = std::strtoll(t.c_str(), &end, 10);
  if (errno != 0 || *end != '\0') return std::nullopt;
  return value;
}

std::optional<double> to_double(std::string_view text) {
  const std::string t = trim(text);
  if (t.empty()) return std::nullopt;
  char* end = nullptr;
  const double value = std::strtod(t.c_str(), &end);
  if (*end != '\0' || !std::isfinite(value)) return std::nullopt;
  return value;
}

std::string closest(const std::string& word, const std::vector<std::string>& names) {
  std::string best;
  std::size_t least = std::max<std::size_t>(1, word.size() / 3) + 1;
  for (const auto& name : names) {
    std::vector<std::size_t> row(name.size() + 1);  // 고칠 글자 수 (넣기 · 빼기 · 바꾸기)
    std::iota(row.begin(), row.end(), std::size_t{0});
    for (std::size_t i = 1; i <= word.size(); ++i) {
      std::size_t before = row[0]++;
      for (std::size_t j = 1; j <= name.size(); ++j) {
        const std::size_t change = before + (word[i - 1] == name[j - 1] ? 0 : 1);
        before = row[j];
        row[j] = std::min({row[j] + 1, row[j - 1] + 1, change});
      }
    }
    if (row.back() < least) least = row.back(), best = name;
  }
  return best;
}

namespace {
constexpr std::string_view kHidden = "<hidden>";
bool in_key(char c) { return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '+' || c == '/'; }  // base64
}  // namespace

std::string hide_keys_in_path(std::string path) {
  constexpr std::size_t kSize = 43;  // 32 바이트의 base64 에서 '=' 를 뺀 것
  if (path.size() >= kSize && std::all_of(path.end() - kSize, path.end(), in_key)) path.replace(path.size() - kSize, kSize, kHidden);
  return hide_keys(std::move(path));
}

std::string hide_keys(std::string text) {
  constexpr std::string_view kSecret = "secret_key:";
  if (const auto at = text.find(kSecret); at != std::string::npos) text.replace(at + kSecret.size(), std::string::npos, kHidden);
  std::size_t run = 0;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (in_key(c)) {
      ++run;
      continue;
    }
    if (c == '=' && run >= 40) {  // 43 이 아니라 40: 경로를 다듬으며 "//" 가 하나로 준 것도
      const std::size_t size = std::min<std::size_t>(run, 43);
      text.replace(i - size, size + 1, kHidden);
      i += kHidden.size() - size - 1;
    }
    run = 0;
  }
  return text;
}

}  // namespace srf_engine::strings
