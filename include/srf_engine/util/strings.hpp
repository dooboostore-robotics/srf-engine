#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace srf_engine::strings {

// 앞뒤 공백(스페이스·탭·줄바꿈) 제거
std::string trim(std::string_view text);
// ASCII 만 소문자로 (UTF-8 한글은 그대로)
std::string lower(std::string_view text);
// sep 로 자른다 (빈 조각도 남긴다)
std::vector<std::string> split(std::string_view text, char sep);
// 따옴표('…' 또는 "…")로 감싸였으면 벗긴다
std::string unquote(std::string_view text);
// 소수점 아래 digits 자리 고정 ("%.3f"). 진단 값·사람이 읽는 메시지용.
std::string fixed(double value, int digits = 3);
// 문자열 전체가 숫자일 때만 값 (앞뒤 공백 허용, 남는 글자가 있으면 nullopt)
std::optional<long long> to_int(std::string_view text);
std::optional<double> to_double(std::string_view text);

}  // namespace srf_engine::strings
