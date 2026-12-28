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
// 잘못 친 이름에 가장 가까운 것 (고칠 글자가 셋에 하나 이하일 때만, 없으면 빈 글): "혹시 mass?"
std::string closest(const std::string& word, const std::vector<std::string>& names);
// 잘못 적은 비밀키가 오류 글에 나오지 않게: "secret_key:" 의 뒤와 열쇠 꼴의 덩이 (base64 44 글자) 를 <hidden> 으로. 공개키도 가려지니 공개키를 보여야 하는 글에는 쓰지 않는다
std::string hide_keys(std::string text);
// 경로를 적는 자리의 글: hide_keys 에 더해, 끝의 43 글자가 모두 base64 면 가린다 — '=' 를 빼고 옮긴 비밀키다. 다른 글에 쓰면 긴 경로까지 가려진다
std::string hide_keys_in_path(std::string path);

}  // namespace srf_engine::strings
