#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace srf_engine::i18n {

using Language = std::string;  // 파일 이름: "en" · "ko"
[[nodiscard]] std::vector<Language> languages();  // 표가 있는 것 모두 (가나다순)

// flag (--lang) > chosen (앱이 기억한 것) > LC_ALL · LC_MESSAGES · LANG > 영어
[[nodiscard]] Language choose_language(std::string_view flag = {}, std::string_view chosen = {});
void set_language(const Language& language);  // main 의 처음에, 그리고 도중에 바꿀 때 (그 뒤의 tr 부터 그 언어다). 부르지 않거나 그 언어의 글이 없으면 영어 (default.yaml). 나중에 그 언어의 폴더가 들어오면 (i18n::add_folder) 그때부터 그 언어
[[nodiscard]] Language language();

}  // namespace srf_engine::i18n
