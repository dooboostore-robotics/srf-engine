#pragma once

#include <string>
#include <string_view>

#include "srf_engine/util/i18n/language.hpp"

namespace srf_engine::i18n {

// 두 글이 같은 값들을 같은 타입으로 받는가 (%1$s 로 차례만 바꾼 것은 같다)
[[nodiscard]] bool same_placeholders(std::string_view a, std::string_view b);

// srf_engine_translations 이 만든 소스가 부른다: 글은 프로그램이 끝날 때까지 살아야 한다
bool add_file(const char* repo, const char* file, const char* yaml);  // artifacts/lang/<file>
[[nodiscard]] std::string table_json(const Language& language);       // 모든 레포의 표를 합친 것 {키: 글} (웹이 받아 간다)

}  // namespace srf_engine::i18n
