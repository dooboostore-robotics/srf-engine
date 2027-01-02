#pragma once

#include <string>
#include <string_view>

#include "srf_engine/util/i18n/language.hpp"

namespace srf_engine::i18n {

// 두 글이 같은 값들을 같은 타입으로 받는가 (%1$s 로 차례만 바꾼 것은 같다)
[[nodiscard]] bool same_placeholders(std::string_view a, std::string_view b);

// srf_engine_translations 이 만든 소스가 부른다: 글은 프로그램이 끝날 때까지 살아야 한다
bool add_file(const char* repo, const char* file, const char* yaml);  // configs/lang/<file>
// 폴더의 글 (default.yaml · ko.yaml …) 을 도는 중에 읽어 더한다. 같은 키는 나중에 더한 것이 이기고, 같은 폴더를 다시 주면 아무 일도 없다. default.yaml 이 없으면 stderr 에 적고 그냥 간다
//   부르는 곳: App 의 Options::lang (app.yaml 의 lang:), viz 플러그인의 host.add_lang(). 더한 뒤에 부른 tr 부터 그 글이다
void add_folder(const std::string& path);
[[nodiscard]] std::string table_json(const Language& language);       // 모든 레포의 표를 합친 것 {키: 글} (웹이 받아 간다)

}  // namespace srf_engine::i18n
