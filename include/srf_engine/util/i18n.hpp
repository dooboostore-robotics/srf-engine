#pragma once

#include <cstdarg>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// 사람에게 보이는 글의 번역. 소스에는 영어를 쓰고, 다른 언어는 레포마다 lang/<언어>.json 의 표 하나 (영어 → 그 언어) 에 둔다.
//   std::printf(tr("Recorded %d messages\n"), count);          lang/ko.json: "Recorded %d messages\n": "메시지 %d개를 녹화했다\n"
//   tr("Resume", "playback")                                    같은 영어가 자리마다 다를 때: "playback|Resume": "이어서 재생"
//   자리 바꾸기는 printf 의 것: "%2$s: %1$s"
// 표는 CMake 의 srf_engine_translations(<타깃>) 이 넣는다. 표에 없는 글, 자리표 (%d …) 가 원문과 다른 번역은 영어로 나온다.
// 토픽 · 남는 것 (rosout, 녹화, 서비스의 답) 은 영어 그대로 두고 화면에 찍을 때만 옮긴다. 토픽 · 옵션 · 파일 · 타입 이름과 프로그램이 읽는 출력은 옮기지 않는다.
namespace srf_engine::i18n {

enum class Language { English, Korean };

// flag (--lang ko|en, 다른 값은 std::invalid_argument) > chosen (앱이 기억한 것) > LC_ALL · LC_MESSAGES · LANG > 영어
[[nodiscard]] Language choose_language(std::string_view flag = {}, std::string_view chosen = {});
void set_language(Language language);  // main 의 처음에 한 번. 부르지 않으면 영어
[[nodiscard]] Language language();
[[nodiscard]] std::string_view code(Language language);  // "en" · "ko"

// 사는 동안 이 스레드의 글만 그 언어로: 웹 게이트웨이가 브라우저의 언어로 답할 때
class InLanguage {
 public:
  explicit InLanguage(Language language);
  ~InLanguage();
  InLanguage(const InLanguage&) = delete;
  InLanguage& operator=(const InLanguage&) = delete;
};

// 잠그지 않는다. 돌려준 글은 프로그램이 끝날 때까지 산다 (영어면 받은 것 그대로)
[[nodiscard, gnu::format_arg(1)]] const char* tr(const char* text);
[[nodiscard, gnu::format_arg(1)]] const char* tr(const char* text, const char* context);

constexpr const char* tr_later(const char* text) { return text; }  // 표 (배열 · constexpr) 에 적어 두고 나중에 tr 할 글: 검사기가 찾게
[[nodiscard, gnu::format(printf, 1, 2)]] std::string text(const char* format, ...);  // 옮긴 형식에 값을 넣은 글

// 라이브러리가 던지는 오류: what() 은 영어 (로그 · 서비스의 답), 화면에는 local_message(error)
//   throw Error("cannot open: %s", path)  ·  다른 타입이면 throw ErrorOf<std::invalid_argument>("…")  (그 타입으로 잡힌다)
struct Both {
  std::string english, local;
};
[[nodiscard]] Both both(const char* format, va_list args);
class LocalText {
 public:
  virtual ~LocalText() = default;
  [[nodiscard]] const std::string& local() const { return text_.local; }

 protected:
  explicit LocalText(Both text) : text_(std::move(text)) {}
  Both text_;
};
template <class Base>
class ErrorOf : public Base, public LocalText {
 public:
  explicit ErrorOf(Both text) : Base(std::string()), LocalText(std::move(text)) {}
  [[gnu::format(printf, 2, 3)]] explicit ErrorOf(const char* format, ...) : Base(std::string()), LocalText({}) {
    va_list args;
    va_start(args, format);
    text_ = both(format, args);
    va_end(args);
  }
  [[nodiscard]] const char* what() const noexcept override { return text_.english.c_str(); }
};
using Error = ErrorOf<std::runtime_error>;
[[nodiscard]] std::string local_message(const std::exception& error);

// 두 글이 같은 값들을 같은 타입으로 받는가 (%1$s 로 차례만 바꾼 것은 같다)
[[nodiscard]] bool same_placeholders(std::string_view a, std::string_view b);

// srf_engine_translations 이 만든 소스가 부른다: 두 글은 프로그램이 끝날 때까지 살아야 한다
bool add_table(const char* language, const char* json);
[[nodiscard]] std::string table_json(Language language);  // 모든 라이브러리의 표를 합친 것 (웹이 받아 간다)

}  // namespace srf_engine::i18n
