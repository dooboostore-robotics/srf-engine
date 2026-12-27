#pragma once

#include <initializer_list>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

// 사람에게 보이는 글. 코드에는 키를 쓰고, 글은 레포마다 artifacts/lang/ 에 둔다 (파일 이름 = 언어):
//   default.yaml   translation: {"srf.bag.recorded": "Recorded %d messages"}                       원문 (영어)
//   en.yaml        extends: ./default.yaml
//   ko.yaml        extends: ./default.yaml, translation: {"srf.bag.recorded": "메시지 %d개를 녹화했다"}      빠진 글은 원문으로 나온다
//   text("srf.bag.recorded", count)      값을 넣은 글. 자리표는 printf 의 것 (%2$s = 둘째 값). 값의 타입은 넘긴 것을 따르므로 %d 하나로 모든 정수가 된다
//   tr("srf.bag.pause")                  글 그대로
// 표는 CMake 의 srf_engine_translations(<타깃>) 이 프로그램 안에 넣는다. 표에 없는 키는 키가 그대로 나온다 (tools/check_translations.py 가 잡는다).
// 로그는 옮기지 않는다: 영어로 바로 쓴다. 남는 것 (rosout, 녹화, 서비스의 답) 은 원문이다.
namespace srf_engine::i18n {

using Language = std::string;  // 파일 이름: "en" · "ko"
[[nodiscard]] std::vector<Language> languages();  // 표가 있는 것 모두 (가나다순)

// flag (--lang, 모르는 언어는 std::invalid_argument) > chosen (앱이 기억한 것) > LC_ALL · LC_MESSAGES · LANG > 영어
[[nodiscard]] Language choose_language(std::string_view flag = {}, std::string_view chosen = {});
void set_language(const Language& language);  // main 의 처음에, 그리고 도중에 바꿀 때 (그 뒤의 tr 부터 그 언어다). 부르지 않으면 영어
[[nodiscard]] Language language();

// 사는 동안 이 스레드의 글만 그 언어로: 웹 게이트웨이가 브라우저의 언어로 답할 때
class InLanguage {
 public:
  explicit InLanguage(const Language& language);
  ~InLanguage();
  InLanguage(const InLanguage&) = delete;
  InLanguage& operator=(const InLanguage&) = delete;
};

// format_arg: printf(tr("키"), 값) 이면 컴파일러가 경고한다 (키에는 자리표가 없다) — text 를 쓴다. 잠그지 않는다. 돌려준 글은 프로그램이 끝날 때까지 산다
[[nodiscard, gnu::format_arg(1)]] const char* tr(const char* key);

// 원문 (영어): 다른 App 에 보내거나 이름으로 쓰는 글. 보여 주는 쪽이 tr(받은 원문) 으로 옮긴다
[[nodiscard]] const char* english(const char* key);
constexpr const char* tr_later(const char* key) { return key; }  // 이 프로그램의 표 (배열 · constexpr) 에 적어 두고 나중에 tr 할 키: 검사기가 찾게

// 글에 넣는 값 하나
struct Value {
  enum class Kind { Signed, Unsigned, Real, Text, Pointer } kind;
  long long integer = 0;
  unsigned long long natural = 0;  // 정수면 그 크기 그대로의 비트 (%x)
  double real = 0.0;
  std::string_view words;
  const void* pointer = nullptr;

  template <class T>
  Value(const T& value) {  // NOLINT(google-explicit-constructor)
    if constexpr (std::is_floating_point_v<T>) kind = Kind::Real, real = static_cast<double>(value);
    else if constexpr (std::is_enum_v<T>) *this = Value(static_cast<std::underlying_type_t<T>>(value));
    else if constexpr (std::is_same_v<T, bool>) *this = Value(static_cast<int>(value));
    else if constexpr (std::is_integral_v<T>) {
      kind = std::is_signed_v<T> ? Kind::Signed : Kind::Unsigned;
      integer = static_cast<long long>(value);
      natural = static_cast<unsigned long long>(static_cast<std::make_unsigned_t<T>>(value));
    } else if constexpr (std::is_convertible_v<const T&, const char*>) {
      const char* text = value;
      kind = Kind::Text, words = text == nullptr ? "(null)" : text;
    } else if constexpr (std::is_convertible_v<const T&, std::string_view>) kind = Kind::Text, words = value;
    else kind = Kind::Pointer, pointer = static_cast<const void*>(value);
  }
};
[[nodiscard]] std::string fill(std::string_view format, std::initializer_list<Value> values);  // 자리표에 값을 넣는다. 값이 모자란 자리표는 그대로 둔다

template <class... Values>
[[nodiscard]] std::string text(const char* key, const Values&... values) {
  return fill(tr(key), {Value(values)...});
}

// 라이브러리가 던지는 오류: what() 은 영어 (로그 · 서비스의 답), 화면에는 local_message(error)
//   throw Error("srf.bag.cannot_open", path)  ·  다른 타입이면 throw ErrorOf<std::invalid_argument>("…")  (그 타입으로 잡힌다)
struct Both {
  std::string english, local;
};
template <class... Values>
[[nodiscard]] Both both(const char* key, const Values&... values) {
  return {fill(english(key), {Value(values)...}), text(key, values...)};
}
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
  template <class... Values>
  explicit ErrorOf(const char* key, const Values&... values) : ErrorOf(both(key, values...)) {}
  [[nodiscard]] const char* what() const noexcept override { return text_.english.c_str(); }
};
using Error = ErrorOf<std::runtime_error>;
[[nodiscard]] std::string local_message(const std::exception& error);

// 두 글이 같은 값들을 같은 타입으로 받는가 (%1$s 로 차례만 바꾼 것은 같다)
[[nodiscard]] bool same_placeholders(std::string_view a, std::string_view b);

// srf_engine_translations 이 만든 소스가 부른다: 글은 프로그램이 끝날 때까지 살아야 한다
bool add_file(const char* repo, const char* file, const char* yaml);  // artifacts/lang/<file>
[[nodiscard]] std::string table_json(const Language& language);       // 모든 레포의 표를 합친 것 {키: 글} (웹이 받아 간다)

}  // namespace srf_engine::i18n
