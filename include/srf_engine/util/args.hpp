#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace srf_engine {

// 실행 인자: `--name value`, `--name=value`, `--flag`, 위치 인자. 읽은 이름을 기억해 모르는 인자를 알려 준다.
// 값 없는 플래그를 생성자에 알려 주면 positional() 이 플래그 뒤 인자를 값으로 오해하지 않는다.
//   srf_engine::Args args(argc, argv);
//   const int port = args.get("--port", 9000);
//   const bool headless = args.flag("--headless");
//   if (args.help()) { ...; return 0; }
//   for (const auto& bad : args.unknown()) ...
// 숫자가 아닌 값은 std::invalid_argument ("--port 값이 숫자가 아니다: abc").
class Args {
 public:
  Args(int argc, const char* const* argv, std::set<std::string> flags = {});
  // 하위 명령용: 이미 잘라 낸 인자들 (예: `srf bag record ...` 의 record 뒤)
  explicit Args(std::vector<std::string> args, std::set<std::string> flags = {}, std::string program = {});

  [[nodiscard]] bool flag(std::string_view name) const;
  [[nodiscard]] std::optional<std::string> value(std::string_view name) const;
  // 되풀이한 옵션의 값 모두 (--app pak --app '/pa2.*/'). 쉼표로 나누지 않는다
  [[nodiscard]] std::vector<std::string> values(std::string_view name) const;
  [[nodiscard]] std::string get(std::string_view name, const std::string& fallback) const;
  [[nodiscard]] std::string get(std::string_view name, const char* fallback = "") const { return get(name, std::string(fallback)); }
  [[nodiscard]] int get(std::string_view name, int fallback) const;
  [[nodiscard]] std::uint32_t get(std::string_view name, std::uint32_t fallback) const;
  [[nodiscard]] double get(std::string_view name, double fallback) const;
  // "1,2,3" 같은 숫자 목록 (sep 로 구분, 예: --size 640,480 · --camera 424x240). 없으면 nullopt
  [[nodiscard]] std::optional<std::vector<double>> numbers(std::string_view name, char sep = ',') const;
  [[nodiscard]] bool help() const;  // -h / --help
  // '-' 로 시작하지 않는 인자 (옵션의 값은 뺀다: 알린 플래그가 아닌 '-…' 바로 뒤 인자는 값으로 본다)
  [[nodiscard]] std::vector<std::string> positional() const;
  [[nodiscard]] std::vector<std::string> unknown() const;  // 아무도 읽지 않은 '-…' 인자 ('=' 뒤는 뺀다)
  // 도움말 (usage) 에 없는 '--…' 인자의 이름 ('=' 뒤는 뺀다). 값을 읽기 전에 볼 수 있다: 읽는 곳이 흩어진 프로그램이 모르는 옵션으로 문을 열거나 붙기 전에 멈추게
  [[nodiscard]] std::vector<std::string> not_in(std::string_view usage) const;
  [[nodiscard]] const std::string& program() const { return program_; }

 private:
  std::string program_;
  std::vector<std::string> args_;
  std::set<std::string> flags_;
  mutable std::set<std::size_t> used_;
  mutable std::set<std::size_t> flags_used_;  // flag() 로 읽은 인자 (값을 갖지 않는다)
};

}  // namespace srf_engine
