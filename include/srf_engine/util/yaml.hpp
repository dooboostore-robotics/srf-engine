#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

#include "srf_engine/util/json.hpp"

namespace srf_engine::yaml {

// YAML 부분집합 → Json 트리. 지도(map.yaml)·지도 마커(markers.yaml)·설정 파일이 같이 쓴다.
//   지원: 블록 맵(key: value), 블록 목록(- 값 / - key: value …), 흐름 표기 [a, b] {k: v} (중첩 가능),
//         "…"·'…' 문자열, 숫자, true/false, null/~, # 주석 (줄 처음 또는 공백 뒤).
//   미지원(오류): 여러 줄 문자열(| >), 앵커·별칭(& *), 태그(!!), 여러 문서(---).
class Error : public std::runtime_error {
 public:
  Error(int line, const std::string& message)
      : std::runtime_error("yaml " + std::to_string(line) + "번째 줄: " + message), line_(line) {}
  [[nodiscard]] int line() const { return line_; }

 private:
  int line_;
};

Json parse(std::string_view text);
Json load(const std::string& path);  // 파일을 읽어 parse (못 읽으면 std::runtime_error)

// Json → YAML (블록 표기). parse 로 다시 읽으면 같은 Json 이 된다.
//   객체 = key: value (키 순서 그대로), 객체·목록이 든 목록 = "- " 블록, 값만 든 목록 = [a, b],
//   문자열은 늘 "…" (\\ \" \n \t 이스케이프 — 0 9 * * * · 콜론 · 한글도 그대로 안전), 빈 객체 {} · 빈 목록 [].
std::string dump(const Json& value);
// dump 를 파일에 원자적으로 (임시 파일에 쓰고 이름 바꾸기 — 쓰다가 꺼져도 앞 파일이 남는다). header 는 맨 위 # 주석
void save(const Json& value, const std::string& path, const std::string& header = {});

}  // namespace srf_engine::yaml
