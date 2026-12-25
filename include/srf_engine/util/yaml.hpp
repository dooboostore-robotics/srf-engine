#pragma once

#include <stdexcept>
#include <string>
#include <string_view>

#include "srf_engine/util/json.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine::yaml {

// YAML 부분집합 → Json 트리. 지도(map.yaml)·지도 마커(markers.yaml)·설정 파일이 같이 쓴다.
//   지원: 블록 맵(key: value), 블록 목록(- 값 / - key: value …), 흐름 표기 [a, b] {k: v} (중첩 가능),
//         "…"·'…' 문자열, 숫자, true/false, null/~, # 주석 (줄 처음 또는 공백 뒤).
//   미지원(오류): 여러 줄 문자열(| >), 앵커·별칭(& *), 태그(!!), 여러 문서(---).
class Error : public i18n::Error {
 public:
  Error(int line, const i18n::Error& why)
      : i18n::Error(i18n::Both{"yaml line " + std::to_string(line) + ": " + why.what(), i18n::text("yaml line %d: %s", line, why.local().c_str())}), line_(line) {}
  [[nodiscard]] int line() const { return line_; }

 private:
  int line_;
};

Json parse(std::string_view text);
// 파일을 읽어 parse (못 읽으면 std::runtime_error). ROS 표준이 아닌 srf 확장 — 맨 위 맵에 extends 가 있으면 상속:
//   extends: base.yaml (이 파일 기준 상대 경로) 또는 [a.yaml, b.yaml] (차례로) — 부모를 먼저 (재귀로) 읽고 이 파일을 덮어 합친다.
//   맵은 키마다 합치고 값 · 목록은 바꾼다. extends 키는 결과에서 뺀다. 돌고 돌면 std::runtime_error (경로 사슬).
//   parse() 는 문자열만 보므로 extends 를 모른다.
Json load(const std::string& path);

// Json → YAML (블록 표기). parse 로 다시 읽으면 같은 Json 이 된다.
//   객체 = key: value (키 순서 그대로), 객체·목록이 든 목록 = "- " 블록, 값만 든 목록 = [a, b],
//   문자열은 늘 "…" (\\ \" \n \t 이스케이프 — 0 9 * * * · 콜론 · 한글도 그대로 안전), 빈 객체 {} · 빈 목록 [].
std::string dump(const Json& value);
// dump 를 파일에 원자적으로 (임시 파일에 쓰고 이름 바꾸기 — 쓰다가 꺼져도 앞 파일이 남는다). header 는 맨 위 # 주석
void save(const Json& value, const std::string& path, const std::string& header = {});

}  // namespace srf_engine::yaml
