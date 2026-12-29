#pragma once

#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "srf_engine/util/json.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/strings.hpp"

namespace srf_engine::yaml {

// YAML 부분집합 → Json 트리. 지도(map.yaml)·지도 마커(markers.yaml)·설정 파일이 같이 쓴다.
//   지원: 블록 맵(key: value), 블록 목록(- 값 / - key: value …), 흐름 표기 [a, b] {k: v} (중첩 가능),
//         "…"·'…' 문자열, 숫자, true/false, null/~, # 주석 (줄 처음 또는 공백 뒤).
//   미지원(오류): 여러 줄 문자열(| >), 앵커·별칭(& *), 태그(!!), 여러 문서(---).
class Error : public i18n::Error {  // 줄의 글을 싣되 비밀키는 뺀다
 public:
  Error(int line, const i18n::Error& why)
      : i18n::Error(i18n::Both{"yaml line " + std::to_string(line) + ": " + strings::hide_keys(why.what()), i18n::text("srf-engine.yaml.yaml_line", line, strings::hide_keys(why.local()).c_str())}), line_(line) {}
  Error(const std::string& file, const Error& error) : i18n::Error(i18n::Both{file + ": " + error.what(), file + ": " + error.local()}), line_(error.line_) {}
  [[nodiscard]] int line() const { return line_; }

 private:
  int line_;
};

Json parse(std::string_view text);
// 파일을 읽어 parse (못 읽으면 std::runtime_error). ROS 표준이 아닌 srf 확장 — 어느 깊이의 맵이든 extends 가 있으면 상속:
//   extends: ./base.yaml (경로는 아래 resolve_path) 또는 [./a.yaml, ./b.yaml] (차례로) — 부모를 먼저 (재귀로) 읽고 그 맵을 덮어 합친다.
//   안쪽 맵의 extends 는 그 파일 안에서 먼저 풀고, 그다음 맨 위 extends 로 물려받은 것 위에 덮는다.
//   맵은 키마다 합치고 값 · 목록은 바꾼다. extends 키는 결과에서 뺀다. 돌고 돌면 std::runtime_error (경로 사슬).
//   parse() 는 문자열만 보므로 extends 를 모른다.
//   each_file: 읽은 파일마다 합치기 전에 부른다 (문서, 경로) — 합친 뒤에는 어느 파일의 값인지 모르므로 상대 경로는 여기서 푼다. 고친 문서가 합쳐진다
// 설정 파일의 경로를 푸는 데 쓰는 것 (보통 AppConfig::paths())
struct Paths {
  Paths() = default;
  Paths(std::map<std::string, std::string> packages, std::string base = {}) : packages(std::move(packages)), base(std::move(base)) {}  // NOLINT: packages 만 주는 것이 흔하다
  std::map<std::string, std::string> packages;  // package:// 를 푸는 표: 이름 → 폴더
  std::string base;  // ./ 없이 적은 경로의 기준 폴더. 비우면 그 파일의 프로젝트 폴더 (configs/ 를 가진 폴더, 없으면 그 파일을 가진 package)
};
// 파일 (file) 에 적힌 경로를 푼다: ./x · ../x 는 그 파일 기준, x/y 는 base 기준 (남의 package 안의 파일이면 그 파일의 프로젝트), package:// 는 표로. 모르는 이름이면 std::runtime_error (파일 · 줄 · 아는 이름)
std::string resolve_path(const std::string& value, const std::string& file, const Paths& paths);
using Texts = std::map<std::string, std::string>;  // 경로 → 디스크 대신 읽을 글 (아직 저장하지 않은 문서)
using EachFile = std::function<void(Json& document, const std::string& path)>;
//   paths: 경로의 기준 (AppConfig::paths()) — extends: package://<이름>/base.yaml. 모르는 이름이면 std::runtime_error (파일 · 줄 · 아는 이름)
Json load(const std::string& path, const Paths& paths = {}, const EachFile& each_file = {}, const Texts& texts = {});

// Json → YAML (블록 표기). parse 로 다시 읽으면 같은 Json 이 된다.
//   객체 = key: value (키 순서 그대로), 객체·목록이 든 목록 = "- " 블록, 값만 든 목록 = [a, b],
//   문자열은 늘 "…" (\\ \" \n \t 이스케이프 — 0 9 * * * · 콜론 · 한글도 그대로 안전), 빈 객체 {} · 빈 목록 [].
std::string dump(const Json& value);
// dump 를 파일에 원자적으로 (임시 파일에 쓰고 이름 바꾸기 — 쓰다가 꺼져도 앞 파일이 남는다). header 는 맨 위 # 주석
// over 를 base 위에 덮는다: 맵은 칸마다, 나머지는 통째로 (extends 와 같은 합치기)
Json merge(const Json& base, const Json& over);

void save(const Json& value, const std::string& path, const std::string& header = {});

// 사람이 적은 글에서 값이 다른 줄만 고친다: 주석 · 빈 줄 · 한 줄 표기 · 차례 · 숫자의 모양이 남고, 같은 값이면 글자까지 같다.
//   뺀 칸은 그 줄 (안의 주석까지) 만 없어지고 위에 따로 적은 주석은 남는다. 이름만 바뀐 맵은 이름만 고친다. 새 맵 · 목록은 짧으면 한 줄로 적는다.
//   고친 글을 다시 읽어 value 와 다르면 std::runtime_error
std::string update(const std::string& text, const Json& value);
// 연 파일 (opened) 의 글을 update 로 고쳐 path 에 원자적으로 쓴다. 다른 이름으로 저장해도 연 글의 주석이 가고, 덮이는 파일의 옛 주석은 안 남는다.
//   opened 가 "" 이거나 없는 파일이면 새 글. 같은 파일이고 값도 같으면 안 쓴다
void save_update(const Json& value, const std::string& path, const std::string& opened);
// 맵의 칸 하나를 다른 자리로: 글 덩이를 주석째 (바로 위에 붙은 주석 줄도) 들여쓰기만 바꿔 옮긴다. 예: {objects, cup} → {objects, desk, objects, cup}
//   to 의 중간 맵이 없으면 만든다. 한 줄 표기 {…} 안에서 나오거나 그 안으로 들어가면 값만 옮긴다. from 이 없거나 to 가 이미 있거나 제 안이면 std::runtime_error
std::string move(const std::string& text, const std::vector<std::string>& from, const std::vector<std::string>& to);

}  // namespace srf_engine::yaml
