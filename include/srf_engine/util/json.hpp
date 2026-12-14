#pragma once

// 의존성 없는 최소 JSON (파싱·만들기·출력). 웹 RPC, sidecar HTTP 본문, 노드 상태 메시지, YAML 트리(srf/util/yaml.hpp)가 같이 쓴다.
// 토픽 데이터는 바이너리 프레임을 그대로 쓰고, JSON 은 저빈도·사람이 읽는 곳에만.
// 객체 키는 넣은 순서를 지킨다 (출력도 그 순서): LLM 구조화 출력(Ollama format)은 스키마 키 순서대로 생성한다.

#include <cstdint>
#include <utility>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace srf_engine {

class Json {
 public:
  using Array = std::vector<Json>;
  // ponytail: 키 찾기는 선형 — 사람이 읽는 작은 객체용. 키가 수천 개면 색인을 덧붙인다.
  // 주의: 비-const operator[] 가 준 참조는 같은 객체에 새 키를 넣으면 무효가 된다 (vector 재할당).
  using Object = std::vector<std::pair<std::string, Json>>;
  enum class Type { Null, Bool, Number, String, Array, Object };

  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool value) : value_(value) {}
  Json(int value) : value_(static_cast<double>(value)) {}
  Json(std::int64_t value) : value_(static_cast<double>(value)) {}
  Json(double value) : value_(value) {}
  Json(const char* value) : value_(std::string(value == nullptr ? "" : value)) {}
  Json(std::string value) : value_(std::move(value)) {}

  static Json object();
  static Json array();
  static std::optional<Json> parse(std::string_view text);

  [[nodiscard]] Type type() const;
  [[nodiscard]] bool is_null() const { return type() == Type::Null; }
  [[nodiscard]] bool is_bool() const { return type() == Type::Bool; }
  [[nodiscard]] bool is_number() const { return type() == Type::Number; }
  [[nodiscard]] bool is_string() const { return type() == Type::String; }
  [[nodiscard]] bool is_array() const { return type() == Type::Array; }
  [[nodiscard]] bool is_object() const { return type() == Type::Object; }

  [[nodiscard]] bool as_bool(bool fallback = false) const;
  [[nodiscard]] double as_double(double fallback = 0.0) const;
  [[nodiscard]] std::int64_t as_int(std::int64_t fallback = 0) const;
  [[nodiscard]] std::string as_string(std::string fallback = {}) const;
  [[nodiscard]] const Array& as_array() const;
  [[nodiscard]] const Object& as_object() const;

  [[nodiscard]] bool contains(const std::string& key) const;
  [[nodiscard]] const Json& operator[](const std::string& key) const;
  Json& operator[](const std::string& key);
  void push(Json value);

  [[nodiscard]] std::string dump() const;

 private:
  std::variant<std::nullptr_t, bool, double, std::string, Array, Object> value_{nullptr};
};

}  // namespace srf_engine
