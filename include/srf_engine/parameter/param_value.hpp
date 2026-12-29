#pragma once

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace srf_engine {

// 파이썬 kros의 ParameterValue와 같은 값 종류: bool/int/double/string 또는 그 벡터.
using ParamValue =
    std::variant<bool, std::int64_t, double, std::string, std::vector<bool>, std::vector<std::int64_t>,
                 std::vector<double>, std::vector<std::string>>;
[[nodiscard]] std::string param_type_name(const ParamValue& value);
[[nodiscard]] std::string param_to_string(const ParamValue& value);

// 이름에 token · key · password · secret 이 든 글 파라미터: 값은 토픽 (diagnostics · parameter_events) · 오류 글 · 녹화 · 화면에 남기지 않는다 (kHiddenParam 으로)
[[nodiscard]] bool secret_parameter(const std::string& name, const ParamValue& value);
inline constexpr const char* kHiddenParam = "<hidden>";
[[nodiscard]] std::string param_shown(const std::string& name, const ParamValue& value);  // param_to_string, 비밀이면 kHiddenParam

// 글 파라미터 (wanted) 에 숫자 · 참거짓을 준 타입 오류에 덧붙일 말: yaml 의 0.15 는 숫자라 따옴표로 감싸야 글이다. 다른 경우는 ""
[[nodiscard]] std::string param_quote_hint(const ParamValue& wanted, const ParamValue& given);

}  // namespace srf_engine
