#include "srf_engine/parameter/param_value.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <sstream>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace srf_engine {

namespace {

template <class T>
std::string vector_to_string(const std::vector<T>& values) {
  std::ostringstream out;
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i != 0) {
      out << ", ";
    }
    out << values[i];
  }
  out << ']';
  return out.str();
}

template <>
std::string vector_to_string<bool>(const std::vector<bool>& values) {
  std::ostringstream out;
  out << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i != 0) {
      out << ", ";
    }
    out << (values[i] ? "true" : "false");
  }
  out << ']';
  return out.str();
}

}  // namespace

std::string param_type_name(const ParamValue& value) {
  switch (value.index()) {
    case 0:
      return "bool";
    case 1:
      return "int64";
    case 2:
      return "double";
    case 3:
      return "string";
    case 4:
      return "bool[]";
    case 5:
      return "int64[]";
    case 6:
      return "double[]";
    case 7:
      return "string[]";
    default:
      return "unknown";
  }
}

std::string param_to_string(const ParamValue& value) {
  return std::visit(
      [](const auto& item) -> std::string {
        using T = std::decay_t<decltype(item)>;
        if constexpr (std::is_same_v<T, bool>) {
          return item ? "true" : "false";
        } else if constexpr (std::is_same_v<T, std::int64_t>) {
          return std::to_string(item);
        } else if constexpr (std::is_same_v<T, double>) {
          std::ostringstream out;
          out << item;
          return out.str();
        } else if constexpr (std::is_same_v<T, std::string>) {
          return "'" + item + "'";
        } else {
          return vector_to_string(item);
        }
      },
      value);
}

bool secret_parameter(const std::string& name, const ParamValue& value) {
  if (!std::holds_alternative<std::string>(value) && !std::holds_alternative<std::vector<std::string>>(value)) return false;
  std::string upper = name;
  for (auto& c : upper) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return std::ranges::any_of(std::initializer_list<const char*>{"TOKEN", "KEY", "PASSWORD", "SECRET"}, [&](const char* word) { return upper.find(word) != std::string::npos; });
}

std::string param_shown(const std::string& name, const ParamValue& value) { return secret_parameter(name, value) ? kHiddenParam : param_to_string(value); }

std::string param_quote_hint(const ParamValue& wanted, const ParamValue& given) {
  return std::holds_alternative<std::string>(wanted) && given.index() < 3 ? " (it takes a text, put it in quotes: '" + param_to_string(given) + "')" : std::string();
}

}  // namespace srf_engine
