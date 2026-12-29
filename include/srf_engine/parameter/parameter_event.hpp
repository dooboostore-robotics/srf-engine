#pragma once

#include <optional>
#include <string>
#include <string_view>

#include "srf_engine/msgs.hpp"
#include "srf_engine/parameter/param_value.hpp"

namespace srf_engine {

struct ParameterEvent {
  std::string node;
  std::string name;
  bool declared = true;  // true면 선언, false면 변경
  std::optional<ParamValue> old_value;
  ParamValue new_value;
};

}  // namespace srf_engine

namespace srf_engine::msgs {

template <>
constexpr std::string_view message_type_name<srf_engine::ParameterEvent>() {
  return "rcl_interfaces/ParameterEvent";
}

}  // namespace srf_engine::msgs
