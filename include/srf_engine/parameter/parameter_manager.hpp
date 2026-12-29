#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "srf_engine/parameter/param_value.hpp"
#include "srf_engine/parameter/parameter.hpp"
#include "srf_engine/parameter/parameter_already_declared_error.hpp"
#include "srf_engine/parameter/parameter_event.hpp"
#include "srf_engine/parameter/parameter_not_declared_error.hpp"
#include "srf_engine/parameter/parameter_rejected_error.hpp"
#include "srf_engine/parameter/parameter_type_error.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

class ParameterManager {
 public:
  using Overrides = std::map<std::string, std::map<std::string, ParamValue>>;

  explicit ParameterManager(Overrides overrides = {});

  void set_event_callback(std::function<void(const ParameterEvent&)> callback);
  void set_node_overrides(const std::string& node, std::map<std::string, ParamValue> values);

  // read_only: ROS 2 ParameterDescriptor.read_only — 선언 뒤에는 서비스로도 코드로도 못 바꾼다 (토픽 · 프레임 이름처럼 켤 때 연결을 정하는 값)
  template <class T>
  Parameter<T> declare(const std::string& node, const std::string& name, T default_value,
                       std::function<bool(const T&)> validator = {},
                       std::function<void(const T&)> on_change = {}, bool read_only = false, std::string description = {}) {
    ParamValue default_param{std::move(default_value)};
    std::function<bool(const ParamValue&)> erased_validator;
    if (validator) {
      erased_validator = [validator = std::move(validator)](const ParamValue& value) {
        return validator(std::get<T>(value));
      };
    }
    std::function<void(const ParamValue&)> erased_change;
    if (on_change) {
      erased_change = [on_change = std::move(on_change)](const ParamValue& value) { on_change(std::get<T>(value)); };
    }

    ParamValue declared_value = default_param;
    std::optional<ParamValue> chosen;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (entries_[node].count(name) != 0) {
        throw i18n::ErrorOf<ParameterAlreadyDeclaredError>("srf-engine.parameter.is_already_declared", node.c_str(), name.c_str());
      }
      if (auto node_it = node_overrides_.find(node); node_it != node_overrides_.end()) {
        if (auto it = node_it->second.find(name); it != node_it->second.end()) {
          chosen = it->second;
        }
      }
      if (auto it = overrides_.find(node); it != overrides_.end()) {
        if (auto value_it = it->second.find(name); value_it != it->second.end()) {
          chosen = value_it->second;  // 전역(Kros) 값이 노드별 값보다 세다 (Python kros와 같다)
        }
      }
    }
    if (chosen) {
      // 정수 → 실수만 넓혀 받는다 (yaml 의 "1" 은 정수 — double 파라미터에 넣어도 된다). 반대 (실수 → 정수) 는 값이 깎이니 타입 오류
      if (std::holds_alternative<double>(default_param) && std::holds_alternative<std::int64_t>(*chosen)) {
        chosen = static_cast<double>(std::get<std::int64_t>(*chosen));
      } else if (std::holds_alternative<std::vector<double>>(default_param) && std::holds_alternative<std::vector<std::int64_t>>(*chosen)) {
        const auto& ints = std::get<std::vector<std::int64_t>>(*chosen);
        chosen = std::vector<double>(ints.begin(), ints.end());
      }
      if (chosen->index() != default_param.index()) {
        const ParamValue shown = secret_parameter(name, default_param) ? ParamValue(std::string(kHiddenParam)) : *chosen;
        throw i18n::ErrorOf<ParameterTypeError>("srf-engine.parameter.is_of_type", node.c_str(), name.c_str(), param_type_name(default_param).c_str(), param_to_string(shown).c_str(), param_type_name(*chosen).c_str(), param_quote_hint(default_param, shown).c_str());
      }
      declared_value = *chosen;
    }

    Entry entry;
    entry.value = declared_value;
    entry.validator = std::move(erased_validator);
    entry.on_change = std::move(erased_change);
    entry.read_only = read_only;
    entry.description = std::move(description);

    if (entry.validator && !entry.validator(declared_value)) {
      throw i18n::ErrorOf<ParameterRejectedError>("srf-engine.parameter.refused_the_value", node.c_str(), name.c_str(), param_shown(name, declared_value).c_str());
    }
    // 기본값 자체가 검증을 못 통과하면 선언이 잘못된 것이다 (덮어쓴 값이 유효해도).
    if (chosen && entry.validator && !entry.validator(default_param)) {
      throw i18n::ErrorOf<ParameterRejectedError>("srf-engine.parameter.its_own_default_does_not", node.c_str(), name.c_str(), param_shown(name, default_param).c_str());
    }
    if (declared_value.index() != default_param.index()) {
      throw i18n::ErrorOf<ParameterTypeError>("srf-engine.parameter.the_type_differs_from_the", node.c_str(), name.c_str());
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto& node_entries = entries_[node];
      if (node_entries.count(name) != 0) {
        throw i18n::ErrorOf<ParameterAlreadyDeclaredError>("srf-engine.parameter.is_already_declared", node.c_str(), name.c_str());
      }
      node_entries[name] = std::move(entry);
    }
    publish_event(ParameterEvent{node, name, true, std::nullopt, declared_value});
    return Parameter<T>(this, node, name);
  }

  [[nodiscard]] ParamValue get(const std::string& node, const std::string& name) const;

  template <class T>
  [[nodiscard]] T get_as(const std::string& node, const std::string& name) const {
    const ParamValue value = get(node, name);
    if (!std::holds_alternative<T>(value)) {
      throw i18n::ErrorOf<ParameterTypeError>("srf-engine.parameter.is_of_type_2", node.c_str(), name.c_str(), param_type_name(value).c_str());
    }
    return std::get<T>(value);
  }

  void set(const std::string& node, const std::string& name, const ParamValue& value);

  template <class T>
  void set(const std::string& node, const std::string& name, const T& value) {
    set(node, name, ParamValue{value});
  }

  // 이미 선언된 파라미터가 바뀔 때 부를 것을 더한다 (선언한 on_change 뒤에)
  void add_on_change(const std::string& node, const std::string& name, std::function<void(const ParamValue&)> callback);

  [[nodiscard]] std::map<std::string, ParamValue> declared(const std::string& node) const;
  [[nodiscard]] bool read_only(const std::string& node, const std::string& name) const;
  [[nodiscard]] std::string description(const std::string& node, const std::string& name) const;
  [[nodiscard]] std::vector<std::string> unused_overrides() const;

 private:
  struct Entry {
    ParamValue value;
    std::function<bool(const ParamValue&)> validator;
    std::function<void(const ParamValue&)> on_change;
    bool read_only = false;
    std::string description;
  };

  void publish_event(const ParameterEvent& event) const;
  [[nodiscard]] const Entry& find_entry(const std::string& node, const std::string& name) const;  // mutex_ 를 잡고 부른다

  mutable std::mutex mutex_;
  Overrides overrides_;
  Overrides node_overrides_;
  std::map<std::string, std::map<std::string, Entry>> entries_;
  std::function<void(const ParameterEvent&)> on_event_;
};

template <class T>
T Parameter<T>::value() const {
  if (manager_ == nullptr) {
    throw i18n::ErrorOf<ParameterNotDeclaredError>("srf-engine.parameter.this_parameter_was_never_declared");
  }
  return manager_->get_as<T>(node_, name_);
}

template <class T>
void Parameter<T>::set(const T& value) {
  if (manager_ == nullptr) {
    throw i18n::ErrorOf<ParameterNotDeclaredError>("srf-engine.parameter.this_parameter_was_never_declared");
  }
  manager_->set<T>(node_, name_, value);
}

}  // namespace srf_engine
