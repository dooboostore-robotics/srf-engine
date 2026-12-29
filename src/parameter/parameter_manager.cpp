#include "srf_engine/parameter/parameter_manager.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/parameter/param_value.hpp"
#include "srf_engine/parameter/parameter_event.hpp"
#include "srf_engine/parameter/parameter_not_declared_error.hpp"
#include "srf_engine/parameter/parameter_rejected_error.hpp"
#include "srf_engine/parameter/parameter_type_error.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

ParameterManager::ParameterManager(Overrides overrides) : overrides_(std::move(overrides)) {}

void ParameterManager::set_event_callback(std::function<void(const ParameterEvent&)> callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  on_event_ = std::move(callback);
}

void ParameterManager::set_node_overrides(const std::string& node, std::map<std::string, ParamValue> values) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& target = node_overrides_[node];
  for (auto& [name, value] : values) {
    target[name] = std::move(value);
  }
}

const ParameterManager::Entry& ParameterManager::find_entry(const std::string& node, const std::string& name) const {
  auto node_it = entries_.find(node);
  if (node_it != entries_.end()) {
    auto value_it = node_it->second.find(name);
    if (value_it != node_it->second.end()) {
      return value_it->second;
    }
  }
  throw i18n::ErrorOf<ParameterNotDeclaredError>("srf-engine.parameter.is_not_declared", node.c_str(), name.c_str());
}

bool ParameterManager::read_only(const std::string& node, const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return find_entry(node, name).read_only;
}

std::string ParameterManager::description(const std::string& node, const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return find_entry(node, name).description;
}

ParamValue ParameterManager::get(const std::string& node, const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return find_entry(node, name).value;
}

void ParameterManager::set(const std::string& node, const std::string& name, const ParamValue& value) {
  std::function<void(const ParamValue&)> on_change;
  std::optional<ParamValue> old;
  bool unchanged = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto node_it = entries_.find(node);
    if (node_it == entries_.end()) {
      throw i18n::ErrorOf<ParameterNotDeclaredError>("srf-engine.parameter.is_not_declared", node.c_str(), name.c_str());
    }
    auto value_it = node_it->second.find(name);
    if (value_it == node_it->second.end()) {
      throw i18n::ErrorOf<ParameterNotDeclaredError>("srf-engine.parameter.is_not_declared", node.c_str(), name.c_str());
    }
    Entry& entry = value_it->second;
    if (entry.read_only) {
      throw i18n::ErrorOf<ParameterRejectedError>("srf-engine.parameter.is_read_only_it_is", node.c_str(), name.c_str());
    }
    if (entry.value.index() != value.index()) {
      const ParamValue shown = secret_parameter(name, entry.value) ? ParamValue(std::string(kHiddenParam)) : value;
      throw i18n::ErrorOf<ParameterTypeError>("srf-engine.parameter.is_of_type", node.c_str(), name.c_str(), param_type_name(entry.value).c_str(), param_to_string(shown).c_str(), param_type_name(value).c_str(), param_quote_hint(entry.value, shown).c_str());
    }
    if (entry.validator && !entry.validator(value)) {
      throw i18n::ErrorOf<ParameterRejectedError>("srf-engine.parameter.refused_the_value", node.c_str(), name.c_str(), param_shown(name, value).c_str());
    }
    if (entry.value == value) {
      on_change = entry.on_change;  // Python kros처럼 같은 값이어도 on_change는 부른다 (이벤트는 내지 않는다)
      unchanged = true;
    } else {
      old = entry.value;
      entry.value = value;
      on_change = entry.on_change;
    }
  }
  if (on_change) {
    on_change(value);
  }
  if (!unchanged) {
    publish_event(ParameterEvent{node, name, false, old, value});
  }
}

void ParameterManager::add_on_change(const std::string& node, const std::string& name, std::function<void(const ParamValue&)> callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  (void)find_entry(node, name);  // 없으면 ParameterNotDeclaredError
  auto& on_change = entries_[node][name].on_change;
  on_change = [first = std::move(on_change), callback = std::move(callback)](const ParamValue& value) {
    if (first) first(value);
    callback(value);
  };
}

std::map<std::string, ParamValue> ParameterManager::declared(const std::string& node) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, ParamValue> result;
  auto it = entries_.find(node);
  if (it != entries_.end()) {
    for (const auto& [name, entry] : it->second) {
      result[name] = entry.value;
    }
  }
  return result;
}

std::vector<std::string> ParameterManager::unused_overrides() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> unused;
  auto collect = [&](const Overrides& source) {
    for (const auto& [node, values] : source) {
      auto node_it = entries_.find(node);
      for (const auto& [name, value] : values) {
        (void)value;
        if (node_it == entries_.end() || node_it->second.count(name) == 0) {
          unused.push_back(node + "." + name);
        }
      }
    }
  };
  collect(overrides_);
  collect(node_overrides_);
  std::sort(unused.begin(), unused.end());
  unused.erase(std::unique(unused.begin(), unused.end()), unused.end());
  return unused;
}

void ParameterManager::publish_event(const ParameterEvent& event) const {
  std::function<void(const ParameterEvent&)> callback;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callback = on_event_;
  }
  if (callback) {
    callback(event);
  }
}

}  // namespace srf_engine
