#include "srf_engine/parameter.hpp"
#include "srf_engine/util/i18n.hpp"

#include <algorithm>
#include <cctype>
#include <initializer_list>
#include <utility>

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
