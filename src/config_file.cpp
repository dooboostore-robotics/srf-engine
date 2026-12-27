#include "srf_engine/config_file.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>

#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_engine {

namespace {
const std::string kDefined = "\x01";  // 출처 나무의 objects 맵에서 "null 이 아닌 값으로 적힌 적이 있는 이름들" 의 열쇠
const std::string kFiles;  // 출처 나무에서 "이 맵이 물려받은 파일들" 의 열쇠: 빈 이름이라 사람이 적는 칸과 안 겹친다

bool is_extends(const std::string& key, const Json& value) { return key == "extends" && !value.is_object(); }

// 값마다 (맵이 아닌 것) 바꾼다. extends 는 그대로
Json each_value(const Json& node, const std::function<Json(const std::string&, const Json&)>& change) {
  Json out = Json::object();
  for (const auto& [key, value] : node.as_object()) {
    if (value.is_object()) out[key] = each_value(value, change);
    else out[key] = change(key, value);
  }
  return out;
}

// removable 맵 (어느 깊이든) 마다 값이 적힌 이름을 남긴다: 합친 뒤에도 물려받은 파일이 정한 이름을 안다
void mark_defined(Json& node, const std::vector<std::string>& removable) {
  std::vector<std::string> keys;
  for (const auto& [key, value] : node.as_object()) if (value.is_object()) keys.push_back(key);
  for (const auto& key : keys) {
    Json& child = node[key];
    mark_defined(child, removable);
    if (std::find(removable.begin(), removable.end(), key) == removable.end()) continue;
    Json names = Json::object();
    for (const auto& [name, entry] : child.as_object()) if (!entry.is_null()) names[name] = true;
    child[kDefined] = names;
  }
}

void check_removed(const ConfigNode& node, const Json& origin, const ConfigFileOptions& options) {
  const auto& removable = options.removable;
  for (const auto& [key, value] : node.value().as_object()) {
    if (!value.is_object()) continue;
    const ConfigNode child = node.map(key);
    const Json& from = origin[key];
    if (std::find(removable.begin(), removable.end(), key) != removable.end())
      for (const auto& [name, entry] : value.as_object())
        if (entry.is_null() && !from[kDefined].contains(name)) child.fail(name, "srf-engine.config_file.the_inherited_files_have_no");
    if (key != options.variants) check_removed(child, from, options);
    else for (const auto& [name, entry] : child.maps()) check_removed(entry, yaml::merge(origin, from[name]), options);
  }
}

std::vector<std::string> texts(const Json& value) {
  std::vector<std::string> out;
  if (value.is_array()) for (const auto& item : value.as_array()) out.push_back(item.as_string());
  else out.push_back(value.as_string());
  return out;
}
}  // namespace

void ConfigNode::fail(const std::string& key, const std::exception& error) const {
  const std::string from = file(key), where = name_.empty() ? key : key.empty() ? name_ : name_ + "." + key;
  const std::string at = (from.empty() ? std::string() : from + ": ") + (where.empty() ? std::string() : where + ": ");
  throw i18n::Error(i18n::Both{at + error.what(), at + i18n::local_message(error)});
}

void ConfigNode::only(const std::vector<std::string>& known) const {
  for (const auto& [key, value] : value_.as_object()) {
    if (value.is_null() || std::find(known.begin(), known.end(), key) != known.end()) continue;
    std::string names;
    for (const auto& name : known) names += " " + name;
    if (const std::string near = strings::closest(key, known); !near.empty()) fail(key, "srf-engine.config_file.unknown_field_did_you_mean", near.c_str(), names.c_str());
    fail(key, "srf-engine.config_file.unknown_field_known", names.c_str());
  }
}

bool ConfigNode::has(const std::string& key) const { return value_.contains(key) && !value_[key].is_null(); }

std::optional<double> ConfigNode::number(const std::string& key) const {
  if (!has(key)) return std::nullopt;
  if (!value_[key].is_number() || !std::isfinite(value_[key].as_double())) fail(key, "srf-engine.config_file.takes_a_number", value_[key].dump().c_str());
  return value_[key].as_double();
}

std::optional<bool> ConfigNode::flag(const std::string& key) const {
  if (!has(key)) return std::nullopt;
  if (!value_[key].is_bool()) fail(key, "srf-engine.config_file.takes_true_or_false");
  return value_[key].as_bool();
}

std::optional<std::string> ConfigNode::text(const std::string& key) const {
  if (!has(key)) return std::nullopt;
  if (!value_[key].is_string() || value_[key].as_string().empty()) fail(key, "srf-engine.config_file.takes_a_text");
  return value_[key].as_string();
}

std::optional<std::vector<double>> ConfigNode::numbers(const std::string& key, std::size_t count) const {
  if (!has(key)) return std::nullopt;
  std::vector<double> out;
  if (value_[key].is_array())
    for (const auto& item : value_[key].as_array())
      if (item.is_number() && std::isfinite(item.as_double())) out.push_back(item.as_double());
  if (out.size() != count || value_[key].as_array().size() != count) fail(key, "srf-engine.config_file.takes_a_list_of_numbers", count, value_[key].dump().c_str());
  return out;
}

ConfigNode ConfigNode::map(const std::string& key) const {
  if (!has(key)) return {Json::object(), Json(), name_.empty() ? key : name_ + "." + key};
  if (!value_[key].is_object()) fail(key, "srf-engine.config_file.takes_fields_name_value", value_[key].dump().c_str());
  return {value_[key], origin_.contains(key) ? origin_[key] : Json(), name_.empty() ? key : name_ + "." + key};
}

ConfigNode ConfigNode::over(const ConfigNode& base) const { return {yaml::merge(base.value_, value_), yaml::merge(base.origin_, origin_), name_}; }

std::vector<std::pair<std::string, ConfigNode>> ConfigNode::maps() const {
  std::vector<std::pair<std::string, ConfigNode>> out;
  for (const auto& [key, value] : value_.as_object())
    if (!value.is_null()) out.emplace_back(key, map(key));
  return out;
}

std::string ConfigNode::file(const std::string& key) const {
  const std::function<std::string(const Json&)> any = [&](const Json& node) -> std::string {
    if (node.is_string()) return node.as_string();
    if (node.is_object())
      for (auto it = node.as_object().rbegin(); it != node.as_object().rend(); ++it)
        if (const std::string found = it->first == kDefined ? std::string() : any(it->second); !found.empty()) return found;
    return {};
  };
  if (!key.empty() && origin_.is_object() && origin_.contains(key)) return any(origin_[key]);
  return any(origin_);
}

std::vector<std::string> ConfigNode::inherited() const {
  std::vector<std::string> out;
  if (origin_.is_object() && origin_.contains(kFiles))
    for (const auto& [path, value] : origin_[kFiles].as_object()) out.push_back(path);
  return out;
}

ConfigNode load_config_file(const std::string& path, const ConfigFileOptions& options) {
  const Json value = yaml::load(path, options.paths, [&](Json& document, const std::string& file) {
    if (!document.is_object()) throw i18n::Error("srf-engine.config_file.the_file_takes_fields_name", file.c_str());
    document = each_value(document, [&](const std::string& key, const Json& entry) {
      const bool extends = is_extends(key, entry);
      if (!extends && (options.path_fields.count(key) == 0 || !entry.is_string())) return entry;
      for (const auto& text : texts(entry))
        if (std::filesystem::path(text).is_absolute() || text.rfind("file://", 0) == 0)
          throw i18n::Error("srf-engine.config_file.absolute_paths_are_not_taken", file.c_str(), key.c_str(), text.c_str());
      return extends ? entry : Json(std::filesystem::absolute(yaml::resolve_path(entry.as_string(), file, options.paths)).lexically_normal().string());
    });
  }, options.texts);
  // 같은 합치기를 값 대신 "적은 파일" 로 한 번 더: 칸마다 어디서 왔는지가 그대로 나온다
  const Json origin = yaml::load(path, options.paths, [&](Json& document, const std::string& file) {
    mark_defined(document, options.removable);
    document = each_value(document, [&](const std::string& key, const Json& entry) { return is_extends(key, entry) ? entry : Json(file); });
    document[kFiles][file] = Json(file);
  }, options.texts);
  const ConfigNode root(value, origin, "");
  check_removed(root, origin, options);
  return root;
}

std::string portable_path(const std::string& path, const std::string& from, const yaml::Paths& paths) {
  const auto inside = [](const std::filesystem::path& target, const std::filesystem::path& folder) {
    const auto relative = target.lexically_relative(folder);
    return relative.empty() || *relative.begin() == ".." ? std::string() : relative.generic_string();
  };
  const auto normal = [](const std::filesystem::path& p) { return std::filesystem::weakly_canonical(std::filesystem::absolute(p)); };
  const auto target = normal(path);
  for (const auto& [name, folder] : paths.packages)
    if (const std::string rest = inside(target, normal(folder)); !rest.empty()) return "package://" + name + "/" + rest;
  const std::string beside = target.lexically_relative(normal(from).parent_path()).generic_string();
  return beside.rfind("..", 0) == 0 ? beside : "./" + beside;
}

namespace {
bool same(const Json& a, const Json& b) {
  if (a.is_number() && b.is_number()) return std::abs(a.as_double() - b.as_double()) <= 1e-9;  // 자리를 물리에서 되읽은 끝자리 차이
  if (a.is_array() && b.is_array()) return std::equal(a.as_array().begin(), a.as_array().end(), b.as_array().begin(), b.as_array().end(), same);
  return a.dump() == b.dump();
}
}  // namespace

Json config_changes(const Json& base, const Json& now) {
  Json out = Json::object();
  for (const auto& [key, value] : now.as_object()) {
    if (!base.contains(key) || base[key].is_null()) {
      out[key] = value;
    } else if (value.is_object() && base[key].is_object()) {
      if (const Json inner = config_changes(base[key], value); !inner.as_object().empty()) out[key] = inner;
    } else if (!same(base[key], value)) {
      out[key] = value;
    }
  }
  for (const auto& [key, value] : base.as_object())
    if (!value.is_null() && !now.contains(key)) out[key] = Json();
  return out;
}

}  // namespace srf_engine
