#include "srf_engine/app_config.hpp"

#include <algorithm>
#include <cmath>

#include <stdexcept>
#include <string_view>

#include "srf_engine/util/yaml.hpp"

namespace srf_engine {

namespace {
std::string resolve(const std::filesystem::path& base, const Json& value, const std::string& where) {
  if (!value.is_string() || value.as_string().empty()) throw std::runtime_error(where + " 는 경로 문자열이어야 한다");
  return (base.parent_path() / value.as_string()).lexically_normal().string();  // 절대 경로면 그대로
}
}  // namespace

AppConfig AppConfig::load(const std::string& path) {
  AppConfig app;
  app.path_ = path;
  app.root_ = yaml::load(path);
  if (!app.root_.is_object()) throw std::runtime_error(path + ": 맨 위는 맵이어야 한다");
  const auto no_token = [&](const Json& table, const std::string& where) {  // 값은 오류에도 적지 않는다
    if (!table["token"].is_null()) throw std::runtime_error(path + ": " + where + ".token 에 토큰을 직접 적지 않는다 — 파일에 두고 " + where + ".token_file 에 경로를 적는다");
  };
  const Json& network = app.root_["network"];
  if (network.is_null()) return app;
  if (!network.is_object() || !(network["servers"].is_null() || network["servers"].is_array())) throw std::runtime_error(path + ": network 는 맵, network.servers 는 목록이어야 한다");
  no_token(network, "network");
  const Json& apps = network["apps"];
  const auto& entries = network.as_object();
  if (std::any_of(entries.begin(), entries.end(), [](const auto& entry) { return entry.first == "apps"; }) && (!apps.is_object() || apps.as_object().empty())) {
    throw std::runtime_error(path + ": network.apps 가 비었거나 맵이 아니다 — '#' 으로 시작하는 글은 YAML 이 주석으로 읽는다. 따옴표로 감싼다: \"#e2a643\": secrets/pak");
  }
  if (network["servers"].is_array()) for (const auto& server : network["servers"].as_array()) no_token(server, "network.servers[]");
  return app;
}

std::string AppConfig::token() const {
  const Json& file = root_["network"]["token_file"];
  return file.is_null() ? std::string() : net::read_token_file(resolve(path_, file, path_.string() + ": network.token_file"));
}

void AppConfig::add_network(net::PeerNetworkOptions& options) const {
  if (options.token.empty()) options.token = token();
  for (auto& server : servers()) options.servers.push_back(std::move(server));
  const Json& apps = root_["network"]["apps"];
  if (apps.is_null()) return;
  for (const auto& [app, file] : apps.as_object()) options.add_app(app, net::read_token_file(resolve(path_, file, path_.string() + ": network.apps." + app)));
}

std::vector<net::PeerServer> AppConfig::servers() const {
  std::vector<net::PeerServer> out;
  const Json& servers = root_["network"]["servers"];
  if (servers.is_null()) return out;
  for (const auto& server : servers.as_array()) {
    const std::string where = path_.string() + ": network.servers[" + std::to_string(out.size()) + "]";
    const auto port = server["port"].as_int(9000);
    if (server["host"].as_string().empty() || port < 1 || port > 65535) throw std::runtime_error(where + " 에 host (와 1~65535 의 port) 가 있어야 한다");
    const Json& file = server["token_file"];
    out.emplace_back(server["host"].as_string() + ":" + std::to_string(port), file.is_null() ? std::string() : net::read_token_file(resolve(path_, file, where + ".token_file")));
  }
  return out;
}

std::optional<Json> AppConfig::config(const std::string& name) const {
  const Json& value = root_["configs"][name];
  if (value.is_null()) return std::nullopt;
  return yaml::load(resolve(path_, value, path_.string() + ": configs." + name));
}

std::map<std::string, std::string> AppConfig::packages() const {
  std::map<std::string, std::string> out;
  const Json& table = root_["packages"];
  if (table.is_null()) return out;
  if (!table.is_object()) throw std::runtime_error(path_.string() + ": packages 는 이름 → 경로 맵이어야 한다");
  for (const auto& [name, value] : table.as_object()) out[name] = resolve(path_, value, path_.string() + ": packages." + name);
  return out;
}

namespace {

void flatten(const Json& value, const std::string& name, std::map<std::string, ParamValue>& out) {
  const auto integral = [](double v) { return std::isfinite(v) && v == std::floor(v) && std::abs(v) < 9.0e15; };
  if (value.is_null()) return;
  if (value.is_object()) {
    for (const auto& [key, child] : value.as_object()) flatten(child, name.empty() ? key : name + "." + key, out);
    return;
  }
  if (value.is_bool()) out[name] = value.as_bool();
  else if (value.is_string()) out[name] = value.as_string();
  else if (value.is_number()) {
    if (integral(value.as_double())) out[name] = value.as_int();
    else out[name] = value.as_double();
  } else if (value.is_array()) {
    const auto& items = value.as_array();
    if (items.empty()) throw std::runtime_error(name + ": 빈 리스트는 타입을 알 수 없다");
    const auto all = [&](auto test) { return std::all_of(items.begin(), items.end(), test); };
    if (all([](const Json& j) { return j.is_bool(); })) {
      std::vector<bool> v;
      for (const auto& j : items) v.push_back(j.as_bool());
      out[name] = v;
    } else if (all([](const Json& j) { return j.is_string(); })) {
      std::vector<std::string> v;
      for (const auto& j : items) v.push_back(j.as_string());
      out[name] = v;
    } else if (all([](const Json& j) { return j.is_number(); })) {
      if (all([&](const Json& j) { return integral(j.as_double()); })) {
        std::vector<std::int64_t> v;
        for (const auto& j : items) v.push_back(j.as_int());
        out[name] = v;
      } else {
        std::vector<double> v;
        for (const auto& j : items) v.push_back(j.as_double());
        out[name] = v;
      }
    } else {
      throw std::runtime_error(name + ": 리스트는 한 종류 (bool · 수 · 문자열) 여야 한다");
    }
  }
}

}  // namespace

std::map<std::string, ParamValue> to_parameters(const Json& config) {
  std::map<std::string, ParamValue> out;
  if (!config.is_object()) throw std::runtime_error("설정의 맨 위는 맵이어야 한다");
  flatten(config, "", out);
  return out;
}

std::map<std::string, ParamValue> load_parameters(const std::string& path) {
  try {
    return to_parameters(yaml::load(path));
  } catch (const std::runtime_error& error) {
    throw std::runtime_error(path + ": " + error.what());
  }
}

std::optional<std::string> resolve_package_uri(const std::map<std::string, std::string>& packages, const std::string& uri) {
  constexpr std::string_view kPackage = "package://", kFile = "file://";
  if (uri.rfind(kFile, 0) == 0) return uri.substr(kFile.size());
  if (uri.rfind(kPackage, 0) != 0) return uri;
  const std::string rest = uri.substr(kPackage.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos || slash + 1 == rest.size()) return std::nullopt;
  const auto package = packages.find(rest.substr(0, slash));
  if (package == packages.end()) return std::nullopt;
  return (std::filesystem::path(package->second) / rest.substr(slash + 1)).string();
}

}  // namespace srf_engine
