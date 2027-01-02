#include "srf_engine/app_config.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string_view>

#include "srf_engine/util/yaml.hpp"

namespace srf_engine {

namespace {
std::string resolve(const std::filesystem::path& file, const Json& value, const std::string& where, const yaml::Paths& paths) {
  if (!value.is_string() || value.as_string().empty()) throw std::runtime_error(where + " 는 경로 문자열이어야 한다");
  return yaml::resolve_path(value.as_string(), file.string(), paths);  // 절대 경로면 그대로
}
bool has(const Json& map, std::string_view key) {  // 적었는데 값이 없는 것 (null) 도 적은 것이다
  const auto& entries = map.as_object();
  return std::any_of(entries.begin(), entries.end(), [&](const auto& entry) { return entry.first == key; });
}
}  // namespace

AppConfig AppConfig::load(const std::string& path, const std::string& base) {
  AppConfig app;
  app.path_ = path;
  app.base_ = base;
  app.root_ = yaml::load(path, {{}, base});
  if (!app.root_.is_object()) throw std::runtime_error(path + ": 맨 위는 맵이어야 한다");
  if (base.empty() && !app.root_["base"].is_null()) app.base_ = resolve(path, app.root_["base"], path + ": base", {});
  const Json& network = app.root_["network"];
  if (network.is_null()) return app;
  if (!network.is_object()) throw std::runtime_error(path + ": network 는 맵이어야 한다");
  // 모르는 이름은 오류다: 잘못 적은 clients · public_key 를 조용히 넘기면 누구나 붙거나 확인 없이 붙는 App 이 된다. 값은 오류에도 적지 않는다 (비밀을 적었을 수 있다)
  const auto only = [&](const Json& table, const std::string& where, std::initializer_list<std::string_view> known) {
    if (!table.is_object()) throw std::runtime_error(path + ": " + where + " 는 맵이어야 한다");
    for (const auto& [key, value] : table.as_object()) {
      if (key == "token" || key == "token_file") throw std::runtime_error(path + ": " + where + "." + key + " 은 없앴다 — App 마다 열쇠 한 쌍을 쓴다: network.secret_key_file 에 내 비밀키 파일 (srf key new FILE), 상대의 공개키는 public_key 에");
      if (std::find(known.begin(), known.end(), key) == known.end()) throw std::runtime_error(path + ": " + where + "." + strings::hide_keys(key) + " 은 모르는 설정이다");
    }
  };
  only(network, "network", {"security", "secret_key_file", "encrypt", "clients", "servers", "fallback", "relay", "apps"});
  for (const char* name : {"security", "encrypt"}) if (has(network, name) && !network[name].is_bool()) throw std::runtime_error(path + ": network." + name + " 는 true 나 false 다");
  const Json& clients = network["clients"];
  if (has(network, "clients") && !clients.is_array()) {
    throw std::runtime_error(path + ": network.clients 가 목록이 아니다 — 한 줄에 하나씩 적는다: - {name: pc, public_key: \"mC4v…8Xs=\"}. 아무도 안 받으려면 security: true 와 [], 누구나 받으려면 security: false");
  }
  if (clients.is_array()) for (const auto& client : clients.as_array()) only(client, "network.clients[]", {"name", "public_key"});
  const Json& apps = network["apps"];
  if (has(network, "apps") && (!apps.is_object() || apps.as_object().empty())) {
    throw std::runtime_error(path + ": network.apps 가 비었거나 맵이 아니다 — '#' 으로 시작하는 글은 YAML 이 주석으로 읽는다. 따옴표로 감싼다: \"#e2a643\": \"mC4v…8Xs=\"");
  }
  const auto check_fallback = [&](const Json& fallback, const std::string& where) {
    only(fallback, where, {"servers", "when"});
    if (!has(fallback, "when")) return;
    only(fallback["when"], where + ".when", {"leave", "next", "return"});
    if (!has(fallback["when"], "leave")) return;
    only(fallback["when"]["leave"], where + ".when.leave", {"silent", "slow"});
    if (has(fallback["when"]["leave"], "slow")) only(fallback["when"]["leave"]["slow"], where + ".when.leave.slow", {"over", "for"});
  };
  if (has(network, "servers")) {
    if (!network["servers"].is_object()) throw std::runtime_error(path + ": network.servers 는 이름 → 서버 맵이다 — leader: {host: 192.168.0.10, port: 9000, connect: true}");
    for (const auto& [name, server] : network["servers"].as_object()) {
      const std::string where = "network.servers." + name;
      only(server, where, {"host", "port", "public_key", "connect", "fallback"});
      if (has(server, "connect") && !server["connect"].is_bool()) throw std::runtime_error(path + ": " + where + ".connect 는 true 나 false 다");
      if (has(server, "fallback")) check_fallback(server["fallback"], where + ".fallback");
    }
  }
  if (has(network, "fallback")) check_fallback(network["fallback"], "network.fallback");
  if (has(network, "relay")) {
    only(network["relay"], "network.relay", {"enabled", "filter"});
    if (!network["relay"]["enabled"].is_bool()) throw std::runtime_error(path + ": network.relay.enabled 는 true 나 false 다");
    if (has(network["relay"], "filter")) only(network["relay"]["filter"], "network.relay.filter", {"apps", "servers"});
  }
  (void)app.servers();  // 값과 이름도 지금 본다
  (void)app.fallback();
  (void)app.relay();
  return app;
}

namespace {
std::string public_key(const Json& value, const std::string& where) {
  if (!value.is_string()) throw std::runtime_error(where + " 에 공개키 (\"mC4v…8Xs=\") 가 있어야 한다");
  try {
    (void)net::parse_public_key(value.as_string(), where);
  } catch (const std::invalid_argument& error) {
    throw std::runtime_error(error.what());
  }
  return value.as_string();
}
}  // namespace

std::vector<net::PeerClient> AppConfig::clients() const {
  std::vector<net::PeerClient> out;
  const Json& clients = root_["network"]["clients"];
  if (clients.is_null()) return out;
  for (const auto& client : clients.as_array()) {
    const std::string where = path_.string() + ": network.clients[" + std::to_string(out.size()) + "]";
    net::PeerClient entry;
    const Json& names = client["name"];  // 하나, 또는 목록
    if (names.is_array()) for (const auto& name : names.as_array()) entry.names.push_back(name.as_string());
    else entry.names.push_back(names.as_string());
    if (entry.names.empty() || std::count(entry.names.begin(), entry.names.end(), "") != 0) throw std::runtime_error(where + " 에 name 이 있어야 한다");
    const Json& keys = client["public_key"];
    if (keys.is_array()) for (const auto& key : keys.as_array()) entry.public_keys.push_back(public_key(key, where + ".public_key"));
    if (entry.public_keys.empty()) entry.public_keys.push_back(public_key(keys, where + ".public_key"));  // 하나, 또는 빈 목록 (오류)
    out.push_back(std::move(entry));
  }
  return out;
}

std::optional<bool> AppConfig::security() const {
  const Json& value = root_["network"]["security"];
  return value.is_null() ? std::nullopt : std::optional<bool>(value.as_bool());
}

void AppConfig::add_network(net::PeerNetworkOptions& options, std::optional<bool> security) const {
  const Json& network = root_["network"];
  if (!security) security = this->security();
  if (security) options.security = security;
  for (const char* name : {"secret_key_file", "clients", "apps", "encrypt"}) options.in_file = options.in_file || (network.is_object() && has(network, name));
  if (options.security.value_or(true) && options.secret_key.empty() && !network["secret_key_file"].is_null()) options.secret_key = net::read_secret_key_file(resolve(path_, network["secret_key_file"], path_.string() + ": network.secret_key_file", paths()));
  options.encrypt = network["encrypt"].as_bool(options.encrypt);
  for (auto& client : clients()) options.clients.push_back(std::move(client));
  for (auto& server : servers()) {
    const auto given = std::find_if(options.servers.begin(), options.servers.end(), [&](const net::PeerServer& other) { return other.address == server.address; });
    if (given == options.servers.end()) options.servers.push_back(std::move(server));
    else {  // 명령줄에 주소만 준 서버: 붙는 것은 명령줄이 정했고, 나머지는 파일의 것
      if (given->public_key.empty()) given->public_key = std::move(server.public_key);
      if (given->name.empty()) given->name = std::move(server.name);
      if (!given->fallback) given->fallback = std::move(server.fallback);
    }
  }
  if (auto given = fallback()) options.fallback = std::move(given);
  if (auto given = relay()) options.relay = std::move(*given);
  const Json& apps = network["apps"];
  if (apps.is_null()) return;
  for (const auto& [app, key] : apps.as_object()) options.add_app(app, public_key(key, path_.string() + ": network.apps." + strings::hide_keys(app)));
}

void AppConfig::add_tool_network(net::PeerNetworkOptions& options, bool opens, std::optional<bool> security) const {
  if (!opens && !security && options.security_written()) security = true;
  add_network(options, security);
  if (!opens && !security && !this->security()) options.security = options.security_written();
}

namespace {
// 이름의 목록 (문자열 하나 이상)
std::vector<std::string> names(const Json& value, const std::string& where) {
  std::vector<std::string> out;
  if (value.is_array()) for (const auto& name : value.as_array()) out.push_back(name.as_string());
  if (out.empty() || std::count(out.begin(), out.end(), "") != 0) throw std::runtime_error(where + " 는 이름의 목록이다: [leader2]");
  return out;
}
net::PeerFallback read_fallback(const Json& value, const Json& servers, const std::string& where) {
  net::PeerFallback out;
  out.servers = names(value["servers"], where + ".servers");
  for (const auto& name : out.servers)
    if (!has(servers, name)) throw std::runtime_error(where + ".servers: '" + name + "' 는 network.servers 에 없는 이름이다");
  const Json &when = value["when"], &leave = when["leave"];
  const auto seconds = [&](const Json& number, const std::string& name) {
    if (!number.is_number()) throw std::runtime_error(where + ".when." + name + " 는 초 (수) 다");
    return number.as_double();
  };
  if (leave.is_object() && has(leave, "silent")) out.when.leave.silent = seconds(leave["silent"], "leave.silent");
  if (leave.is_object() && has(leave, "slow")) out.when.leave.slow = {seconds(leave["slow"]["over"], "leave.slow.over"), seconds(leave["slow"]["for"], "leave.slow.for")};
  if (when.is_object() && has(when, "next")) out.when.next = seconds(when["next"], "next");
  if (when.is_object() && has(when, "return")) out.when.return_after = seconds(when["return"], "return");
  return out;
}
}  // namespace

std::vector<net::PeerServer> AppConfig::servers() const {
  std::vector<net::PeerServer> out;
  const Json& servers = root_["network"]["servers"];
  if (servers.is_null()) return out;
  for (const auto& [name, server] : servers.as_object()) {
    const std::string where = path_.string() + ": network.servers." + name;
    const auto port = server["port"].as_int(9000);
    if (name.empty() || server["host"].as_string().empty() || port < 1 || port > 65535) throw std::runtime_error(where + " 에 host (와 1~65535 의 port) 가 있어야 한다");
    net::PeerServer one(server["host"].as_string() + ":" + std::to_string(port), has(server, "public_key") ? public_key(server["public_key"], where + ".public_key") : std::string());
    one.name = name;
    one.connect = server["connect"].as_bool(false);
    if (has(server, "fallback")) one.fallback = read_fallback(server["fallback"], servers, where + ".fallback");
    out.push_back(std::move(one));
  }
  return out;
}

std::optional<net::PeerFallback> AppConfig::fallback() const {
  const Json& network = root_["network"];
  if (network["fallback"].is_null()) return std::nullopt;
  return read_fallback(network["fallback"], network["servers"], path_.string() + ": network.fallback");
}

std::optional<net::PeerRelay> AppConfig::relay() const {
  const Json& relay = root_["network"]["relay"];
  if (relay.is_null()) return std::nullopt;
  net::PeerRelay out;
  out.enabled = relay["enabled"].as_bool();
  const Json& filter = relay["filter"];
  if (filter.is_null()) return out;
  const std::string where = path_.string() + ": network.relay.filter";
  if (has(filter, "apps")) out.filter.apps = names(filter["apps"], where + ".apps");
  if (!has(filter, "servers")) return out;
  if (filter["servers"].is_bool()) out.filter.all_servers = filter["servers"].as_bool();
  else out.filter.servers = names(filter["servers"], where + ".servers");
  for (const auto& name : out.filter.servers)
    if (!has(root_["network"]["servers"], name)) throw std::runtime_error(where + ".servers: '" + name + "' 는 network.servers 에 없는 이름이다");
  return out;
}

std::optional<Json> AppConfig::config(const std::string& name) const {
  const Json& value = root_["configs"][name];
  if (value.is_null()) return std::nullopt;
  return yaml::load(resolve(path_, value, path_.string() + ": configs." + name, paths()), paths());
}

std::map<std::string, std::string> AppConfig::packages() const {
  std::map<std::string, std::string> out;
  const Json& table = root_["packages"];
  if (table.is_null()) return out;
  if (!table.is_object()) throw std::runtime_error(path_.string() + ": packages 는 이름 → 경로 맵이어야 한다");
  for (const auto& [name, value] : table.as_object()) 
    out[name] = std::filesystem::absolute(resolve(path_, value, path_.string() + ": packages." + name, {{}, base_})).lexically_normal().string();  // --config 가 상대 경로여도: 받는 쪽 (물리 엔진) 은 URDF 자리에서 찾는다
  return out;
}

std::string AppConfig::lang() const {
  const Json& value = root_["lang"];
  return value.is_null() ? std::string() : std::filesystem::absolute(resolve(path_, value, path_.string() + ": lang", paths())).lexically_normal().string();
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
