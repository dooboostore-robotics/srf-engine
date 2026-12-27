#pragma once

// 갈아 끼우는 알고리즘 (플래너 · 제어기 …). pluginlib 대신 이름 → 만드는 함수의 표다 (정적 연결).
//   라이브러리가 종류마다 인터페이스를 정하고 (srf-nav 의 NavPlannerPlugin …), 앱은 그것을 상속받아 표에 더한다. 만드는 법: docs/plugins.md
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine {

// 모든 종류가 같이 가지는 것. 준비 (configure · initialize) 는 종류마다 받는 것이 달라 각자 정한다
class Plugin {
 public:
  virtual ~Plugin() = default;
  [[nodiscard]] virtual std::string type() const = 0;                       // 등록한 이름과 같게
  [[nodiscard]] virtual std::string description() const { return type(); }  // 사람이 읽는 한 줄 (list_plugins · viz)
};

template <class T>
class PluginRegistry {
 public:
  using Factory = std::function<std::unique_ptr<T>()>;
  void add(const std::string& type, Factory factory) { factories_[type] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<T> create(const std::string& type) const {  // 없으면 nullptr
    const auto it = factories_.find(type);
    return it == factories_.end() ? nullptr : it->second();
  }
  [[nodiscard]] bool contains(const std::string& type) const { return factories_.count(type) != 0; }
  [[nodiscard]] std::vector<std::string> names() const {
    std::vector<std::string> out;
    for (const auto& [type, factory] : factories_) out.push_back(type);
    return out;
  }

 private:
  std::map<std::string, Factory> factories_;
};

// "my::Planner" → "Planner". 켤 때 안 부른 type 을 고르면 이것이 id 다 (파라미터는 <id>.*)
inline std::string plugin_class_name(const std::string& type) {
  const auto colon = type.rfind(':');
  return colon == std::string::npos ? type : type.substr(colon + 1);
}

// 노드 하나가 불러 둔 플러그인들과 지금 것. 실행 중에 바꾸는 서비스 둘 (std_msgs/String, 답은 JSON):
//   <노드>/set_plugin    불러온 id 나 안 불러온 type → {"ok": true} | {"ok": false, "error": "..."}
//   <노드>/list_plugins  → {"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}
// 불러온 것은 슬롯이 사라질 때까지 없애지 않는다: find 가 준 포인터는 바꾼 뒤에도 산다.
// prepare 는 목록의 잠금 밖에서 부른다: 그 안에서 이 노드의 서비스를 불러도 된다. 던지면 지금 것이 남고 그 글이 답의 error 다
template <class T>
class PluginSlot {
 public:
  using Prepare = std::function<void(T& plugin, const std::string& id)>;
  using IdOf = std::function<std::string(const std::string& type)>;

  PluginSlot(Node& node, const PluginRegistry<T>& registry, Prepare prepare, IdOf id_of = plugin_class_name)
      : node_(node), registry_(registry), prepare_(std::move(prepare)), id_of_(std::move(id_of)) {}

  // 켤 때 부르는 것. 처음 부른 것이 지금 것이 된다
  void load(const std::string& id, const std::string& type) {
    std::lock_guard<std::recursive_mutex> loading(loading_);
    auto plugin = registry_.create(type);
    if (!plugin) throw i18n::Error("srf-engine.plugin.unknown", type);
    prepare_(*plugin, id);
    node_.logger().info("plugin %s: %s", id.c_str(), type.c_str());
    std::lock_guard<std::mutex> lock(mutex_);
    plugins_.emplace(id, std::move(plugin));
    if (current_.empty()) current_ = id;
  }

  // 지금 것을 바꾼다. 안 된 까닭 ("" = 됐다)
  std::string set(const std::string& wanted) {
    if (choose(wanted)) return "";
    try {
      std::lock_guard<std::recursive_mutex> loading(loading_);
      if (!registry_.contains(wanted)) throw i18n::Error("srf-engine.plugin.unknown", wanted);
      const std::string id = id_of_(wanted);
      if (choose(id)) return "";
      load(id, wanted);
      choose(id);
      return "";
    } catch (const std::exception& error) {
      return error.what();
    }
  }

  [[nodiscard]] T* find(const std::string& id = {}) const {  // "" = 지금 것. 없으면 nullptr
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = plugins_.find(id.empty() ? current_ : id);
    return found == plugins_.end() ? nullptr : found->second.get();
  }

  [[nodiscard]] std::vector<std::string> ids() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> out;
    for (const auto& [id, plugin] : plugins_) out.push_back(id);
    return out;
  }

  // 서비스 둘을 연다. 켤 때 부를 것을 다 load 한 뒤에
  void serve() {
    node_.create_service<msgs::String, msgs::String>(node_.name() + "/list_plugins", [this](const msgs::String&) { return msgs::String{list()}; });
    node_.create_service<msgs::String, msgs::String>(node_.name() + "/set_plugin", [this](const msgs::String& request) {
      const std::string error = set(request.data);
      auto json = Json::object();
      json["ok"] = error.empty();
      if (!error.empty()) json["error"] = error;
      return msgs::String{json.dump()};
    });
  }

 private:
  bool choose(const std::string& id) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (plugins_.count(id) == 0) return false;
      current_ = id;
    }
    node_.logger().info("plugin = %s", id.c_str());
    return true;
  }

  [[nodiscard]] std::string list() const {
    auto json = Json::object();
    std::vector<std::pair<std::string, const T*>> loaded;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      json["current"] = current_;
      for (const auto& [id, plugin] : plugins_) loaded.emplace_back(id, plugin.get());
    }
    json["loaded"] = Json::array();
    for (const auto& [id, plugin] : loaded) {
      auto item = Json::object();
      item["id"] = id;
      item["type"] = plugin->type();
      item["description"] = plugin->description();
      json["loaded"].push(std::move(item));
    }
    json["available"] = Json::array();
    for (const auto& type : registry_.names()) {
      const auto plugin = registry_.create(type);  // 설명만 읽고 버린다 (준비 전이라 가볍다)
      auto item = Json::object();
      item["type"] = type;
      item["description"] = plugin ? plugin->description() : std::string();
      json["available"].push(std::move(item));
    }
    return json.dump();
  }

  Node& node_;
  const PluginRegistry<T>& registry_;
  Prepare prepare_;
  IdOf id_of_;
  std::recursive_mutex loading_;  // 불러오기는 하나씩 (같은 type 둘이 파라미터를 두 번 선언하지 않게). 같은 스레드는 다시 들어와도 된다
  mutable std::mutex mutex_;      // 아래 둘. 쥔 채로 플러그인을 부르지 않는다
  std::map<std::string, std::unique_ptr<T>> plugins_;
  std::string current_;
};

}  // namespace srf_engine
