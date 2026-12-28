#include "srf_engine/net/topic_detail.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <tuple>

#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine::net {

namespace {

constexpr const char* kAppService = "srf/apps/";  // + App id (PeerNetwork 가 낸다)

TopicEndpoint endpoint_from(const Json& json) {
  TopicEndpoint out;
  out.topic = json["topic"].as_string();
  out.type = json["type"].as_string();
  out.node = json["node"].as_string();
  out.node_class = json["node_class"].as_string();
  out.node_id = std::strtoull(json["node_id"].as_string().c_str(), nullptr, 16);
  out.publisher = json["publisher"].as_bool();
  if (!json["depth"].is_null()) out.qos.depth = static_cast<std::size_t>(json["depth"].as_int());
  out.qos.durability = json["latched"].as_bool() ? Durability::TransientLocal : Durability::Volatile;
  out.qos.lifespan = json["lifespan"].as_double();
  out.qos.deadline = json["deadline"].as_double();
  const auto count = [&](const char* key) { return static_cast<std::uint64_t>(std::max(0.0, json[key].as_double())); };
  out.stats.received = count("received");
  out.stats.dropped = count("dropped");
  out.stats.expired = count("expired");
  out.stats.deadline_missed = count("deadline_missed");
  out.stats.incompatible = count("incompatible");
  out.stats.deadline = out.qos.deadline;
  out.stats.age = json["age"].as_double(-1.0);
  out.stats.age_unknown = json["age_unknown"].as_bool();
  out.stats.late = json["late"].as_bool();
  out.parameter = json["parameter"].as_string();
  out.on = json["on"].as_bool(true);
  return out;
}

}  // namespace

Json endpoints_json(const std::vector<TopicEndpoint>& endpoints) {
  Json out = Json::array();
  for (const auto& endpoint : endpoints) {
    Json json = Json::object();
    json["topic"] = endpoint.topic;
    json["type"] = endpoint.type;
    json["node"] = endpoint.node;
    json["node_class"] = endpoint.node_class;
    if (endpoint.node_id != 0) json["node_id"] = app_tag("", endpoint.node_id, 16).substr(1);
    json["publisher"] = endpoint.publisher;
    if (endpoint.qos.depth) json["depth"] = static_cast<double>(*endpoint.qos.depth);  // 없으면 KEEP_ALL
    json["latched"] = endpoint.qos.latched();
    json["lifespan"] = endpoint.qos.lifespan;
    json["deadline"] = endpoint.qos.deadline;
    if (endpoint.publisher) json["parameter"] = endpoint.parameter, json["on"] = endpoint.on;
    if (!endpoint.publisher) {
      json["received"] = static_cast<double>(endpoint.stats.received);
      json["dropped"] = static_cast<double>(endpoint.stats.dropped);
      json["expired"] = static_cast<double>(endpoint.stats.expired);
      json["deadline_missed"] = static_cast<double>(endpoint.stats.deadline_missed);
      json["incompatible"] = static_cast<double>(endpoint.stats.incompatible);
      json["age"] = endpoint.stats.age;
      json["age_unknown"] = endpoint.stats.age_unknown;
      json["late"] = endpoint.stats.late;
    }
    out.push(std::move(json));
  }
  return out;
}

TopicDetail topic_detail(Context& context, const std::string& topic) {
  TopicDetail detail;
  detail.topic = topic;
  const auto add = [&](TopicEndpoint endpoint, const std::string& app, const std::string& id) {
    if (endpoint.topic != topic) return;
    if (detail.type.empty()) detail.type = endpoint.type;
    const bool publisher = endpoint.publisher;
    (publisher ? detail.publishers : detail.subscriptions).push_back({std::move(endpoint), app, id});
  };
  char self[17];
  std::snprintf(self, sizeof(self), "%016llx", static_cast<unsigned long long>(context.id()));
  for (auto& endpoint : context.topics().endpoints()) add(std::move(endpoint), context.name(), self);  // 내 것은 바로 (네트워크가 없어도)
  if (const auto* network = context.peer_network(); network != nullptr) {
    for (const auto& service : network->remote_services()) {
      if (service.rfind(kAppService, 0) != 0) continue;
      const std::string id = service.substr(std::string(kAppService).size());
      if (id == self) continue;
      const std::uint64_t number = std::strtoull(id.c_str(), nullptr, 16);
      std::string app = app_name(number);
      try {
        // App 을 짚는다 — 안 짚으면 지금 스레드의 대상 (viz 가 보는 로봇) 에게만 물어 다른 App 은 답이 없다
        const auto reply = Json::parse(context.services().call<msgs::Empty, msgs::String>(service, {}, app_id(number)).data);
        if (!reply || !(*reply)["endpoints"].is_array()) throw i18n::Error("srf-engine.topic_detail.the_answer_has_no_endpoints");
        app = (*reply)["app"].as_string();
        for (const auto& entry : (*reply)["endpoints"].as_array()) add(endpoint_from(entry), app, id);
      } catch (const std::exception&) {
        detail.unknown.push_back(app_tag(app.empty() ? "?" : app, number));
      }
    }
  }
  const auto order = [](const AppEndpoint& a, const AppEndpoint& b) { return std::tie(a.app, a.app_id, a.node) < std::tie(b.app, b.app_id, b.node); };
  std::stable_sort(detail.publishers.begin(), detail.publishers.end(), order);
  std::stable_sort(detail.subscriptions.begin(), detail.subscriptions.end(), order);
  return detail;
}

}  // namespace srf_engine::net
