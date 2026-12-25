#include "srf_engine/context.hpp"

#include <filesystem>

#include "net/session.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_engine/util/i18n.hpp"

#include <memory>
#include <random>
#include <stdexcept>
#include <utility>

namespace srf_engine {

namespace {

std::uint64_t new_app_id(const net::PeerNetworkOptions& network) {
  std::random_device device;
  std::uint64_t id = 0;
  while (id == 0) id = (static_cast<std::uint64_t>(device()) << 32) ^ device();
  if (!network.enabled() || !network.security_on() || network.secret_key.empty()) return id;
  return (id & ~std::uint64_t{0xffffffff}) | net::key_mark(net::key_pair(net::parse_secret_key(network.secret_key, "the secret key of this App")).open);
}

// 이름은 하나: 기본값("srf")이 아닌 쪽을 다른 쪽에도 쓴다.
Context::Options unify_names(Context::Options options) {
  static const std::string kDefault = Context::Options{}.name;
  if (options.network.name == kDefault) {
    options.network.name = options.name;
  } else if (options.name == kDefault) {
    options.name = options.network.name;
  }
  return options;
}

}  // namespace

Context::Context() : Context(Options{}) {}

Context::Context(Options options_in)
    : Context(unify_names(options_in), new_app_id(options_in.network)) {}

Context::Context(Options options, std::uint64_t id)
    : name_(std::move(options.name)),
      artifacts_directory_(options.artifacts_directory.empty() ? std::string() : (std::filesystem::path(options.artifacts_directory) / name_).string()),
      packages_(std::move(options.packages)),
      remappings_(std::move(options.remappings)),
      remapping_used_(remappings_.size()),
      id_(id),
      time_source_(options.time_source ? std::move(options.time_source) : std::make_shared<SystemTimeSource>()),
      executor_(std::make_unique<Executor>(options.executor_threads)),
      topics_(std::make_unique<TopicRegistry>(*executor_)),
      services_(std::make_unique<ServiceRegistry>()),
      timers_(std::make_unique<TimerManager>(*time_source_, *executor_)),
      wall_timers_(std::make_unique<TimerManager>(wall_time_, *executor_)),
      parameters_(std::make_unique<ParameterManager>(std::move(options.parameters))),
      sensors_(std::make_unique<sensor::SensorManager>()) {
  net::check_app_name(name_);
  for (const auto& rule : remappings_) {
    if (rule.from.empty() || rule.to.empty()) throw i18n::ErrorOf<std::invalid_argument>("remappings: both from and to are needed ('%s:=%s')", rule.from.c_str(), rule.to.c_str());
  }
  if (!artifacts_directory_.empty()) std::filesystem::create_directories(artifacts_directory_);  // 없으면 만든다 (실패하면 예외 — 쓸 수 없는 폴더를 늦게 알지 않게)
  topics_->set_time(time_source_, *timers_);
  sensors_->set_time_source(time_source_.get());
  services_->set_self(id_);
  auto events = std::make_shared<detail::ServiceEvents>();
  events->wanted = [this](const std::string& service) { return topics_->subscription_count(service + SERVICE_EVENT_SUFFIX) > 0; };
  events->publish = [this](const std::string& service, msgs::ServiceEvent event, std::type_index type, const void* value, ServiceIntrospection introspection) {
    using Event = msgs::ServiceEvent;
    event.stamp = now();
    const auto type_name = net::rpc_type_name(type);
    if (type_name) event.type = *type_name;
    if (value == nullptr) {
      event.contents = Event::NONE;
    } else if (introspection == ServiceIntrospection::Metadata) {
      event.contents = Event::WITHHELD;
    } else {
      if (event.event_type == Event::REQUEST_RECEIVED) event.data = net::encode_rpc_request(service, type, value);
      else event.data = net::encode_rpc_response(service, type, value);
      const bool known = type_name && !(event.data.empty() && type == std::type_index(typeid(SendGoalRequest)));  // goal 은 액션마다의 코덱이 따로 있다
      event.contents = known ? Event::INCLUDED : Event::UNKNOWN_TYPE;
    }
    topics_->publish(service + SERVICE_EVENT_SUFFIX, std::move(event), QOS_KEEP_ALL);
  };
  services_->set_events(std::move(events));
  net::detail::remember_app(id_, name_);  // 내 이름도 이름표에 (peer 들에게 알릴 때 · 필터가 이 App 을 고를 때)
  if (options.network.enabled()) {
    peer_network_ = std::make_unique<net::PeerNetwork>(*this, std::move(options.network));
  }
  if (options.publish_parameter_events) {
    parameters_->set_event_callback([this](const ParameterEvent& event) {
      ParameterEvent told = event;
      if (secret_parameter(event.name, event.new_value)) {  // 붙은 App 모두에게 간다: 바뀌었다는 것만
        told.new_value = std::string(kHiddenParam);
        if (told.old_value) told.old_value = std::string(kHiddenParam);
      }
      topics_->publish(resolve_name(event.node, "parameter_events"), told, QOS_PARAMETER_EVENTS, event.node);
    });
  }
}

Context::~Context() { shutdown(); }

const std::string& Context::resolve_name(const std::string& node, const std::string& name) const {
  for (std::size_t i = 0; i < remappings_.size(); ++i) {
    const Remapping& rule = remappings_[i];
    if (rule.from != name || (!rule.node.empty() && rule.node != node)) continue;
    // publish 마다 불린다: 이미 켜져 있으면 쓰지 않는다 (스레드끼리 캐시 줄을 다투지 않게)
    if (!remapping_used_[i].load(std::memory_order_relaxed)) remapping_used_[i].store(true, std::memory_order_relaxed);
    return rule.to;
  }
  return name;
}

std::vector<std::string> Context::unused_remappings() const {
  std::vector<std::string> unused;
  for (std::size_t i = 0; i < remappings_.size(); ++i) {
    if (remapping_used_[i].load(std::memory_order_relaxed)) continue;
    const Remapping& rule = remappings_[i];
    unused.push_back((rule.node.empty() ? "" : rule.node + ":") + rule.from + ":=" + rule.to);
  }
  return unused;
}

void Context::register_node(const std::string& name) {
  std::lock_guard<std::mutex> lock(node_mutex_);
  if (!node_names_.insert(name).second) {
    throw i18n::Error("two nodes have the name '%s': give each a name when one class is made several times", name.c_str());
  }
}

std::vector<std::string> Context::node_names() const {
  std::lock_guard<std::mutex> lock(node_mutex_);
  return {node_names_.begin(), node_names_.end()};
}

void Context::shutdown() {
  if (shutdown_) {
    return;
  }
  shutdown_ = true;
  // 하드웨어 루프부터 멈춘다 (Sensor 의 발행이 아래 토픽 · 실행기 정리와 겹치지 않게)
  sensors_->stop();
  // 남은 노드의 진단을 끈다 (DIAGNOSTIC_OFF): 정상으로 나간 App 이 다른 App 의 진단에 STALE 로 남지 않게. 네트워크가 닫히기 전에
  for (const auto& node : node_names()) topics_->set_publishing(resolve_name(node, DIAGNOSTICS_TOPIC_NAME), node, false);
  topics_->tell_closing();
  if (peer_network_) {
    peer_network_->shutdown();
  }
  // 콜백이 더 이상 새 일을 만들지 못하게 한 뒤, 큐에 남은 실행을 기다린다.
  timers_->shutdown();
  wall_timers_->shutdown();
  services_->shutdown();
  topics_->shutdown();
  executor_->join();
  executor_->shutdown();
}

}  // namespace srf_engine
