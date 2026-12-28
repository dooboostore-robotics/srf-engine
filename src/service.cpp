#include "srf_engine/service.hpp"

#include <algorithm>
#include <utility>
#include <vector>

#include "srf_engine/log/log.hpp"

namespace srf_engine {

namespace detail {

namespace {
thread_local ServiceCall* t_call = nullptr;
}

void check_node(const ServiceBase& service, const net::AppFilter& to, std::uint64_t self) {
  static const net::detail::NodeName none;
  const auto& node = service.node ? *service.node : none;
  const std::string app = net::app_name(self);
  if (!to.names_node() || to.matches(self, app, node.node, node.id)) return;
  throw i18n::Error("srf-engine.service.another_node_serves_it", service.name.c_str(), net::to_string(to).c_str(), (net::app_tag(app, self) + ":" + (node.node.empty() ? "?" : net::app_tag(node.node, node.id, 6))).c_str());
}

ServiceCall::ServiceCall(ServiceBase& service) : service_(service), outer_(t_call) {
  std::lock_guard<std::mutex> lock(service.calls_mutex);
  if (service.closed) net::detail::calling_node() = nullptr;  // 부른 노드의 이름을 다음 부름에 남기지 않는다
  if (service.closed) throw ServiceNotFoundError("no server for service '" + service.name + "'");
  ++service.calls;
  t_call = this;
}

ServiceCall::~ServiceCall() {
  t_call = outer_;
  std::lock_guard<std::mutex> lock(service_.calls_mutex);
  if (--service_.calls == 0) service_.calls_cv.notify_all();
}

bool ServiceCall::inside(const ServiceBase& service) {
  for (const auto* call = t_call; call != nullptr; call = call->outer_) if (&call->service_ == &service) return true;
  return false;
}

}  // namespace detail

void ServiceServer::destroy() {
  auto service = service_.lock();
  auto state = state_.lock();
  if (!service || !state) {
    return;
  }
  std::function<void()> hook;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    auto it = state->services.find(service->name);
    if (it != state->services.end() && it->second == service) {
      state->services.erase(it);
    }
    hook = state->change_hook;
  }
  service_.reset();
  if (hook) {
    hook();
  }
  const bool inside = detail::ServiceCall::inside(*service);
  std::unique_lock<std::mutex> lock(service->calls_mutex);
  service->closed = true;
  while (!inside && !service->calls_cv.wait_for(lock, std::chrono::seconds(2), [&] { return service->calls == 0; }))
    system_log(LogLevel::Warn, "srf.service", "service '%s': waiting for a running handler before it closes", service->name.c_str());
}

ServiceRegistry::ServiceRegistry() : state_(std::make_shared<detail::ServiceState>()) {}
ServiceRegistry::~ServiceRegistry() { shutdown(); }

void ServiceRegistry::notify_change(const std::shared_ptr<detail::ServiceState>& state) {
  std::function<void()> hook;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    hook = state->change_hook;
  }
  if (hook) {
    hook();
  }
}

namespace detail {

namespace {
std::shared_ptr<const ServiceEvents> listened(ServiceState& state, const std::string& service) {
  std::shared_ptr<const ServiceEvents> events;
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    events = state.events;
  }
  return events && (state.recorders.load(std::memory_order_relaxed) > 0 || events->wanted(service)) ? events : nullptr;
}
void set_client(msgs::ServiceEvent& event, std::uint64_t app, const net::detail::NodeName* node) {
  event.client_app = app;
  if (app != 0) event.client_app_name = net::app_name(app);
  if (node != nullptr) event.client_node = node->node;
}
}  // namespace

ServiceEventCall::ServiceEventCall(const std::weak_ptr<ServiceState>& state, const ServiceBase& service, const void* request, bool remote) : service_(service) {
  const auto* caller = std::exchange(net::detail::calling_node(), nullptr);
  const auto alive = state.lock();
  if (!alive) return;
  try {
    events_ = listened(*alive, service.name);
    if (!events_) return;
    static std::atomic<std::int64_t> next{1};
    event_.event_type = msgs::ServiceEvent::REQUEST_RECEIVED;
    event_.sequence_number = next.fetch_add(1, std::memory_order_relaxed);
    if (remote) set_client(event_, net::detail::handling_origin(), net::detail::handling_node());
    else set_client(event_, alive->self_id, caller);
    events_->publish(service.name, event_, service.request_type, request, service.introspection);
  } catch (...) {  // 알리지 못해도 서비스는 돈다
  }
}

void ServiceEventCall::reply(const void* response, const char* error) noexcept {
  if (!events_) return;
  try {
    event_.event_type = msgs::ServiceEvent::RESPONSE_SENT;
    event_.ok = error == nullptr;
    if (error != nullptr && service_.introspection == ServiceIntrospection::Contents) event_.error = error;
    events_->publish(service_.name, event_, service_.response_type, response, service_.introspection);
  } catch (...) {
  }
}

void ServiceEventCall::lost(const std::shared_ptr<ServiceState>& state, const std::string& service, const net::detail::NodeName* node, const char* error) noexcept {
  try {
    const auto events = listened(*state, service);
    if (!events) return;
    msgs::ServiceEvent event;
    event.event_type = msgs::ServiceEvent::RESPONSE_RECEIVED;
    set_client(event, state->self_id, node);
    event.ok = false;
    event.error = error;
    events->publish(service, std::move(event), std::type_index(typeid(void)), nullptr, ServiceIntrospection::Metadata);
  } catch (...) {
  }
}

}  // namespace detail

void ServiceRegistry::set_events(std::shared_ptr<const detail::ServiceEvents> events) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->events = std::move(events);
}
void ServiceRegistry::record_events(bool on) { state_->recorders.fetch_add(on ? 1 : -1, std::memory_order_relaxed); }

void ServiceRegistry::set_remote_call(detail::RemoteServiceCall hook) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->remote_call = std::move(hook);
}

void ServiceRegistry::set_remote_owners(detail::RemoteOwners hook) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->remote_owners = std::move(hook);
}

std::set<std::uint64_t> ServiceRegistry::owners(const std::string& name, const net::AppFilter& to) const {
  detail::RemoteOwners remote;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    remote = state_->remote_owners;
    if (!remote) return state_->services.count(name) != 0 && to.matches(state_->self_id) ? std::set<std::uint64_t>{state_->self_id} : std::set<std::uint64_t>{};
  }
  return remote(name, to);
}

void ServiceRegistry::set_self(std::uint64_t id) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->self_id = id;
}

void ServiceRegistry::set_change_hook(std::function<void()> hook) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->change_hook = std::move(hook);
}

std::optional<std::pair<std::type_index, std::type_index>> ServiceRegistry::service_types(
    const std::string& name) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->services.find(name);
  if (found == state_->services.end()) {
    return std::nullopt;
  }
  return std::make_pair(found->second->request_type, found->second->response_type);
}

std::any ServiceRegistry::invoke_any(const std::string& name, const std::any& request) const {
  std::shared_ptr<detail::ServiceBase> service;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    const auto found = state_->services.find(name);
    if (found == state_->services.end()) {
      return {};
    }
    service = found->second;
  }
  if (service->request_type != std::type_index(request.type())) {
    return {};
  }
  return service->invoke(request);
}

std::vector<std::uint8_t> ServiceRegistry::invoke_encoded(
    const std::string& name, const std::any& request,
    const detail::ServiceResponseEncoder& encoder) const {
  std::shared_ptr<detail::ServiceBase> service;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    const auto found = state_->services.find(name);
    if (found == state_->services.end()) {
      return {};
    }
    service = found->second;
  }
  if (service->request_type != std::type_index(request.type())) {
    return {};
  }
  return service->invoke_encoded(request, encoder);
}

void ServiceRegistry::check_node(const std::string& name, const net::AppFilter& to) const {
  std::shared_ptr<detail::ServiceBase> service;
  std::uint64_t self = 0;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    const auto found = state_->services.find(name);
    if (found == state_->services.end()) return;
    service = found->second, self = state_->self_id;
  }
  detail::check_node(*service, to, self);
}

bool ServiceRegistry::has_service(const std::string& name) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->services.count(name) != 0;
}

bool ServiceRegistry::reentrant(const std::string& name) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->services.find(name);
  return found != state_->services.end() && found->second->reentrant;
}

std::vector<std::string> ServiceRegistry::names() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<std::string> result;
  result.reserve(state_->services.size());
  for (const auto& [name, service] : state_->services) {
    (void)service;
    result.push_back(name);
  }
  std::sort(result.begin(), result.end());
  return result;
}

void ServiceRegistry::shutdown() {
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->stopping = true;
    state_->services.clear();
    state_->remote_call = {};
    state_->events = nullptr;
  }
  notify_change(state_);
}

}  // namespace srf_engine
