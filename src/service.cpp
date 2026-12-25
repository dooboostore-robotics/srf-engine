#include "srf_engine/service.hpp"

#include <algorithm>
#include <vector>

#include "srf_engine/log/log.hpp"

namespace srf_engine {

namespace detail {

namespace {
thread_local ServiceCall* t_call = nullptr;
}

ServiceCall::ServiceCall(ServiceBase& service) : service_(service), outer_(t_call) {
  std::lock_guard<std::mutex> lock(service.calls_mutex);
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

bool ServiceRegistry::has_service(const std::string& name) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->services.count(name) != 0;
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
  }
  notify_change(state_);
}

}  // namespace srf_engine
