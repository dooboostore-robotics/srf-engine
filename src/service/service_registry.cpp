#include "srf_engine/service/service_registry.hpp"

#include <algorithm>
#include <any>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <typeindex>
#include <utility>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_events.hpp"
#include "srf_engine/service/service_state.hpp"

namespace srf_engine {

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
