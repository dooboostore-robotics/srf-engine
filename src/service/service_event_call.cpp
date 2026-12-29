#include "srf_engine/service/service_event_call.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_events.hpp"
#include "srf_engine/service/service_introspection.hpp"
#include "srf_engine/service/service_state.hpp"

namespace srf_engine::detail {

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

}  // namespace srf_engine::detail
