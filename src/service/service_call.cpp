#include "srf_engine/service/service_call.hpp"

#include <mutex>

#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_not_found_error.hpp"

namespace srf_engine::detail {

namespace {
thread_local ServiceCall* t_call = nullptr;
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

}  // namespace srf_engine::detail
