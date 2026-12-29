#include "srf_engine/service/service_server.hpp"

#include <chrono>
#include <functional>
#include <mutex>

#include "srf_engine/log/log.hpp"
#include "srf_engine/service/service_call.hpp"

namespace srf_engine {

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

}  // namespace srf_engine
