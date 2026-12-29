#pragma once

#include <memory>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_events.hpp"
#include "srf_engine/service/service_state.hpp"

namespace srf_engine::detail {

// 한 번 불린 것: 만들 때 요청을, done · failed 가 답을 알린다. 듣는 곳이 없으면 아무 일도 하지 않는다
class ServiceEventCall {
 public:
  ServiceEventCall(const std::weak_ptr<ServiceState>& state, const ServiceBase& service, const void* request, bool remote);
  void done(const void* response) noexcept { reply(response, nullptr); }
  void failed(const char* error) noexcept { reply(nullptr, error); }
  // 서버가 답할 수 없었다 (없다 · 시간이 넘었다): 부른 App 이 알린다
  static void lost(const std::shared_ptr<ServiceState>& state, const std::string& service, const net::detail::NodeName* node, const char* error) noexcept;

 private:
  void reply(const void* response, const char* error) noexcept;
  std::shared_ptr<const ServiceEvents> events_;  // nullptr = 듣는 곳이 없다
  const ServiceBase& service_;
  msgs::ServiceEvent event_;
};

}  // namespace srf_engine::detail
