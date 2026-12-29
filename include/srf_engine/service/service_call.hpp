#pragma once

#include "srf_engine/service/service_base.hpp"

namespace srf_engine::detail {

// 처리기가 도는 동안. 내려간 서비스면 ServiceNotFoundError
class ServiceCall {
 public:
  explicit ServiceCall(ServiceBase& service);
  ~ServiceCall();
  ServiceCall(const ServiceCall&) = delete;
  ServiceCall& operator=(const ServiceCall&) = delete;
  [[nodiscard]] static bool inside(const ServiceBase& service);  // 이 스레드가 그 처리기 안인가

 private:
  ServiceBase& service_;
  ServiceCall* const outer_;
};

}  // namespace srf_engine::detail
