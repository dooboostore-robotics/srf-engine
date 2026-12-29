#pragma once

#include <memory>
#include <string>
#include <utility>

#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_state.hpp"

namespace srf_engine {

class ServiceRegistry;

// 서비스 서버 손잡이. destroy()로 내린다: 도는 처리기가 끝날 때까지 기다리니, 처리기가 기다리는 잠금을 쥐고 부르지 않는다 (처리기 안에서 부르면 기다리지 않는다). Node가 만든 서버는 Node가 소멸할 때 정리한다.
class ServiceServer {
 public:
  ServiceServer() = default;

  void destroy();
  [[nodiscard]] bool valid() const { return !service_.expired(); }
  [[nodiscard]] std::string name() const {
    auto service = service_.lock();
    return service ? service->name : std::string{};
  }

 private:
  friend class ServiceRegistry;
  ServiceServer(std::weak_ptr<detail::ServiceState> state, std::shared_ptr<detail::ServiceBase> service)
      : state_(std::move(state)), service_(std::move(service)) {}

  std::weak_ptr<detail::ServiceState> state_;
  std::weak_ptr<detail::ServiceBase> service_;
};

}  // namespace srf_engine
