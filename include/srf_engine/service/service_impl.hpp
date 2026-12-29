#pragma once

#include <any>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <typeindex>
#include <typeinfo>
#include <vector>

#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_call.hpp"
#include "srf_engine/service/service_event_call.hpp"
#include "srf_engine/service/service_state.hpp"

namespace srf_engine::detail {

template <class Req, class Res>
struct ServiceImpl final : ServiceBase {
  std::function<Res(const Req&)> handler;
  std::weak_ptr<ServiceState> state;
  Res run(const Req& request, bool remote) {  // 부르는 모든 길이 여기를 지난다
    const ServiceCall running(*this);
    ServiceEventCall call(state, *this, &request, remote);
    try {
      Res response = handler(request);
      call.done(&response);
      return response;
    } catch (const std::exception& error) {
      call.failed(error.what());
      throw;
    } catch (...) {
      call.failed("unknown exception");
      throw;
    }
  }
  std::any invoke(const std::any& request) override { return run(std::any_cast<const Req&>(request), false); }
  std::vector<std::uint8_t> invoke_encoded(const std::any& request,
                                           const ServiceResponseEncoder& encoder) override {
    const Res response = run(std::any_cast<const Req&>(request), true);
    return encoder(std::type_index(typeid(Res)), &response);
  }
};

}  // namespace srf_engine::detail
