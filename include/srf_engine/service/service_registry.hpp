#pragma once

#include <any>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/origin_scope.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/service/callback_group.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_event_call.hpp"
#include "srf_engine/service/service_events.hpp"
#include "srf_engine/service/service_impl.hpp"
#include "srf_engine/service/service_introspection.hpp"
#include "srf_engine/service/service_not_found_error.hpp"
#include "srf_engine/service/service_server.hpp"
#include "srf_engine/service/service_state.hpp"
#include "srf_engine/service/service_timeout_error.hpp"
#include "srf_engine/service/service_type_error.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

// 서비스 이름 -> 서버 하나. 로컬 서버가 있으면 직접(동기) 실행하고,
// 없으면 PeerNetwork가 설정한 remote_call로 원격 피어에 포워딩한다.
// 핸들러 예외는 호출자에게 그대로 전파된다.
class ServiceRegistry {
 public:
  ServiceRegistry();
  ~ServiceRegistry();

  ServiceRegistry(const ServiceRegistry&) = delete;
  ServiceRegistry& operator=(const ServiceRegistry&) = delete;

  template <class Req, class Res>
  ServiceServer create_service(const std::string& name, std::function<Res(const Req&)> handler, ServiceIntrospection introspection = ServiceIntrospection::Contents,
                               CallbackGroup group = CallbackGroup::MutuallyExclusive, const net::detail::NodeName* node = nullptr) {
    auto state = state_;
    auto service = std::make_shared<detail::ServiceImpl<Req, Res>>();
    service->name = name;
    service->request_type = std::type_index(typeid(Req));
    service->response_type = std::type_index(typeid(Res));
    service->type_name = std::string(msgs::message_type_name<Req>()) + " -> " + std::string(msgs::message_type_name<Res>());
    service->reentrant = group == CallbackGroup::Reentrant;
    service->handler = std::move(handler);
    service->state = state;
    service->introspection = introspection;
    service->node = node;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->stopping) {
        throw i18n::Error("srf-engine.service.the_serviceregistry_has_shut_down");
      }
      if (state->services.count(name) != 0) {
        throw std::runtime_error("service '" + name + "' already has a server");
      }
      state->services.emplace(name, service);
    }
    notify_change(state);
    return ServiceServer(state, service);
  }

  template <class Req, class Res>
  Res call(const std::string& name, const Req& request) {
    return call<Req, Res>(name, request, net::AppFilter{});
  }
  // 고른 App 의 것만 부른다 ({"pak"} · {"/pa.*/"} · net::app_id). 주인이 둘 이상 맞으면 후보를 적은 std::invalid_argument. 노드까지 적었으면 ({"pak:arm"}) App 부분으로 주인을 찾고, 그 서비스를 다른 노드가 내면 std::runtime_error. 고르지 않으면 이 App 의 것, 없으면 가장 가까운 App 의 것
  template <class Req, class Res>
  Res call(const std::string& name, const Req& request, const net::AppFilter& to) {
    auto state = state_;
    const auto* node = std::exchange(net::detail::calling_node(), nullptr);  // Node::call_service 가 건 것. 아래의 두 길이 꺼내 간다
    std::shared_ptr<detail::ServiceBase> service;
    detail::RemoteServiceCall remote;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      auto it = state->services.find(name);
      if (it != state->services.end() && !to.matches(state->self_id)) {
        it = state->services.end();  // 내 것이 있어도 고른 App 이 아니다
      }
      if (it == state->services.end()) {
        remote = state->remote_call;
      } else {
        service = it->second;
      }
    }
    if (service && !to.any() && to.exact() == 0) net::detail::refuse_many(name, to, owners(name, to));  // 내 것 말고 다른 App 의 것도 맞나
    if (service) detail::check_node(*service, to, state->self_id);
    if (!service) {
      if (remote) {
        std::any response;
        try {
          net::detail::calling_node() = node;
          response = remote(name, std::type_index(typeid(Req)), &request,
                            std::type_index(typeid(Res)), to);
          if (!response.has_value()) {
            throw i18n::ErrorOf<ServiceNotFoundError>("srf-engine.service.no_server_for_service", name.c_str());
          }
        } catch (const ServiceNotFoundError& error) {
          detail::ServiceEventCall::lost(state, name, node, error.what());
          throw;
        } catch (const ServiceTimeoutError& error) {
          detail::ServiceEventCall::lost(state, name, node, error.what());
          throw;
        }
        if (response.type() != typeid(Res)) {
          throw ServiceTypeError("service '" + name + "' returned " + response.type().name());
        }
        return std::any_cast<Res>(std::move(response));
      }
      const i18n::ErrorOf<ServiceNotFoundError> error("srf-engine.service.no_server_for_service", name.c_str());
      detail::ServiceEventCall::lost(state, name, node, error.what());
      throw error;
    }
    if (service->request_type != std::type_index(typeid(Req)) ||
        service->response_type != std::type_index(typeid(Res))) {
      throw ServiceTypeError("service '" + name + "' is " + service->type_name + ", got " +
                             std::string(msgs::message_type_name<Req>()) + " -> " +
                             std::string(msgs::message_type_name<Res>()));
    }
    std::optional<net::detail::OriginScope> caller;  // 핸들러의 message_origin().node. 다른 App 의 메시지를 처리하던 중이면 그 App 그대로 둔다 (액션의 goal 도 같은 규칙)
    if (net::detail::handling_origin() == 0) caller.emplace(0, node);
    net::detail::calling_node() = node;
    std::any response = service->invoke(std::any(request));
    if (response.type() != typeid(Res)) {
      throw ServiceTypeError("service '" + name + "' returned " + response.type().name());
    }
    return std::any_cast<Res>(std::move(response));
  }

  [[nodiscard]] bool has_service(const std::string& name) const;
  [[nodiscard]] bool reentrant(const std::string& name) const;  // CallbackGroup::Reentrant 로 만든 이 App 의 서비스인가
  [[nodiscard]] std::vector<std::string> names() const;
  [[nodiscard]] std::optional<std::pair<std::type_index, std::type_index>> service_types(
      const std::string& name) const;
  // 다른 App 이 노드까지 골라 불렀다: 이 서비스를 그 노드가 내지 않으면 std::runtime_error
  void check_node(const std::string& name, const net::AppFilter& to) const;
  // 네트워크에서 받은 요청을 로컬 서비스로 실행한다. 없거나 타입이 다르면 빈 any.
  [[nodiscard]] std::any invoke_any(const std::string& name, const std::any& request) const;
  // 응답을 바로 인코딩한다. 서비스가 없거나 요청 타입이 다르면 빈 벡터.
  [[nodiscard]] std::vector<std::uint8_t> invoke_encoded(
      const std::string& name, const std::any& request,
      const detail::ServiceResponseEncoder& encoder) const;

  // 로컬에 서비스가 없을 때 원격 피어로 넘긴다 (PeerNetwork가 설정).
  void set_remote_call(detail::RemoteServiceCall hook);
  void set_remote_owners(detail::RemoteOwners hook);
  // 이 서비스를 내는 App 들 중 to 에 맞는 것 (이 App 도)
  [[nodiscard]] std::set<std::uint64_t> owners(const std::string& name, const net::AppFilter& to = {}) const;
  // 서비스 생성/삭제 시 discovery 갱신용.
  void set_change_hook(std::function<void()> hook);
  // 불린 것을 내는 길 (Context 가 단다)
  void set_events(std::shared_ptr<const detail::ServiceEvents> events);
  // 이 App 의 서비스가 불린 것을 구독이 없어도 모두 낸다 — 이 App 안의 녹화기가 켜고 끈다 (여럿이면 센다)
  void record_events(bool on);
  // 이 App 의 id (Context 가 정한다) — call(…, to) 가 로컬 서비스를 고를지 볼 때
  void set_self(std::uint64_t id);

  void shutdown();

 private:
  static void notify_change(const std::shared_ptr<detail::ServiceState>& state);

  std::shared_ptr<detail::ServiceState> state_;
};

}  // namespace srf_engine
