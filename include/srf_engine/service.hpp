#pragma once

#include <any>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine {

class ServiceNotFoundError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};
class ServiceTypeError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

namespace detail {

using ServiceResponseEncoder =
    std::function<std::vector<std::uint8_t>(std::type_index, const void*)>;

struct ServiceBase {
  std::string name;
  std::type_index request_type{typeid(void)};
  std::type_index response_type{typeid(void)};
  std::string type_name;
  // 도는 처리기의 수. ServiceServer::destroy 가 기다린다
  std::mutex calls_mutex;
  std::condition_variable calls_cv;
  int calls = 0;
  bool closed = false;
  virtual ~ServiceBase() = default;
  virtual std::any invoke(const std::any& request) = 0;
  // RPC 응답을 std::any를 거치지 않고 바로 인코딩한다.
  virtual std::vector<std::uint8_t> invoke_encoded(const std::any& request,
                                                   const ServiceResponseEncoder& encoder) = 0;
};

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

using RemoteServiceCall = std::function<std::any(
    const std::string& name, std::type_index request_type, const void* request,
    std::type_index response_type, const net::AppFilter& to)>;

// 이 서비스의 주인 App 들 중 to 에 맞는 것 (이 App 도)
using RemoteOwners = std::function<std::set<std::uint64_t>(const std::string& name, const net::AppFilter& to)>;

struct ServiceState {
  mutable std::mutex mutex;
  std::unordered_map<std::string, std::shared_ptr<ServiceBase>> services;
  RemoteServiceCall remote_call;
  RemoteOwners remote_owners;
  std::function<void()> change_hook;
  std::uint64_t self_id = 0;  // 이 App (Context::id) — call(…, to) 가 이 App 을 고르면 로컬 서비스로
  bool stopping = false;
};

template <class Req, class Res>
struct ServiceImpl final : ServiceBase {
  std::function<Res(const Req&)> handler;
  std::any invoke(const std::any& request) override {
    const ServiceCall call(*this);
    return handler(std::any_cast<const Req&>(request));
  }
  std::vector<std::uint8_t> invoke_encoded(const std::any& request,
                                           const ServiceResponseEncoder& encoder) override {
    const ServiceCall call(*this);
    const Res response = handler(std::any_cast<const Req&>(request));
    return encoder(std::type_index(typeid(Res)), &response);
  }
};

}  // namespace detail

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
  ServiceServer create_service(const std::string& name, std::function<Res(const Req&)> handler) {
    auto state = state_;
    auto service = std::make_shared<detail::ServiceImpl<Req, Res>>();
    service->name = name;
    service->request_type = std::type_index(typeid(Req));
    service->response_type = std::type_index(typeid(Res));
    service->type_name = std::string(msgs::message_type_name<Req>()) + " -> " + std::string(msgs::message_type_name<Res>());
    service->handler = std::move(handler);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->stopping) {
        throw i18n::Error("the ServiceRegistry has shut down");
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
  // 고른 App 의 것만 부른다 ({"pak"} · {"/pa.*/"} · net::app_id). 주인이 둘 이상 맞으면 후보를 적은 std::invalid_argument. 고르지 않으면 이 App 의 것, 없으면 가장 가까운 App 의 것
  template <class Req, class Res>
  Res call(const std::string& name, const Req& request, const net::AppFilter& to) {
    auto state = state_;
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
    if (!service) {
      if (remote) {
        std::any response = remote(name, std::type_index(typeid(Req)), &request,
                                   std::type_index(typeid(Res)), to);
        if (!response.has_value()) {
          throw ServiceNotFoundError("no server for service '" + name + "'");
        }
        if (response.type() != typeid(Res)) {
          throw ServiceTypeError("service '" + name + "' returned " + response.type().name());
        }
        return std::any_cast<Res>(std::move(response));
      }
      throw ServiceNotFoundError("no server for service '" + name + "'");
    }
    if (service->request_type != std::type_index(typeid(Req)) ||
        service->response_type != std::type_index(typeid(Res))) {
      throw ServiceTypeError("service '" + name + "' is " + service->type_name + ", got " +
                             std::string(msgs::message_type_name<Req>()) + " -> " +
                             std::string(msgs::message_type_name<Res>()));
    }
    std::any response = service->invoke(std::any(request));
    if (response.type() != typeid(Res)) {
      throw ServiceTypeError("service '" + name + "' returned " + response.type().name());
    }
    return std::any_cast<Res>(std::move(response));
  }

  [[nodiscard]] bool has_service(const std::string& name) const;
  [[nodiscard]] std::vector<std::string> names() const;
  [[nodiscard]] std::optional<std::pair<std::type_index, std::type_index>> service_types(
      const std::string& name) const;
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
  // 이 App 의 id (Context 가 정한다) — call(…, to) 가 로컬 서비스를 고를지 볼 때
  void set_self(std::uint64_t id);

  void shutdown();

 private:
  static void notify_change(const std::shared_ptr<detail::ServiceState>& state);

  std::shared_ptr<detail::ServiceState> state_;
};

}  // namespace srf_engine
