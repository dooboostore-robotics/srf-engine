#pragma once

#include <any>
#include <atomic>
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

// ROS 2 callback group. 기본은 MutuallyExclusive: 한 노드의 구독/타이머 콜백은 서로 동시에 돌지 않아
// 노드 멤버에 락이 필요 없다 (노드끼리는 병렬). Reentrant는 노드 줄을 거치지 않고 바로 Executor로 간다.
// 서비스 핸들러는 노드 줄에 넣지 않는다 (동기 호출 데드락을 피하려고): 이 App 안에서 부르면 부른 스레드에서 돈다.
// 다른 App 이 부르면 그 App 들의 요청이 한 줄로 차례로 돌고 (MutuallyExclusive), Reentrant 인 서비스만 저마다 자기 줄에서 돈다: 다른 서비스가 오래 걸려도 바로 (비상 정지)
enum class CallbackGroup { MutuallyExclusive, Reentrant };

class ServiceNotFoundError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};
class ServiceTypeError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class ServiceTimeoutError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

inline constexpr const char* SERVICE_EVENT_SUFFIX = "/_service_event";
// 서비스가 불린 것을 <서비스>/_service_event 로 얼마나 알리나 (ROS 2 configure_introspection 의 METADATA · CONTENTS). 듣는 곳 (구독 · 녹화기) 이 있을 때만 낸다
//   Metadata: 누가 언제 불렀는지만. 비밀번호 · 열쇠 · 터미널에 친 글처럼 파일이나 화면에 남으면 안 되는 것이 오가는 서비스
enum class ServiceIntrospection { Metadata, Contents };

namespace detail {

using ServiceResponseEncoder =
    std::function<std::vector<std::uint8_t>(std::type_index, const void*)>;

struct ServiceBase {
  std::string name;
  std::type_index request_type{typeid(void)};
  std::type_index response_type{typeid(void)};
  std::string type_name;
  ServiceIntrospection introspection = ServiceIntrospection::Contents;
  bool reentrant = false;
  const net::detail::NodeName* node = nullptr;  // 만든 노드 (nullptr = 노드 없이)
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

// to 에 노드가 적혀 있는데 이 서비스를 낸 노드가 아니면 std::runtime_error. self: 이 App 의 id
void check_node(const ServiceBase& service, const net::AppFilter& to, std::uint64_t self);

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

// 불린 것을 내는 길 (Context 가 단다)
struct ServiceEvents {
  std::function<bool(const std::string& service)> wanted;  // 이 이벤트를 듣는 곳이 있나
  // event 의 내용을 채워 낸다. value: 요청이나 답 (nullptr = 없다)
  std::function<void(const std::string& service, msgs::ServiceEvent event, std::type_index type, const void* value, ServiceIntrospection introspection)> publish;
};

struct ServiceState {
  mutable std::mutex mutex;
  std::shared_ptr<const ServiceEvents> events;
  std::atomic<int> recorders{0};  // 모두 담는 녹화기의 수
  std::unordered_map<std::string, std::shared_ptr<ServiceBase>> services;
  RemoteServiceCall remote_call;
  RemoteOwners remote_owners;
  std::function<void()> change_hook;
  std::uint64_t self_id = 0;  // 이 App (Context::id) — call(…, to) 가 이 App 을 고르면 로컬 서비스로
  bool stopping = false;
};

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
