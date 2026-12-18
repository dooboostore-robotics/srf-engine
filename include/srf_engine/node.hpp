#pragma once

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/time/timer.hpp"
#include "srf_engine/topic.hpp"

namespace srf_engine {

// ROS 2 callback group. 기본은 MutuallyExclusive: 한 노드의 구독/타이머 콜백은 서로 동시에 돌지 않아
// 노드 멤버에 락이 필요 없다 (노드끼리는 병렬). Reentrant는 노드 줄을 거치지 않고 바로 Executor로 간다.
// 서비스 핸들러는 지금도 호출한 쪽 스레드에서 돈다 (동기 호출 데드락을 피하려고 줄에 넣지 않는다).
enum class CallbackGroup { MutuallyExclusive, Reentrant };

// srf 노드의 기본형: Context를 반드시 가진다. 이름은 Context 안에서 유일해야 한다.
// 파라미터를 선언해서 가지며, 실행 중에 publish/subscribe/service/timer를 만든다.
class Node {
 public:
  Node(Context& context, std::string name = {}, std::map<std::string, ParamValue> parameters = {});
  virtual ~Node();

  Node(const Node&) = delete;
  Node& operator=(const Node&) = delete;

  [[nodiscard]] const std::string& name() const { return name_; }
  [[nodiscard]] Context& context() { return context_; }
  [[nodiscard]] const Context& context() const { return context_; }
  [[nodiscard]] double now() const { return context_.now(); }
  [[nodiscard]] NodeLogger& logger() { return *logger_; }

  // 이 노드가 만든 타이머/구독/서비스를 정리한다 (여러 번 불러도 안전).
  void shutdown();

  // 이 노드가 쓰는 토픽·서비스·액션. kind: publisher · subscriber · service · client · action_server · action_client.
  // 부모 클래스가 publish/subscribe/create_service/call_service 때 기록하고, diagnostics 의 "node/<이름>" status 로 낸다.
  struct Interface {
    std::string kind;
    std::string name;
    std::string type;
  };
  [[nodiscard]] std::vector<Interface> interfaces() const;
  // Node 를 거치지 않고 만드는 것(ActionServer · ActionClient)이 스스로 알린다. 같은 kind·name 은 한 번만 남는다.
  void record_interface(std::string_view kind, const std::string& name, std::string_view type);
  // 지금 이 노드: 위 목록(key "<kind>/<name>", value 타입)과 파라미터 값(key "param/<이름>").
  [[nodiscard]] msgs::DiagnosticStatus diagnostic_status() const;

  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback,
                            QoS qos = QOS_DEFAULT, CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    record_interface("subscriber", topic, msgs::message_type_name<T>());
    auto subscription = context_.topics().subscribe<T>(topic, std::move(callback), qos, strand_for(group));
    // 타입 소거해 두었다가 Node가 소멸할 때 정리한다. (TopicRegistry도 자체적으로 구독을 보관한다)
    subscriptions_.push_back(subscription.base());
    return subscription;
  }
  // 거르는 구독 (TopicRegistry::subscribe 와 같다): 내용으로 · 보낸 App 으로
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            std::function<bool(const T&)> where, CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    return subscribe<T>(topic, std::move(callback), qos, net::AppFilter{}, std::move(where), group);
  }
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            net::AppFilter from, std::function<bool(const T&)> where = {},
                            CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    record_interface("subscriber", topic, msgs::message_type_name<T>());
    auto subscription =
        context_.topics().subscribe<T>(topic, std::move(callback), qos, std::move(from), std::move(where), strand_for(group));
    subscriptions_.push_back(subscription.base());
    return subscription;
  }

  // 같은 토픽을 자주 발행하면 손잡이를 만들어 두고 쓴다 (publish마다 이름 조회가 없다).
  template <class T>
  Publisher<T> create_publisher(const std::string& topic, QoS qos = QOS_DEFAULT) {
    record_interface("publisher", topic, msgs::message_type_name<T>());
    return context_.topics().create_publisher<T>(topic, qos);
  }

  template <class T>
  void publish(const std::string& topic, T message, QoS qos = QOS_DEFAULT) {
    record_interface("publisher", topic, msgs::message_type_name<T>());
    context_.topics().publish<T>(topic, std::move(message), qos);
  }

  // 특정 App 에게만 (net::app_named("robot1") · net::app_id): 연결된 peer 중 맞는 것에게만 나간다
  template <class T>
  void publish(const std::string& topic, T message, QoS qos, const net::AppFilter& to) {
    record_interface("publisher", topic, msgs::message_type_name<T>());
    context_.topics().publish<T>(topic, std::move(message), qos, to);
  }

  template <class T>
  void publish(const std::string& topic, std::shared_ptr<const T> message, QoS qos = QOS_DEFAULT) {
    record_interface("publisher", topic, msgs::message_type_name<T>());
    context_.topics().publish<T>(topic, std::move(message), qos);
  }

  Timer create_timer(double period, std::function<void()> callback,
                     CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    Timer timer = context_.timers().create(period, std::move(callback), name_, strand_for(group));
    timers_.push_back(timer);
    return timer;
  }

  template <class Req, class Res>
  ServiceServer create_service(const std::string& service_name, std::function<Res(const Req&)> handler) {
    record_interface("service", service_name, msgs::message_type_name<Req>());
    ServiceServer server = context_.services().create_service<Req, Res>(service_name, std::move(handler));
    services_.push_back(server);
    return server;
  }

  template <class Req, class Res>
  Res call_service(const std::string& service_name, const Req& request) {
    record_interface("client", service_name, msgs::message_type_name<Req>());
    return context_.services().call<Req, Res>(service_name, request);
  }

  template <class T>
  Parameter<T> declare_parameter(const std::string& parameter_name, T default_value,
                                 std::function<bool(const T&)> validator = {},
                                 std::function<void(const T&)> on_change = {}) {
    return context_.parameters().declare<T>(name_, parameter_name, std::move(default_value), std::move(validator),
                                            std::move(on_change));
  }

  // ROS 2 declare_parameter(name, default, descriptor) 와 같다: descriptor.read_only · description 을 쓴다
  template <class T>
  Parameter<T> declare_parameter(const std::string& parameter_name, T default_value, const msgs::rcl_interfaces::ParameterDescriptor& descriptor,
                                 std::function<bool(const T&)> validator = {}, std::function<void(const T&)> on_change = {}) {
    return context_.parameters().declare<T>(name_, parameter_name, std::move(default_value), std::move(validator), std::move(on_change),
                                            descriptor.read_only, descriptor.description);
  }

  Parameter<std::string> declare_parameter(const std::string& parameter_name, const char* default_value,
                                           const msgs::rcl_interfaces::ParameterDescriptor& descriptor,
                                           std::function<bool(const std::string&)> validator = {},
                                           std::function<void(const std::string&)> on_change = {}) {
    return declare_parameter<std::string>(parameter_name, std::string(default_value == nullptr ? "" : default_value), descriptor,
                                          std::move(validator), std::move(on_change));
  }

  Parameter<std::int64_t> declare_parameter(const std::string& parameter_name, int default_value,
                                            const msgs::rcl_interfaces::ParameterDescriptor& descriptor,
                                            std::function<bool(const std::int64_t&)> validator = {},
                                            std::function<void(const std::int64_t&)> on_change = {}) {
    return declare_parameter<std::int64_t>(parameter_name, static_cast<std::int64_t>(default_value), descriptor, std::move(validator),
                                           std::move(on_change));
  }

  Parameter<std::string> declare_parameter(const std::string& parameter_name, const char* default_value,
                                           std::function<bool(const std::string&)> validator = {},
                                           std::function<void(const std::string&)> on_change = {}) {
    return context_.parameters().declare<std::string>(
        name_, parameter_name, std::string(default_value == nullptr ? "" : default_value), std::move(validator),
        std::move(on_change));
  }

  Parameter<std::int64_t> declare_parameter(const std::string& parameter_name, int default_value,
                                            std::function<bool(const std::int64_t&)> validator = {},
                                            std::function<void(const std::int64_t&)> on_change = {}) {
    return declare_parameter<std::int64_t>(parameter_name, static_cast<std::int64_t>(default_value),
                                           std::move(validator), std::move(on_change));
  }

  [[nodiscard]] ParamValue get_parameter(const std::string& parameter_name) const {
    return context_.parameters().get(name_, parameter_name);
  }

  template <class T>
  [[nodiscard]] T get_parameter_as(const std::string& parameter_name) const {
    return context_.parameters().get_as<T>(name_, parameter_name);
  }

  void set_parameter(const std::string& parameter_name, const ParamValue& value) {
    context_.parameters().set(name_, parameter_name, value);
  }

  template <class T>
  void set_parameter(const std::string& parameter_name, const T& value) {
    context_.parameters().set<T>(name_, parameter_name, value);
  }

  void set_parameter(const std::string& parameter_name, int value) {
    context_.parameters().set<std::int64_t>(name_, parameter_name, static_cast<std::int64_t>(value));
  }

 private:
  void create_parameter_services();
  void restart_diagnostics(double period);
  void publish_diagnostics();
  [[nodiscard]] std::shared_ptr<Strand> strand_for(CallbackGroup group) const {
    return group == CallbackGroup::MutuallyExclusive ? strand_ : nullptr;
  }

  Context& context_;
  std::shared_ptr<Strand> strand_ = std::make_shared<Strand>(context_.executor());
  std::string name_;
  Parameter<std::string> log_level_;
  std::unique_ptr<NodeLogger> logger_;
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscriptions_;
  std::vector<Timer> timers_;
  std::vector<ServiceServer> services_;
  mutable std::mutex interfaces_mutex_;
  std::vector<Interface> interfaces_;
  Parameter<double> diagnostics_period_;
  Timer diagnostics_timer_;
};

}  // namespace srf_engine
