#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>
#include <vector>

#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/hash.hpp"

namespace srf_engine {

// 노드가 내는 토픽 하나의 스위치 (Node::switch_topic). 모든 노드의 모든 토픽에 있다 — 정하지 않으면 아래 기본값으로 저절로 생긴다.
struct TopicSwitch {
  std::string parameter{};               // bool 파라미터 이름. 비면 enable_<토픽> (이름 바꾸기 전의 토픽. '/' 는 '_', 자기 노드 이름은 뗀다), tf 는 publish_tf. 같은 이름을 여러 토픽에 줘도 된다
  bool on = true;                        // 처음 값
  bool clear = false;                    // 끌 때 빈 것을 한 번 낸다 (latched). 받는 쪽이 빈 것을 "내려라 · 지워라" 로 읽는 토픽 (map · map_markers …) 에는 켜지 않는다
  std::string warning{};                 // 끄면 생기는 일. 있으면 끌 때 WARN, 없으면 INFO
  std::function<void(bool on)> on_change{};  // 바뀐 뒤 (켤 때 새로 만들어 내기 등)
  bool always = false;                   // LifecycleNode 가 inactive 여도 낸다 (rosout · diagnostics · parameter_events · transition_event)
};

// srf 노드의 기본형: Context를 반드시 가진다. 이름은 Context 안에서 유일해야 한다.
// 파라미터를 선언해서 가지며, 실행 중에 publish/subscribe/service/timer를 만든다.
class Node {
 public:
  Node(Context& context, std::string name = {}, std::map<std::string, ParamValue> parameters = {});
  virtual ~Node();

  Node(const Node&) = delete;
  Node& operator=(const Node&) = delete;

  [[nodiscard]] const std::string& name() const { return name_; }
  // 만들 때 무작위로 정하는 64 비트 (0 이 아니다): App 을 다시 켜면 이름은 같고 id 는 바뀐다. 다른 App 은 net::message_origin().node_id 로 본다
  [[nodiscard]] std::uint64_t id() const { return id_; }
  [[nodiscard]] Context& context() { return context_; }
  [[nodiscard]] const Context& context() const { return context_; }
  [[nodiscard]] double now() const { return context_.now(); }
  [[nodiscard]] NodeLogger& logger() { return *logger_; }

  // 이 노드가 만든 타이머/구독/서비스를 정리한다 (여러 번 불러도 안전). 도는 콜백은 끝날 때까지 기다린다 (CallbackGroup::Reentrant 의 것은 기다리지 않는다).
  //   두 노드의 콜백이 동시에 서로를 정리하면 둘 다 끝나지 않는다 (2 초마다 로그에 무엇을 기다리는지)
  // 물려받은 클래스는 소멸자의 첫 줄에서 부른다: ~Node 가 기다릴 때는 그 클래스의 멤버가 이미 없다. 자기 스레드가 있으면 그것부터 끝낸 (join) 뒤에
  virtual void shutdown();

  // 이 노드가 쓰는 토픽 · 서비스 · 액션 이름의 실제 이름 (Context::Options::remappings). 아래 publish/subscribe/… 는 스스로 푼다 —
  // Node 를 거치지 않는 것 (Sensor 가 context().topics() 로 내는 토픽 …) 에 이름을 넘길 때 쓴다
  [[nodiscard]] std::string resolve_name(const std::string& name) const { return context_.resolve_name(name_, name); }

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
  // 지금 이 노드: 위 목록(key "<kind>/<name>", value 타입), 구독이 센 것(key "qos/<토픽>", value to_string(SubscriptionStats)), 파라미터 값(key "param/<이름>").
  // deadline 을 넘겨 안 오고 있거나 (못 내고 있거나) deadline 이 안 맞거나 lifespan 의 나이를 못 재면 WARN.
  [[nodiscard]] msgs::DiagnosticStatus diagnostic_status() const;

  // 토픽을 켜고 끄기: 노드가 내는 토픽마다 bool 파라미터가 하나 있다 (<노드>/set_parameters). 처음 낼 때 저절로 생기지만, 켤 때부터
  //   목록에 보이고 이름 · 처음 값 · 동작을 정하도록 생성자에서 부른다. 먼저 정한 것이 이긴다.
  //   끄면 어디에도 나가지 않는다. 마지막에 0 이 아닌 속도 (Twist) 를 냈으면 0 을 한 번 낸다. latched 는 꺼진 동안 낸 것을 켤 때 바로 낸다.
  void switch_topic(const std::string& topic, TopicSwitch options = {});
  // 지금 내고 있나 — 그 토픽만을 위한 계산을 건너뛸 때 본다
  [[nodiscard]] bool publishes(const std::string& topic) const { return context_.topics().publishing(context_.resolve_name(name_, topic), name_); }

  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback,
                            QoS qos = QOS_DEFAULT, CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_interface("subscriber", resolved, msgs::message_type_name<T>());
    auto subscription = context_.topics().subscribe<T>(resolved, std::move(callback), qos, net::AppFilter{}, {}, strand_for(group), name_);
    // 타입 소거해 두었다가 Node가 소멸할 때 정리한다. (TopicRegistry도 자체적으로 구독을 보관한다)
    keep_subscription(subscription.base());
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
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_interface("subscriber", resolved, msgs::message_type_name<T>());
    auto subscription =
        context_.topics().subscribe<T>(resolved, std::move(callback), qos, std::move(from), std::move(where), strand_for(group), name_);
    keep_subscription(subscription.base());
    return subscription;
  }

  // 이 노드의 구독이 받을 App 을 켜진 채로 바꾼다 (TopicRegistry::receive_from 과 같다). topics: 토픽마다 다르게
  void receive_from(net::AppFilter from, const std::map<std::string, net::AppFilter>& topics = {}) {
    std::map<std::string, net::AppFilter> resolved;
    for (const auto& [topic, apps] : topics) resolved.insert_or_assign(context_.resolve_name(name_, topic), apps);
    context_.topics().receive_from(name_, std::move(from), std::move(resolved));
  }

  // 같은 토픽을 자주 발행하면 손잡이를 만들어 두고 쓴다 (publish마다 이름 조회가 없다).
  template <class T>
  Publisher<T> create_publisher(const std::string& topic, QoS qos = QOS_DEFAULT) {
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_publisher(topic, resolved, msgs::message_type_name<T>());
    auto publisher = context_.topics().create_publisher<T>(resolved, qos, strand_, name_);
    if (publisher.watch()) keep_watch(resolved, publisher.watch());
    return publisher;
  }

  template <class T>
  void publish(const std::string& topic, T message, QoS qos = QOS_DEFAULT) {
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_publisher(topic, resolved, msgs::message_type_name<T>());
    context_.topics().publish<T>(resolved, std::move(message), qos, name_);
  }

  // 고른 App · 노드에게만 ({"pak"} · {"pak:arm"} · net::app_id — TopicRegistry::publish 와 같다)
  template <class T>
  void publish(const std::string& topic, T message, QoS qos, const net::AppFilter& to) {
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_publisher(topic, resolved, msgs::message_type_name<T>());
    context_.topics().publish<T>(resolved, std::move(message), qos, to, name_);
  }

  template <class T>
  void publish(const std::string& topic, std::shared_ptr<const T> message, QoS qos = QOS_DEFAULT) {
    const std::string& resolved = context_.resolve_name(name_, topic);
    record_publisher(topic, resolved, msgs::message_type_name<T>());
    context_.topics().publish<T>(resolved, std::move(message), qos, name_);
  }

  Timer create_timer(double period, std::function<void()> callback,
                     CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    Timer timer = context_.timers().create(period, std::move(callback), name_, strand_for(group));
    timers_.push_back(timer);
    return timer;
  }
  // ROS 2 create_wall_timer: App 의 시계가 멈추거나 (녹화 재생이 끝났다 · 시뮬을 세웠다) 빨리 가도 벽시계로 돈다. 화면 · 파일처럼 시뮬 시간과 상관없는 일에
  Timer create_wall_timer(double period, std::function<void()> callback,
                          CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    Timer timer = context_.wall_timers().create(period, std::move(callback), name_, strand_for(group));
    timers_.push_back(timer);
    return timer;
  }

  template <class Req, class Res>
  ServiceServer create_service(const std::string& service_name, std::function<Res(const Req&)> handler, ServiceIntrospection introspection = ServiceIntrospection::Contents,
                               CallbackGroup group = CallbackGroup::MutuallyExclusive) {
    const std::string& resolved = context_.resolve_name(name_, service_name);
    record_interface("service", resolved, msgs::message_type_name<Req>());
    ServiceServer server = context_.services().create_service<Req, Res>(resolved, std::move(handler), introspection, group, net::detail::node_name(name_, {}, id_));
    services_.push_back(server);
    return server;
  }

  template <class Req, class Res>
  Res call_service(const std::string& service_name, const Req& request) {
    const std::string& resolved = context_.resolve_name(name_, service_name);
    record_interface("client", resolved, msgs::message_type_name<Req>());
    net::detail::calling_node() = net::detail::node_name(name_, {}, id_);
    return context_.services().call<Req, Res>(resolved, request);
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
  friend class App;  // 다 만든 노드의 note_class
  friend class LifecycleNode;  // note_lifecycle
  void note_lifecycle(std::uint8_t level, const std::string& state, const std::string& reason);  // diagnostics 에 상태와 까닭을
  void note_class();  // 이 노드의 클래스를 토픽에 알린다 (바뀌었을 때만). 생성자 안에서는 그때까지 만들어진 클래스라, 낼 때 · 구독할 때마다와 App 이 다 만든 뒤에 본다
  void record_publisher(const std::string& topic, const std::string& resolved, std::string_view type);  // 처음이면 스위치도
  void apply_switch(const std::string& parameter);
  void keep_subscription(std::shared_ptr<detail::SubscriptionBase> subscription);
  void keep_watch(const std::string& topic, const std::shared_ptr<detail::DeadlineWatch>& watch);
  void create_parameter_services();
  void restart_diagnostics(double period);
  void publish_diagnostics();
  [[nodiscard]] std::shared_ptr<Strand> strand_for(CallbackGroup group) const {
    return group == CallbackGroup::MutuallyExclusive ? strand_ : nullptr;
  }

  Context& context_;
  std::shared_ptr<Strand> strand_ = std::make_shared<Strand>(context_.executor());
  std::string name_;
  const std::uint64_t id_ = hash::random_id();
  Parameter<std::string> log_level_;
  std::unique_ptr<NodeLogger> logger_;
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscriptions_;  // interfaces_mutex_
  std::vector<std::pair<std::string, std::weak_ptr<detail::DeadlineWatch>>> watches_;  // 내는 토픽 가운데 deadline 이 있는 것 (interfaces_mutex_)
  std::vector<Timer> timers_;
  std::vector<ServiceServer> services_;
  mutable std::mutex interfaces_mutex_;
  std::vector<Interface> interfaces_;
  std::uint8_t lifecycle_level_ = 0;  // interfaces_mutex_. LifecycleNode 만 쓴다 (state 가 비면 보통 노드)
  std::string lifecycle_state_, lifecycle_reason_;
  struct Switch {
    std::string topic;  // 이름 바꾸기를 푼 것
    TopicSwitch options;
  };
  std::recursive_mutex switches_mutex_;  // 선언하는 동안도 잡는다: 두 스레드가 처음 낼 때 한쪽이 스위치 없이 나가지 않게
  std::vector<Switch> switches_;
  Parameter<double> diagnostics_period_;
  Timer diagnostics_timer_;
  std::atomic<const std::type_info*> class_{nullptr};  // 알린 클래스
};

}  // namespace srf_engine
