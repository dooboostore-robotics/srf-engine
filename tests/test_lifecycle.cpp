// 상태가 있는 노드 (LifecycleNode): 전이 · 콜백 · 발행 문 · 장치가 빠졌다 돌아올 때
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/lifecycle/lifecycle_node.hpp"
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using namespace srf_engine;
using namespace srf_engine::msgs::lifecycle_msgs;
using msgs::String;
using msgs::Twist;

namespace {
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 4000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}
void settle() { std::this_thread::sleep_for(60ms); }

using Return = LifecycleNode::CallbackReturn;

// 부른 콜백을 적는 노드. answers 로 돌려줄 값을 정한다
class Probe : public LifecycleNode {
 public:
  explicit Probe(Context& context, std::string name = "probe", std::map<std::string, ParamValue> parameters = {})
      : LifecycleNode(context, std::move(name), std::move(parameters)) {
    autostart();
  }
  ~Probe() override {
    shutdown();
    if (log) *log = calls();
  }
  Return on_configure(const State& previous) override { return note("configure", previous); }
  Return on_activate(const State& previous) override {
    if (during_activate) during_activate();
    return note("activate", previous);
  }
  Return on_deactivate(const State& previous) override {
    if (during_deactivate) during_deactivate();
    return note("deactivate", previous);
  }
  Return on_cleanup(const State& previous) override { return note("cleanup", previous); }
  Return on_error(const State& previous) override { return note("error", previous); }

  using LifecycleNode::follow_device;
  using LifecycleNode::set_reason;
  std::string calls() {
    std::lock_guard<std::mutex> lock(mutex);
    std::string all;
    for (const auto& call : made) all += (all.empty() ? "" : " ") + call;
    return all;
  }
  void clear() {
    std::lock_guard<std::mutex> lock(mutex);
    made.clear();
  }
  std::map<std::string, Return> answers;
  std::string throws;
  std::function<void()> during_activate, during_deactivate;
  std::string* log = nullptr;

 private:
  Return note(const std::string& what, const State& previous) {
    std::lock_guard<std::mutex> lock(mutex);
    made.push_back(what + "<" + previous.label);
    if (throws == what) throw std::runtime_error("broken " + what);
    const auto found = answers.find(what);
    return found == answers.end() ? Return::SUCCESS : found->second;
  }
  std::mutex mutex;
  std::vector<std::string> made;
};

std::map<std::string, ParamValue> by_hand() { return {{"autostart_node", false}}; }
Twist moving(double x) {
  Twist twist;
  twist.linear.x = x;
  return twist;
}
bool change(Context& context, const std::string& node, std::uint8_t id, const std::string& label = {}) {
  return context.services().call<ChangeStateRequest, ChangeStateResponse>(node + "/change_state", ChangeStateRequest{{id, label}}).success;
}
}  // namespace

SRF_TEST(lifecycle_node_starts_by_itself_and_ends_in_order) {
  std::string calls;
  {
    Context context;
    Probe node(context);
    node.log = &calls;
    CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_ACTIVE), static_cast<int>(node.get_current_state().id));
    CHECK_EQ(std::string("configure<unconfigured activate<inactive"), node.calls());
  }
  CHECK_EQ(std::string("configure<unconfigured activate<inactive deactivate<active cleanup<inactive"), calls);
}

SRF_TEST(lifecycle_cleans_up_at_the_end_even_when_deactivate_fails) {
  std::string calls;
  {
    Context context;
    Probe node(context);
    node.answers["deactivate"] = Return::FAILURE;
    node.log = &calls;
  }
  CHECK_EQ(std::string("configure<unconfigured activate<inactive deactivate<active cleanup<inactive"), calls);
}

SRF_TEST(lifecycle_transitions_go_through_the_ros2_states_and_services) {
  Context::Options options;
  options.parameters = {{"probe", {{"autostart_node", false}}}};  // yaml 로
  options.executor_threads = 2;
  Context context(options);
  Probe node(context);
  std::mutex mutex;
  std::string seen;
  auto subscription = context.topics().subscribe<TransitionEvent>("probe/transition_event", [&](const TransitionEvent& event) {
    std::lock_guard<std::mutex> lock(mutex);
    seen += std::to_string(event.transition.id) + ":" + event.start_state.label + ">" + event.goal_state.label + " ";
  }, QOS_KEEP_ALL);
  CHECK_EQ(std::string("unconfigured"), node.get_current_state().label);
  CHECK(!change(context, "probe", Transition::TRANSITION_ACTIVATE));  // configure 가 먼저
  CHECK(change(context, "probe", Transition::TRANSITION_CONFIGURE));
  CHECK(change(context, "probe", 0, "activate"));  // 이름으로도
  const auto state = context.services().call<GetStateRequest, GetStateResponse>("probe/get_state", {}).current_state;
  CHECK_EQ(3, static_cast<int>(state.id));
  CHECK_EQ(std::string("active"), state.label);
  const auto open = context.services().call<GetAvailableTransitionsRequest, GetAvailableTransitionsResponse>("probe/get_available_transitions", {}).available_transitions;
  CHECK_EQ(std::size_t{2}, open.size());  // deactivate · shutdown
  CHECK_EQ(std::size_t{25}, (context.services().call<GetAvailableTransitionsRequest, GetAvailableTransitionsResponse>("probe/get_transition_graph", {}).available_transitions.size()));
  CHECK_EQ(std::size_t{11}, (context.services().call<GetAvailableStatesRequest, GetAvailableStatesResponse>("probe/get_available_states", {}).available_states.size()));
  CHECK(change(context, "probe", 0, "shutdown"));  // 이름 하나로 지금 상태의 shutdown 을
  CHECK_EQ(std::string("configure<unconfigured activate<inactive deactivate<active cleanup<inactive"), node.calls());
  CHECK(!change(context, "probe", Transition::TRANSITION_CONFIGURE));  // finalized 는 끝이다
  const std::string expected =
      "1:unconfigured>configuring 10:configuring>inactive 3:inactive>activating 30:activating>active 7:active>shuttingdown 50:shuttingdown>finalized ";
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return seen.size() >= expected.size(); }));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK_EQ(expected, seen);
}

SRF_TEST(lifecycle_failure_goes_back_and_error_goes_to_on_error) {
  Context context;
  Probe node(context, "probe", by_hand());
  node.answers["configure"] = Return::FAILURE;
  CHECK(!node.configure());
  CHECK_EQ(std::string("unconfigured"), node.get_current_state().label);
  node.answers.clear();
  CHECK(node.configure());
  node.answers["activate"] = Return::FAILURE;
  CHECK(!node.activate());
  CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  node.answers.clear();
  CHECK(node.activate());
  node.answers["deactivate"] = Return::FAILURE;
  CHECK(!node.deactivate());
  CHECK_EQ(std::string("active"), node.get_current_state().label);
  node.publish("words", String{"still open"});
  CHECK(node.publishes("words"));
  node.answers.clear();
  node.clear();
  node.throws = "deactivate";  // 던지면 ERROR → on_error 가 정리하면 unconfigured 부터 다시
  CHECK(!node.deactivate());
  CHECK_EQ(std::string("deactivate<active error<active"), node.calls());
  CHECK_EQ(std::string("unconfigured"), node.get_current_state().label);
  CHECK_EQ(std::string("broken deactivate"), node.state_reason());
  CHECK_EQ(2, static_cast<int>(node.diagnostic_status().level));
  CHECK(!node.publishes("words"));
  node.throws.clear();
  CHECK(node.configure() && node.activate());
  node.answers = {{"deactivate", Return::ERROR}, {"error", Return::FAILURE}};
  CHECK(!node.deactivate());
  CHECK_EQ(std::string("finalized"), node.get_current_state().label);
}

SRF_TEST(lifecycle_inactive_only_stops_publishing) {
  Context::Options options;
  options.executor_threads = 2;
  Context context(options);
  Probe node(context, "probe", by_hand());
  std::atomic<int> words{0}, maps{0}, logs{0}, heard{0}, ticks{0};
  auto s1 = context.topics().subscribe<String>("words", [&](const String&) { ++words; }, QOS_KEEP_ALL);
  auto s2 = context.topics().subscribe<String>("map_name", [&](const String& map) { maps = map.data == "second" ? 2 : 1; }, QOS_LATCHED);
  auto s3 = context.topics().subscribe<msgs::Log>("rosout", [&](const msgs::Log& log) { logs += log.msg == "still talking"; }, QOS_KEEP_ALL);
  node.subscribe<String>("in", [&](const String&) { ++heard; });
  node.create_timer(0.01, [&] { ++ticks; });
  node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("probe/ask", [](const msgs::TriggerRequest&) { return msgs::TriggerResponse{true, "yes"}; });
  auto handle = node.create_publisher<String>("words", QOS_KEEP_ALL);
  CHECK(node.configure());
  handle.publish(String{"1"});
  node.publish("words", String{"2"}, QOS_KEEP_ALL);
  node.publish("map_name", String{"first"}, QOS_LATCHED);
  node.publish("map_name", String{"second"}, QOS_LATCHED);
  node.logger().info("still talking");
  context.topics().publish("in", String{"x"});
  CHECK(eventually([&] { return heard == 1 && ticks > 2 && logs == 1; }));
  CHECK((context.services().call<msgs::TriggerRequest, msgs::TriggerResponse>("probe/ask", {}).success));
  settle();
  CHECK_EQ(0, words.load());
  CHECK_EQ(0, maps.load());
  CHECK(!node.publishes("words"));
  CHECK(node.get_parameter_as<bool>("enable_words"));  // 사람의 스위치는 그대로다
  CHECK(node.activate());
  CHECK(eventually([&] { return maps == 2; }));  // latched 는 켤 때 나간다
  handle.publish(String{"3"});
  CHECK(eventually([&] { return words == 1; }));
  node.set_parameter("enable_words", ParamValue{false});
  CHECK(node.deactivate() && node.activate());  // 상태가 스위치를 되돌리지 않는다
  handle.publish(String{"4"});
  CHECK(node.deactivate());
  node.set_parameter("enable_words", ParamValue{true});  // 스위치가 상태를 넘지 못한다
  handle.publish(String{"5"});
  settle();
  CHECK_EQ(1, words.load());
  CHECK(!node.publishes("words"));
}

SRF_TEST(lifecycle_deactivate_stops_a_moving_robot_with_one_zero) {
  Context context;
  Probe node(context);
  std::vector<double> speeds;
  auto subscription = context.topics().subscribe<Twist>("cmd_vel", [&](const Twist& twist) { speeds.push_back(twist.linear.x); }, QOS_KEEP_ALL);
  node.publish("cmd_vel", moving(0.2), QOS_KEEP_ALL);
  node.during_deactivate = [&] { node.publish("cmd_vel", moving(0.1), QOS_KEEP_ALL); };  // 멈추는 사이에 낸 것도 0 이 덮는다
  CHECK(node.deactivate());
  node.publish("cmd_vel", moving(0.3), QOS_KEEP_ALL);
  CHECK_EQ(std::size_t{3}, speeds.size());
  CHECK_NEAR(0.0, speeds.back(), 0.0);
  node.during_deactivate = {};
  CHECK(node.activate() && node.deactivate());  // 이미 서 있으면 내지 않는다
  CHECK_EQ(std::size_t{3}, speeds.size());
}

SRF_TEST(lifecycle_action_server_rejects_goals_while_inactive) {
  Context::Options options;
  options.executor_threads = 2;
  Context context(options);
  Probe node(context, "probe", by_hand());
  ActionServer<String, String, String> server(node, "say", [](auto& goal) { return goal.goal(); });
  ActionClient<String, String, String> client(context, "say");
  CHECK(client.send_goal(String{"a"})->result(2.0).status == GoalStatus::Rejected);
  CHECK(node.configure() && node.activate());
  CHECK(client.send_goal(String{"b"})->result(2.0).status == GoalStatus::Succeeded);
}

SRF_TEST(lifecycle_follows_the_device_but_not_against_a_person) {
  Context context;
  Probe node(context);
  node.follow_device(true, "back");  // 바뀐 것이 없다
  CHECK_EQ(std::string("configure<unconfigured activate<inactive"), node.calls());
  node.follow_device(false, "USB unplugged");
  node.follow_device(false, "USB unplugged");
  CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  CHECK_EQ(std::string("USB unplugged"), node.state_reason());
  const auto status = node.diagnostic_status();
  CHECK_EQ(1, static_cast<int>(status.level));
  CHECK(status.message.rfind("inactive (USB unplugged)", 0) == 0);
  node.follow_device(true, "back");
  CHECK_EQ(std::string("active"), node.get_current_state().label);
  CHECK_EQ(0, static_cast<int>(node.diagnostic_status().level));
  CHECK(change(context, "probe", Transition::TRANSITION_DEACTIVATE));  // 사람이 껐다
  CHECK_EQ(std::string("change_state request"), node.state_reason());  // 빠진 것과 구별된다
  node.follow_device(false, "USB unplugged");
  node.follow_device(true, "back");
  CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  CHECK(change(context, "probe", Transition::TRANSITION_ACTIVATE));
  node.follow_device(false, "USB unplugged");
  CHECK(!node.deactivate("not needed any more"));  // 이미 inactive — 그래도 "켜 두지 않는다" 로 남는다
  node.follow_device(true, "back");
  CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  // 장치 없이 켰다: 실패하지만, 꽂으면 켜진다
  node.answers["activate"] = Return::FAILURE;
  CHECK(!node.activate());
  node.answers.clear();
  node.follow_device(true, "plugged in");
  CHECK_EQ(std::string("active"), node.get_current_state().label);
}

SRF_TEST(lifecycle_transitions_do_not_lock_each_other_up) {
  Context::Options options;
  options.executor_threads = 3;
  Context context(options);
  auto node = std::make_unique<Probe>(context);
  // 전이의 콜백 안에서 전이를 부른다
  std::atomic<bool> nested{true};
  node->during_deactivate = [&] { nested = node->activate(); };
  CHECK(node->deactivate());
  CHECK(!nested.load());
  // 도는 전이는 장치 스레드를 붙잡지 않는다
  std::atomic<bool> inside{false}, go{false};
  node->during_activate = [&] {
    inside = true;
    while (!go) std::this_thread::sleep_for(1ms);
  };
  node->during_deactivate = {};
  std::thread person([&] { CHECK(node->activate()); });
  CHECK(eventually([&] { return inside.load(); }));
  const auto start = std::chrono::steady_clock::now();
  node->follow_device(false, "gone");
  node->follow_device(true, "back");
  CHECK(std::chrono::steady_clock::now() - start < 1s);
  go = true;
  person.join();
  // 끝내는 동안 자기 콜백이 상태를 바꾸려 한다: 콜백은 거절당하고 끝내기는 콜백을 기다린다
  std::atomic<bool> in_callback{false}, called{false}, answer{true};
  node->during_activate = {};
  node->during_deactivate = [&] {
    CHECK(eventually([&] { return in_callback.load(); }));
    called = true;
  };
  node->subscribe<String>("in", [&, raw = node.get()](const String&) {
    in_callback = true;
    while (!called) std::this_thread::sleep_for(1ms);
    answer = raw->deactivate();
  });
  std::thread sender([&] { context.topics().publish("in", String{"x"}); });
  const auto before = std::chrono::steady_clock::now();
  node.reset();
  CHECK(std::chrono::steady_clock::now() - before < 1500ms);
  CHECK(!answer.load());
  sender.join();
}

SRF_TEST(lifecycle_shutdown_transition_cleans_up_even_when_deactivate_fails) {
  Context context;
  Probe node(context);
  node.answers["deactivate"] = Return::FAILURE;
  node.clear();
  node.change_state(Transition::TRANSITION_ACTIVE_SHUTDOWN);
  CHECK_EQ(std::string("deactivate<active cleanup<inactive"), node.calls());
  CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_FINALIZED), static_cast<int>(node.get_current_state().id));
}

SRF_TEST(lifecycle_error_nobody_handles_ends_the_node) {
  struct Plain : LifecycleNode {
    explicit Plain(Context& context) : LifecycleNode(context, "plain") { autostart(); }
    ~Plain() override { shutdown(); }
    Return on_activate(const State&) override { throw std::runtime_error("half switched on"); }
  };
  Context context;
  Plain node(context);
  CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_FINALIZED), static_cast<int>(node.get_current_state().id));
}

SRF_TEST(lifecycle_no_transition_before_the_node_is_built) {
  struct Late : LifecycleNode {
    explicit Late(Context& context) : LifecycleNode(context, "late") {
      early = change(context, "late", Transition::TRANSITION_CONFIGURE);
      autostart();
    }
    ~Late() override { shutdown(); }
    bool early = true;
  };
  Context context;
  Late node(context);
  CHECK(!node.early);
  CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_ACTIVE), static_cast<int>(node.get_current_state().id));
}

SRF_TEST(lifecycle_device_that_cannot_be_activated_is_not_tried_all_the_time) {
  Context context;
  Probe node(context);
  node.follow_device(false, "gone");
  node.answers["activate"] = Return::FAILURE;
  node.clear();
  for (int i = 0; i < 20; ++i) node.follow_device(true, "back");
  CHECK_EQ(std::string("activate<inactive"), node.calls());
}

SRF_TEST(lifecycle_odd_calls_do_no_harm) {
  Context context;
  Probe node(context);
  node.during_deactivate = [&] { node.shutdown(); };  // refused, does not wait for itself
  CHECK(node.deactivate());
  node.during_deactivate = {};
  CHECK(node.activate());
  CHECK(!change(context, "probe", 0, "deactivat"));  // a typing mistake is not a wish of the person
  node.follow_device(false, "gone");
  node.follow_device(true, "back");
  CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_ACTIVE), static_cast<int>(node.get_current_state().id));
  node.answers["deactivate"] = static_cast<Return>(7);
  node.answers["error"] = Return::SUCCESS;
  CHECK(!node.deactivate());
  CHECK_EQ(static_cast<int>(State::PRIMARY_STATE_UNCONFIGURED), static_cast<int>(node.get_current_state().id));
}

SRF_TEST(lifecycle_no_new_goal_once_the_node_is_leaving) {
  Context::Options options;
  options.executor_threads = 2;
  Context context(options);
  Probe node(context);
  ActionServer<String, String, String> server(node, "say", [](auto& goal) { return goal.goal(); });
  ActionClient<String, String, String> client(context, "say");
  bool refused = false;
  node.during_deactivate = [&] { refused = client.send_goal(String{"a"})->result(2.0).status == GoalStatus::Rejected; };
  CHECK(node.deactivate());
  CHECK(refused);
  node.during_deactivate = {};
  CHECK(node.activate());
  CHECK(client.send_goal(String{"b"})->result(2.0).status == GoalStatus::Succeeded);
}

SRF_TEST(lifecycle_client_switches_a_node_and_gives_its_reason) {
  Context context;
  Probe probe(context);
  LifecycleServiceClient client(context, "probe");
  settle();
  CHECK_EQ(std::string(), client.activate());  // 이미 켜져 있다
  CHECK_EQ(std::string(), client.deactivate());
  CHECK(client.get_state().id == State::PRIMARY_STATE_INACTIVE);
  CHECK_EQ(std::string(), client.deactivate_everywhere());
  std::string off;
  probe.during_activate = [&] { off = client.deactivate(); };  // 켜지는 동안 껐다
  CHECK(!client.activate().empty());
  CHECK(client.get_state().id == State::PRIMARY_STATE_INACTIVE);
  probe.during_activate = nullptr;
  CHECK(!client.change_state("configure").empty());  // 이 상태에서는 못 한다
  LifecycleServiceClient nobody(context, "nobody");
  CHECK(nobody.deactivate_everywhere().find("nobody") != std::string::npos);
}

SRF_TEST(lifecycle_messages_survive_the_wire) {
  TransitionEvent event{12.5, {30, "transition_success"}, {13, "activating"}, {3, "active"}, "back"};
  const auto* type = net::find_topic_type("lifecycle_msgs/TransitionEvent");
  CHECK(type != nullptr);
  if (type == nullptr) return;
  net::RpcWriter writer;
  type->encode(writer, &event);
  const auto decoded = std::static_pointer_cast<const TransitionEvent>(type->decode(writer.data.data(), writer.data.size()));
  CHECK(decoded && decoded->stamp == 12.5 && decoded->transition.label == "transition_success" && decoded->start_state.id == 13 && decoded->goal_state.label == "active" && decoded->reason == "back");
  CHECK(type->decode(writer.data.data(), writer.data.size() - 1) == nullptr);
  const auto through = [](const auto& value) {
    using T = std::decay_t<decltype(value)>;
    const auto bytes = net::encode_rpc_value(typeid(T), &value);
    return std::any_cast<T>(net::decode_rpc_value(std::string(msgs::message_type_name<T>()), bytes.data(), bytes.size()));
  };
  CHECK_EQ(std::string("shutdown"), through(ChangeStateRequest{{0, "shutdown"}}).transition.label);
  CHECK(through(ChangeStateResponse{true}).success);
  CHECK_EQ(2, static_cast<int>(through(GetStateResponse{{2, "inactive"}}).current_state.id));
  CHECK_EQ(std::string("b"), through(GetAvailableStatesResponse{{{1, "a"}, {2, "b"}}}).available_states.at(1).label);
  CHECK_EQ(std::string("c"), through(GetAvailableTransitionsResponse{{{{1, "a"}, {1, "b"}, {2, "c"}}}}).available_transitions.at(0).goal_state.label);
}
