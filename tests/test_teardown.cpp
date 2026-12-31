// 없앨 때: 도는 콜백 · 처리기가 끝날 때까지 기다린다. 한도를 두고 없애면 그것이 없어진 노드를 만진다 (ASan 이 잡는다)
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "test_console.hpp"
#include "test_framework.hpp"

using namespace srf_engine;
using namespace std::chrono_literals;
using msgs::String;
using Server = ActionServer<String, String, String>;
using Client = ActionClient<String, String, String>;

namespace {

Context::Options threads(std::size_t count) {
  Context::Options options;
  options.executor_threads = count;
  return options;
}

struct Worker : Node {  // 콜백이 끝날 때 자기 것을 만진다
  using Node::Node;
  ~Worker() override { shutdown(); }  // 자기 멤버가 사라지기 전에 (~Node 는 그 뒤다)
  std::string mine = std::string(100, 'm');
  std::atomic<bool>* done = nullptr;
  void work(std::chrono::milliseconds time) {
    std::this_thread::sleep_for(time);
    if (mine == std::string(100, 'm')) *done = true;
  }
};

void wait_for(const std::atomic<bool>& flag) {
  for (int i = 0; i < 1000 && !flag; ++i) std::this_thread::sleep_for(5ms);
  CHECK(flag);
}

double seconds(const std::function<void()>& work) {
  const auto begin = std::chrono::steady_clock::now();
  work();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}

}  // namespace

SRF_TEST(teardown_node_waits_for_a_callback_longer_than_two_seconds) {
  Context context(threads(2));
  std::atomic<bool> in{false}, done{false};
  auto node = std::make_unique<Worker>(context, "worker");
  node->done = &done;
  auto s = node->subscribe<String>("work", [&, self = node.get()](const String&) { in = true, self->work(2600ms); });
  context.topics().publish("work", String{"x"});
  wait_for(in);
  Console console;
  node.reset();
  CHECK(done);
  CHECK(console.text().find("'work'") != std::string::npos);  // 어느 콜백을 기다리는지
}

SRF_TEST(teardown_subscription_without_a_node_waits_for_its_callback) {
  Context context(threads(2));
  for (const bool wait : {false, true}) {
    std::atomic<bool> in{false}, done{false};
    auto s = context.topics().subscribe<String>("work", [&](const String&) { in = true, std::this_thread::sleep_for(200ms), done = true; });
    context.topics().publish("work", String{"x"});
    wait_for(in);
    if (wait) s.cancel_and_wait();
    else s.cancel();
    CHECK_EQ(wait, done.load());
    wait_for(done);
    std::this_thread::sleep_for(20ms);
  }
  // inside its own callback: not for itself
  std::atomic<bool> done{false};
  std::atomic<int> calls{0};
  std::shared_ptr<detail::SubscriptionBase> own;
  own = context.topics().subscribe<String>("own", [&](const String&) { ++calls, own->cancel_and_wait(), done = true; }).base();
  context.topics().publish("own", String{"x"}), context.topics().publish("own", String{"y"});
  wait_for(done);
  own->cancel_and_wait();
  CHECK_EQ(1, calls.load());
}

SRF_TEST(teardown_node_waits_for_a_running_service_handler) {
  Context context;
  std::atomic<bool> in{false}, done{false};
  auto node = std::make_unique<Worker>(context, "worker");
  node->done = &done;
  node->create_service<String, String>("work", [&, self = node.get()](const String& request) { in = true, self->work(300ms); return request; });
  std::thread caller([&] { CHECK_EQ(std::string("a"), (context.services().call<String, String>("work", String{"a"}).data)); });
  wait_for(in);
  node.reset();
  const bool waited = done;
  caller.join();
  CHECK(waited);
  bool refused = false;
  try { (void)context.services().call<String, String>("work", String{"a"}); } catch (const ServiceNotFoundError&) { refused = true; }
  CHECK(refused);
}

SRF_TEST(teardown_action_client_waits_for_a_running_feedback_callback) {
  Context context(threads(2));
  Server server(context, "work", [](ServerGoalHandle<String, String>& handle) {
    handle.publish_feedback(String{"half"});
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(2ms);
    return String{"end"};
  });
  std::atomic<bool> in{false}, done{false};
  auto client = std::make_unique<Client>(context, "work");
  auto goal = client->send_goal(String{"go"}, [&](const String&) { in = true, std::this_thread::sleep_for(300ms), done = true; });
  wait_for(in);
  client.reset();
  CHECK(done);
}

// 자기 콜백 안에서 끝내면 자기를 기다리지 않는다
SRF_TEST(teardown_inside_its_own_callback_does_not_wait_for_itself) {
  Context context(threads(2));
  Node node(context, "worker");
  std::atomic<bool> topic{false}, service{false};
  auto s = node.subscribe<String>("work", [&](const String&) { node.shutdown(), topic = true; });
  context.topics().publish("work", String{"x"});
  wait_for(topic);
  Node other(context, "other");
  other.create_service<String, String>("stop", [&](const String& request) { other.shutdown(), service = true; return request; });
  std::thread caller([&] { (void)context.services().call<String, String>("stop", String{"x"}); });
  wait_for(service);
  caller.join();
}

// App 이 닫히면 결과를 기다리는 콜백이 곧 풀린다: 타이머 콜백에서도 (Context::shutdown 은 도는 타이머를 기다린다)
SRF_TEST(teardown_context_releases_a_timer_callback_that_waits_for_a_result) {
  auto context = std::make_unique<Context>(threads(2));
  Server server(*context, "work", [](ServerGoalHandle<String, String>& handle) {
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(2ms);
    return String{"end"};
  });
  Client client(*context, "work");
  Node node(*context, "worker");
  std::atomic<bool> in{false};
  std::atomic<int> unknown{0}, refused{0};
  auto timer = node.create_wall_timer(0.01, [&] {
    if (in) return;  // 한 번만
    auto goal = client.send_goal(String{"go"});
    in = true;
    if (goal->result().status == GoalStatus::Unknown) ++unknown;
    try { (void)client.send_goal(String{"again"}); } catch (const ServiceNotFoundError&) { ++refused; }  // 닫히는 중에 새로 보낸 것은 바로 예외다
  });
  wait_for(in);
  CHECK(seconds([&] { context->shutdown(); }) < 2.0);
  CHECK(unknown == 1 && refused == 1);
  server.shutdown();
}

// 워커가 하나뿐이고 그것이 이 콜백이다: 줄 선 일은 콜백이 끝나야 시작한다. 그것까지 기다리면 영영 끝나지 않는다
SRF_TEST(teardown_inside_a_callback_does_not_wait_for_what_has_not_started) {
  Context context(threads(1));
  Node outer(context, "outer");
  auto other = std::make_unique<Node>(context, "other");
  std::atomic<int> late{0};
  std::atomic<bool> ended{false};
  GoalStatus status{};
  Server server(context, "work", [](ServerGoalHandle<String, String>& handle) { handle.publish_feedback(String{"f"}); return String{"end"}; });
  other->subscribe<String>("data", [&](const String&) { ++late; }, QOS_KEEP_ALL);
  other->create_timer(0.01, [&] { ++late; });
  outer.subscribe<String>("go", [&](const String&) {
    late = 0;
    context.topics().publish("data", String{"x"}, QOS_KEEP_ALL);
    auto client = std::make_unique<Client>(context, "work");
    auto goal = client->send_goal(String{"x"}, [&](const String&) { ++late; });
    std::this_thread::sleep_for(100ms);  // 메시지 · 타이머 · goal 의 소식이 줄을 선다
    late = 0;
    other.reset();
    client.reset();
    status = goal->result().status;  // 답을 기다리는 쪽도 풀린다
    ended = true;
  });
  context.topics().publish("go", String{"x"});
  wait_for(ended);
  CHECK(status == GoalStatus::Aborted);
  context.shutdown();  // 줄 서 있던 타이머도 셈을 닫았다: 닫기가 매달리지 않는다
  CHECK(late == 0);
}

// 줄에 일을 여럿 세워 둔 채 지운다: 그 일들은 노드가 없어진 뒤에 차례가 온다. 노드의 것을 만지면 ASan 이 잡는다
SRF_TEST(teardown_node_with_work_still_queued) {
  Context context(threads(1));
  Node other(context, "other");
  std::atomic<bool> in{false}, go{false}, after{false};
  std::atomic<int> calls{0};
  other.subscribe<String>("block", [&](const String&) { in = true; while (!go) std::this_thread::sleep_for(1ms); });
  other.subscribe<String>("after", [&](const String&) { after = true; });
  auto node = std::make_unique<Worker>(context, "worker");
  const auto touch = [&, self = node.get()] { ++calls, self->mine += "x"; };
  for (const char* topic : {"a", "b", "c"}) node->subscribe<String>(topic, [touch](const String&) { touch(); }, QOS_KEEP_ALL);
  QoS often;
  often.deadline = 0.02;
  auto publisher = node->create_publisher<String>("often", often);
  publisher.on_deadline_missed([touch](const DeadlineMissed&) { touch(); });
  context.topics().publish("block", String{"x"});
  wait_for(in);  // 하나뿐인 워커가 잡혔다
  for (int i = 0; i < 20; ++i) for (const char* topic : {"a", "b", "c"}) context.topics().publish(topic, String{"x"}, QOS_KEEP_ALL);
  publisher.publish(String{"x"});
  for (int i = 0; i < 3; ++i) node->create_timer(0.005, touch);
  std::this_thread::sleep_for(60ms);  // 타이머 · deadline 도 줄을 선다
  CHECK(calls == 0);
  CHECK(seconds([&] { node.reset(); }) < 1.0);
  go = true;
  context.topics().publish("after", String{"x"});
  wait_for(after);
  context.shutdown();
  CHECK(calls == 0);
}

// 끊긴 표시를 보고 콜백을 부르기까지의 사이에 지워지지 않는다: 일은 표시를 보기 전부터 "도는 것" 이다
SRF_TEST(teardown_at_any_moment_of_a_callback) {
  Context context(threads(3));
  for (int round = 0; round < 300; ++round) {
    auto node = std::make_unique<Worker>(context, "worker" + std::to_string(round));
    const auto touch = [self = node.get()] { self->mine[0] = 'm'; };
    node->subscribe<String>("a", [touch](const String&) { touch(); }, QOS_KEEP_ALL);
    node->create_timer(0.0002, touch);
    for (int i = 0; i < 20; ++i) context.topics().publish("a", String{"x"}, QOS_KEEP_ALL);
    std::this_thread::sleep_for(std::chrono::microseconds(round * 7 % 1000));
    node.reset();
  }
}
