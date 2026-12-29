// 메시지를 누가 보냈나: App · 노드 · 클래스 (net::message_origin). 피어 규격 v14 의 노드 번호 (__nodes) 까지
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/net/topic_detail.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using srf_engine::App;
using srf_engine::Context;
using srf_engine::Node;
using srf_engine::msgs::String;
using srf_engine::net::MessageOrigin;

namespace origin_test {
struct Lidar final : Node {
  using Node::Node;
};
// 가운데 클래스가 생성자에서 구독 · 발행한다 (srf_mux::MuxNode 처럼)
template <class T>
struct Middle : Node {
  Middle(Context& context, std::string name) : Node(context, std::move(name)) {
    publish("origin/early", T{"early"}, srf_engine::QOS_LATCHED);
    subscribe<T>("origin/in", [](const T&) {});
    out = create_publisher<T>("origin/out", srf_engine::QOS_KEEP_ALL);
  }
  srf_engine::Publisher<T> out;
};
struct Mux final : Middle<String> {
  using Middle::Middle;
};
}  // namespace origin_test

namespace {
Context::Options peer(const std::string& name, std::vector<std::uint16_t> servers = {}) {
  Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.relay.enabled = true;
  for (const auto port : servers) options.network.add_server("127.0.0.1", port);
  return options;
}
std::uint16_t port(Context& context) { return context.peer_network()->port(); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}
// 받은 글 → 보낸 곳 (글마다 처음 것)
struct Heard {
  Heard(Context& context, const std::string& topic, srf_engine::QoS qos = srf_engine::QOS_KEEP_ALL)
      : subscription(context.topics().subscribe<String>(topic, [this](const String& message) {
          std::lock_guard<std::mutex> lock(mutex);
          got.emplace(message.data, srf_engine::net::message_origin());
        }, qos)) {}
  ~Heard() { subscription.cancel(); }
  bool has(const std::string& text) {
    std::lock_guard<std::mutex> lock(mutex);
    return got.count(text) != 0;
  }
  // "App|노드|클래스"
  std::string from(const std::string& text) {
    if (!eventually([&] { return has(text); })) return "(못 받음)";
    std::lock_guard<std::mutex> lock(mutex);
    const MessageOrigin& origin = got.at(text);
    return origin.name + "|" + origin.node + "|" + origin.node_class;
  }
  std::uint64_t id(const std::string& text) {
    std::lock_guard<std::mutex> lock(mutex);
    return got.at(text).id;
  }
  std::mutex mutex;
  std::map<std::string, MessageOrigin> got;
  srf_engine::Subscription<String> subscription;
};
const std::string kLidar = "origin_test::Lidar", kNode = "srf_engine::Node", kMux = "origin_test::Mux";
bool heard_by(Context& from, const std::string& topic) { return from.topics().create_publisher<String>(topic).get_subscription_count() > 0; }
}  // namespace

SRF_TEST(origin_tells_two_nodes_of_one_app_apart) {
  Context context(Context::Options{});
  origin_test::Lidar front(context, "front"), back(context, "back");
  Node plain(context, "plain");
  Heard heard(context, "scan");
  front.publish("scan", String{"f"});
  back.create_publisher<String>("scan").publish(String{"b"});
  plain.publish("scan", String{"p"});
  context.topics().publish("scan", String{"none"});
  context.topics().publish("scan", String{"sensor"}, srf_engine::QOS_DEFAULT, "front");  // 센서: 노드 이름만 들고 낸다
  CHECK_EQ("|front|" + kLidar, heard.from("f"));
  CHECK_EQ("|back|" + kLidar, heard.from("b"));
  CHECK_EQ("|plain|" + kNode, heard.from("p"));
  CHECK_EQ(std::string("||"), heard.from("none"));
  CHECK_EQ("|front|" + kLidar, heard.from("sensor"));
  CHECK_EQ(std::uint64_t{0}, heard.id("f"));  // 이 App 안에서 낸 것은 그대로 id 0
  CHECK(srf_engine::net::message_origin().node.empty());
}

SRF_TEST(origin_class_is_the_final_class_not_the_one_whose_constructor_ran) {
  Context context(Context::Options{});
  origin_test::Mux alone(context, "alone");  // App 없이: 다음에 Node 로 낼 때 바로잡힌다
  Heard heard(context, "origin/out");
  alone.publish("origin/out", String{"node"}, srf_engine::QOS_KEEP_ALL);
  alone.out.publish(String{"handle"});  // 바로잡히기 전에 만든 손잡이도
  CHECK_EQ("|alone|" + kMux, heard.from("node"));
  CHECK_EQ("|alone|" + kMux, heard.from("handle"));

  App app([](Context& inner) {
    std::vector<std::unique_ptr<Node>> nodes;
    nodes.push_back(std::make_unique<origin_test::Mux>(inner, "mux"));
    return nodes;
  }, Context::Options{});
  Heard in_app(app.context(), "origin/out");
  static_cast<origin_test::Mux&>(*app.nodes()[0]).out.publish(String{"first"});  // App 안: 처음 내는 것부터
  CHECK_EQ("|mux|" + kMux, in_app.from("first"));
  int seen = 0;
  for (const auto& endpoint : app.context().topics().endpoints()) {
    if (endpoint.topic.rfind("origin/", 0) != 0 || endpoint.node.empty()) continue;
    CHECK_EQ(kMux, endpoint.node_class);  // 발행자도 구독도
    ++seen;
  }
  CHECK_EQ(3, seen);
}

SRF_TEST(origin_of_another_app_and_through_a_relay) {
  // robot – hub – viz: hub 는 이 토픽을 구독하지 않는다. 같은 이름의 노드가 두 App 에 있다
  Context hub(peer("origin_hub"));
  Context robot(peer("origin_robot", {port(hub)})), viz(peer("origin_viz", {port(hub)}));
  origin_test::Lidar lidar(robot, "lidar");
  Node same(hub, "lidar");
  Heard heard(viz, "scan");
  CHECK(eventually([&] { return heard_by(robot, "scan") && heard_by(hub, "scan"); }));
  lidar.publish("scan", String{"far"}, srf_engine::QOS_KEEP_ALL);
  same.publish("scan", String{"near"}, srf_engine::QOS_KEEP_ALL);
  robot.topics().publish("scan", String{"none"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ("origin_robot|lidar|" + kLidar, heard.from("far"));
  CHECK_EQ("origin_hub|lidar|" + kNode, heard.from("near"));
  CHECK_EQ(std::string("origin_robot||"), heard.from("none"));
  CHECK_EQ(robot.id(), heard.id("far"));
  const auto detail = srf_engine::net::topic_detail(viz, "scan");
  int seen = 0;
  for (const auto& endpoint : detail.publishers) seen += endpoint.node == "lidar" && endpoint.node_class == (endpoint.app == "origin_robot" ? kLidar : kNode) ? 1 : 0;
  CHECK_EQ(2, seen);
}

SRF_TEST(origin_in_a_ring_and_after_the_node_is_gone) {
  Context a(peer("ring_a"));
  Context b(peer("ring_b", {port(a)}));
  Context c(peer("ring_c", {port(a), port(b)}));
  {
    origin_test::Lidar lidar(a, "map_server");
    lidar.publish("map", String{"map"}, srf_engine::QOS_LATCHED);
  }  // 낸 노드는 이미 없다
  Node again(a, "map_server_2");
  again.publish("live", String{"live"}, srf_engine::QOS_LATCHED);
  Heard on_a(a, "map", srf_engine::QOS_LATCHED), on_c(c, "map", srf_engine::QOS_LATCHED), live(b, "live", srf_engine::QOS_LATCHED);
  CHECK_EQ("|map_server|" + kLidar, on_a.from("map"));
  CHECK_EQ("ring_a|map_server|" + kLidar, on_c.from("map"));
  CHECK_EQ("ring_a|map_server_2|" + kNode, live.from("live"));
  Context late(peer("ring_late", {port(b)}));  // 나중에 붙은 App: 구독하자마자 온 첫 메시지부터
  Heard on_late(late, "map", srf_engine::QOS_LATCHED);
  CHECK_EQ("ring_a|map_server|" + kLidar, on_late.from("map"));
}

SRF_TEST(origin_after_the_app_restarts_with_other_nodes) {
  Context viz(peer("restart_viz"));
  Heard heard(viz, "scan");
  std::uint64_t first = 0;
  {
    Context robot(peer("restart_robot", {port(viz)}));
    CHECK(eventually([&] { return heard_by(robot, "scan"); }));
    origin_test::Lidar lidar(robot, "one");
    lidar.publish("scan", String{"1"}, srf_engine::QOS_KEEP_ALL);
    CHECK_EQ("restart_robot|one|" + kLidar, heard.from("1"));
    first = heard.id("1");
  }
  Context robot(peer("restart_robot", {port(viz)}));
  CHECK(eventually([&] { return heard_by(robot, "scan"); }));
  Node other(robot, "two");  // 번호는 다시 1 부터인데 뜻이 다르다
  origin_test::Lidar lidar(robot, "one");
  other.publish("scan", String{"2"}, srf_engine::QOS_KEEP_ALL);
  lidar.publish("scan", String{"3"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ("restart_robot|two|" + kNode, heard.from("2"));
  CHECK_EQ("restart_robot|one|" + kLidar, heard.from("3"));
  CHECK(heard.id("2") != first);
}

SRF_TEST(origin_comes_back_after_the_link_drops) {
  // robot 은 살아 있고 가운데 App 만 다시 뜬다
  auto options = peer("drop_hub");
  auto hub = std::make_unique<Context>(options);
  options.network.port = port(*hub);
  Context robot(peer("drop_robot", {options.network.port})), viz(peer("drop_viz", {options.network.port}));
  origin_test::Lidar lidar(robot, "lidar");
  Heard heard(viz, "scan");
  CHECK(eventually([&] { return heard_by(robot, "scan"); }));
  lidar.publish("scan", String{"1"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ("drop_robot|lidar|" + kLidar, heard.from("1"));
  hub.reset();
  CHECK(eventually([&] { return robot.peer_network()->peers().empty() && viz.peer_network()->peers().empty(); }));
  hub = std::make_unique<Context>(options);
  CHECK(eventually([&] { return heard_by(robot, "scan"); }));
  lidar.publish("scan", String{"2"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ("drop_robot|lidar|" + kLidar, heard.from("2"));
}

SRF_TEST(origin_of_what_a_callback_publishes_is_its_own_node) {
  // 콜백이 읽기 스레드에서 바로 돈다 (executor_threads 0): 그 안에서 낸 것은 받은 App 이 아니라 이 App · 이 노드의 것이다
  Context robot(peer("inline_robot"));
  Context viz(peer("inline_viz", {port(robot)}));
  Node teleop(viz, "teleop");
  origin_test::Lidar mux(robot, "mux");
  Heard out(robot, "out"), far(viz, "out");
  std::atomic<int> from_viz{0};
  auto only_viz = robot.topics().subscribe<String>("out", [&](const String&) { ++from_viz; }, srf_engine::QOS_KEEP_ALL, srf_engine::net::app_named("inline_viz"));
  std::mutex mutex;
  std::string after;
  auto in = mux.subscribe<String>("in", [&](const String& message) {
    mux.publish("out", message, srf_engine::QOS_KEEP_ALL);
    std::lock_guard<std::mutex> lock(mutex);
    after = srf_engine::net::message_origin().node;  // 안쪽 콜백이 끝나도 받은 것의 보낸 곳은 그대로
  });
  CHECK(eventually([&] { return heard_by(viz, "in") && heard_by(robot, "out"); }));
  teleop.publish("in", String{"go"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ("|mux|" + kLidar, out.from("go"));
  CHECK_EQ("inline_robot|mux|" + kLidar, far.from("go"));
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return after == "teleop"; }));
  CHECK_EQ(0, from_viz.load());
}

SRF_TEST(origin_a_callback_may_publish_on_the_topic_it_got) {
  // 조장이 다른 조장에게서 받은 계획을 제 드론에게 같은 토픽으로 나눠 준다. 콜백이 받는 스레드에서 돌든 (inline) 다른 스레드에서 돌든 나가야 한다
  Context leader(peer("leader"));
  std::atomic<int> got{0};
  const auto passed = leader.topics().subscribe<String>("plans", [&](const String& message) {
    if (!srf_engine::net::message_origin().remote()) return;
    ++got;
    leader.topics().publish("plans", String{"mine " + message.data}, srf_engine::QOS_LATCHED);
  }, srf_engine::QOS_LATCHED);
  Context other(peer("other", {port(leader)})), drone(peer("drone", {port(leader)}));
  Heard heard(drone, "plans");
  CHECK(eventually([&] { return heard_by(other, "plans") && heard_by(leader, "plans"); }));
  for (int i = 0; i < 20; ++i) {
    const std::string text = std::to_string(i);
    other.topics().publish("plans", String{text}, srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return got.load() > i; }));
    CHECK(eventually([&] { std::lock_guard<std::mutex> lock(heard.mutex); return heard.got.count("mine " + text) != 0; }, 2000ms));
  }
}

SRF_TEST(origin_of_a_republishing_hook_is_the_app_without_a_node) {
  // srf topic relay 처럼: 발행 훅에서 받은 메시지를 다른 이름으로 바로 다시 낸다
  Context hub(peer("hook_hub"));
  Context robot(peer("hook_robot", {port(hub)})), viz(peer("hook_viz", {port(hub)}));
  const auto hook = hub.topics().add_publish_hook([&](const std::string& topic, std::type_index, const std::shared_ptr<const void>& message, srf_engine::QoS qos, const auto&) {
    if (topic == "in") hub.topics().publish<String>("out", std::static_pointer_cast<const String>(message), qos);
  });
  auto in = hub.topics().subscribe<String>("in", [](const String&) {}, srf_engine::QOS_KEEP_ALL);
  Heard heard(viz, "out");
  origin_test::Lidar lidar(robot, "lidar");
  CHECK(eventually([&] { return heard_by(robot, "in") && heard_by(hub, "out"); }));
  lidar.publish("in", String{"x"}, srf_engine::QOS_KEEP_ALL);
  CHECK_EQ(std::string("hook_hub||"), heard.from("x"));
  hub.topics().remove_publish_hook(hook);
}

SRF_TEST(origin_reaches_an_app_with_a_list_through_a_relay) {
  const auto keyed = [](Context::Options options, const std::string& who) {
    options.network.security = true, options.network.secret_key = secret_key(who);
    for (auto& server : options.network.servers) server.public_key = public_key("hub");
    return options;
  };
  auto options = keyed(peer("key_hub"), "hub");
  options.network.add_client("key_robot", public_key("robot")), options.network.add_client("key_viz", public_key("viz"));
  Context hub(options);
  options = keyed(peer("key_robot", {port(hub)}), "robot");
  options.network.add_client("key_viz", public_key("viz"));
  Context robot(options);
  options = keyed(peer("key_viz", {port(hub)}), "viz");
  options.network.trust_known_apps = true;
  options.network.add_app("key_robot", public_key("robot"));
  Context viz(options);
  Node teleop(viz, "teleop");
  origin_test::Lidar lidar(robot, "lidar");
  Heard on_robot(robot, "cmd"), on_viz(viz, "scan");
  CHECK(eventually([&] {
    teleop.publish("cmd", String{"go"}, srf_engine::QOS_KEEP_ALL);
    lidar.publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    return on_robot.has("go") && on_viz.has("s");
  }));
  CHECK_EQ("key_viz|teleop|" + kNode, on_robot.from("go"));
  CHECK_EQ("key_robot|lidar|" + kLidar, on_viz.from("s"));
}

SRF_TEST(origin_is_known_from_the_first_message_when_many_threads_start_and_apps_join) {
  // 새 노드들이 한꺼번에 처음 내고, 그 사이 App 들이 붙는다: 받은 것마다 이름이 있어야 한다 (이름표가 프레임보다 먼저)
  Context robot(peer("race_robot"));
  std::atomic<bool> stop{false};
  std::atomic<int> got{0}, unnamed{0};
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) threads.emplace_back([&, t] {
    std::vector<std::unique_ptr<origin_test::Lidar>> nodes;
    for (int i = 0; !stop && i < 400; ++i) {
      nodes.push_back(std::make_unique<origin_test::Lidar>(robot, "n" + std::to_string(t) + "_" + std::to_string(i)));
      nodes.back()->publish("race", String{nodes.back()->name()}, srf_engine::QOS_KEEP_ALL);
      std::this_thread::sleep_for(1ms);
    }
  });
  for (int round = 0; round < 12; ++round) {
    Context viz(peer("race_viz" + std::to_string(round), {port(robot)}));
    const auto check = [&](const String& message) {
      ++got;
      const auto origin = srf_engine::net::message_origin();
      if (origin.node != message.data || origin.node_class != kLidar) ++unnamed;
    };
    auto subscription = viz.topics().subscribe<String>("race", check, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(40ms);
  }
  stop = true;
  for (auto& thread : threads) thread.join();
  CHECK(got > 0);
  CHECK_EQ(0, unnamed.load());
}

SRF_TEST(origin_action_topics_name_the_node) {
  Context context(Context::Options{});
  Node server_node(context, "mover"), client_node(context, "caller");
  srf_engine::ActionServer<int, int, int> server(server_node, "origin_go", [](srf_engine::ServerGoalHandle<int, int>& handle) { return handle.goal(); });
  srf_engine::ActionClient<int, int, int> client(client_node, "origin_go");
  CHECK(client.send_goal(1)->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  std::string publisher, subscriber;
  for (const auto& endpoint : context.topics().endpoints())
    if (endpoint.topic == "origin_go/_action/event") (endpoint.publisher ? publisher : subscriber) = endpoint.node;
  CHECK_EQ(std::string("mover"), publisher);
  CHECK_EQ(std::string("caller"), subscriber);
}
