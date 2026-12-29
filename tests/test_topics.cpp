#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

SRF_TEST(topic_inline_publish_and_unsubscribe) {
  srf_engine::Context context;
  srf_engine::Node node(context, "topics");
  int received = 0;
  auto subscription = node.subscribe<srf_engine::msgs::String>("chat", [&](const srf_engine::msgs::String& message) {
    ++received;
    CHECK_EQ(std::string("hello"), message.data);
  });
  node.publish("chat", srf_engine::msgs::String{"hello"});
  CHECK_EQ(1, received);
  CHECK_EQ(1u, subscription.delivered());
  subscription.cancel();
  node.publish("chat", srf_engine::msgs::String{"again"});
  CHECK_EQ(1, received);
}

SRF_TEST(topic_type_is_locked) {
  srf_engine::Context context;
  srf_engine::Node node(context, "types");
  node.publish("mixed", 1);
  CHECK_THROWS_AS(node.subscribe<double>("mixed", [](double) {}), std::runtime_error);
  CHECK_THROWS_AS(node.publish("mixed", 1.5), std::runtime_error);
}

SRF_TEST(topic_latched_history) {
  srf_engine::Context context;
  srf_engine::Node node(context, "latch");
  node.publish("config", srf_engine::msgs::String{"one"}, srf_engine::QOS_LATCHED);
  node.publish("config", srf_engine::msgs::String{"two"}, srf_engine::QOS_LATCHED);
  std::string received;
  node.subscribe<srf_engine::msgs::String>("config", [&](const srf_engine::msgs::String& message) { received = message.data; },
                                      srf_engine::QOS_LATCHED);
  CHECK_EQ(std::string("two"), received);
}

SRF_TEST(topic_depth_drops_oldest) {
  srf_engine::Context::Options options;
  options.executor_threads = 1;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::Node node(context, "depth");
  std::mutex mutex;
  std::condition_variable cv;
  bool started = false;
  bool release = false;
  std::vector<int> received;
  auto subscription = node.subscribe<int>(
      "numbers",
      [&](const int& value) {
        std::unique_lock<std::mutex> lock(mutex);
        received.push_back(value);
        if (received.size() == 1) {
          started = true;
          cv.notify_all();
          cv.wait(lock, [&] { return release; });
        }
      },
      srf_engine::QOS_COMMAND);
  node.publish<int>("numbers", 1);
  {
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait(lock, [&] { return started; });
  }
  node.publish<int>("numbers", 2);
  node.publish<int>("numbers", 3);
  node.publish<int>("numbers", 4);
  {
    std::lock_guard<std::mutex> lock(mutex);
    release = true;
  }
  cv.notify_all();
  context.executor().join();
  CHECK_EQ(2u, received.size());
  if (received.size() == 2) {
    CHECK_EQ(1, received[0]);
    CHECK_EQ(4, received[1]);
  }
  CHECK_EQ(2u, subscription.dropped());
}

SRF_TEST(executor_pool_join) {
  srf_engine::Executor executor(4);
  std::atomic<int> count{0};
  for (int i = 0; i < 1000; ++i) {
    executor.post([&] { count.fetch_add(1, std::memory_order_relaxed); });
  }
  executor.join();
  CHECK_EQ(1000, count.load());
  executor.shutdown();
}

SRF_TEST(node_names_are_unique) {
  srf_engine::Context context;
  srf_engine::Node first(context, "same");
  CHECK_THROWS_AS(srf_engine::Node(context, "same"), std::runtime_error);
}

SRF_TEST(publish_after_shutdown_is_dropped) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  auto context = std::make_unique<srf_engine::Context>(options);
  auto node = std::make_unique<srf_engine::Node>(*context, "shutdown");
  context->shutdown();
  CHECK_NOTHROW(node->publish("late", 1));
}

SRF_TEST(topic_publisher_handle) {
  srf_engine::Context context;
  srf_engine::Node node(context, "publisher");
  std::vector<std::string> received;
  node.subscribe<srf_engine::msgs::String>("chat", [&](const srf_engine::msgs::String& message) { received.push_back(message.data); });
  auto publisher = node.create_publisher<srf_engine::msgs::String>("chat");
  CHECK(publisher.valid());
  publisher.publish(srf_engine::msgs::String{"a"});
  node.publish("chat", srf_engine::msgs::String{"b"});  // 이름으로 발행해도 같은 채널
  CHECK_EQ(2u, received.size());
  CHECK_EQ(std::string("a"), received[0]);
  // 타입이 다른 채널이면 만들 때 바로 실패한다.
  CHECK_THROWS_AS(node.create_publisher<int>("chat"), std::runtime_error);
  // latched 발행자는 나중 구독자에게도 전달된다.
  auto latched = node.create_publisher<srf_engine::msgs::String>("config", srf_engine::QOS_LATCHED);
  latched.publish(srf_engine::msgs::String{"late"});
  std::string late;
  node.subscribe<srf_engine::msgs::String>("config", [&](const srf_engine::msgs::String& message) { late = message.data; },
                                      srf_engine::QOS_LATCHED);
  CHECK_EQ(std::string("late"), late);
  context.shutdown();
  publisher.publish(srf_engine::msgs::String{"after shutdown"});  // 종료 뒤 발행은 조용히 무시
  CHECK_EQ(2u, received.size());
}

SRF_TEST(topic_default_qos_matches_ros2) {
  CHECK(srf_engine::QOS_DEFAULT.depth.has_value());
  CHECK_EQ(10u, *srf_engine::QOS_DEFAULT.depth);
  CHECK_EQ(5u, *srf_engine::QOS_SENSOR_DATA.depth);
  CHECK_EQ(1000u, *srf_engine::QOS_PARAMETER_EVENTS.depth);
  CHECK(!srf_engine::QOS_KEEP_ALL.depth.has_value());
}

namespace {
srf_engine::Context::Options remapped(std::vector<srf_engine::Remapping> rules) {
  srf_engine::Context::Options options;
  options.remappings = std::move(rules);
  return options;
}
}  // namespace

SRF_TEST(remap_all_nodes_every_topic_path) {
  srf_engine::Context context(remapped({{"scan", "scan_front"}}));
  srf_engine::Node node(context, "lidar");
  std::vector<std::string> raw, seen;
  // 레지스트리에 바로 붙은 구독은 규칙을 타지 않는다: 실제로 나간 이름을 본다
  auto wire = context.topics().subscribe<srf_engine::msgs::String>("scan_front", [&](const srf_engine::msgs::String& m) { raw.push_back(m.data); });
  auto plain = node.subscribe<srf_engine::msgs::String>("scan", [&](const srf_engine::msgs::String& m) { seen.push_back(m.data); });
  auto filtered = node.subscribe<srf_engine::msgs::String>("scan", [&](const srf_engine::msgs::String& m) { seen.push_back("f" + m.data); },
                                                           srf_engine::QOS_DEFAULT, [](const srf_engine::msgs::String& m) { return m.data == "1"; });
  auto publisher = node.create_publisher<srf_engine::msgs::String>("scan");
  publisher.publish(srf_engine::msgs::String{"1"});
  node.publish("scan", srf_engine::msgs::String{"2"});
  node.publish("scan", std::make_shared<const srf_engine::msgs::String>(srf_engine::msgs::String{"3"}));
  node.publish("scan", srf_engine::msgs::String{"4"}, srf_engine::QOS_DEFAULT, srf_engine::net::AppFilter{});
  CHECK_EQ(std::string("scan_front"), publisher.topic());
  CHECK_EQ(std::string("scan_front"), plain.topic());
  CHECK_EQ(std::string("scan_front"), node.resolve_name("scan"));
  CHECK_EQ(std::string("other"), node.resolve_name("other"));
  CHECK_EQ(4u, raw.size());
  CHECK_EQ(5u, seen.size());  // plain 4 + filtered 1
  for (const auto& info : context.topics().topic_info()) CHECK(info.topic != "scan");
  for (const auto& interface : node.interfaces()) CHECK(interface.name != "scan");  // diagnostics 는 실제 이름
}

SRF_TEST(remap_does_not_copy_the_message) {
  srf_engine::Context context(remapped({{"cloud", "cloud_front"}}));
  srf_engine::Node node(context, "camera");
  const srf_engine::msgs::String* received = nullptr;
  auto subscription = node.subscribe<srf_engine::msgs::String>("cloud", [&](const srf_engine::msgs::String& m) { received = &m; });
  const auto message = std::make_shared<const srf_engine::msgs::String>(srf_engine::msgs::String{"x"});
  node.publish("cloud", message);
  CHECK(received == message.get());
}

SRF_TEST(remap_first_matching_rule_wins_like_ros2) {
  // 노드 규칙을 앞에 적으면 그 노드만 다르게
  srf_engine::Context first(remapped({{"cmd_vel", "cmd_vel_nav", "controller"}, {"cmd_vel", "cmd_vel_all"}}));
  srf_engine::Node controller(first, "controller"), teleop(first, "teleop");
  CHECK_EQ(std::string("cmd_vel_nav"), controller.resolve_name("cmd_vel"));
  CHECK_EQ(std::string("cmd_vel_all"), teleop.resolve_name("cmd_vel"));
  // 전체 규칙이 앞이면 노드 규칙은 쓰이지 않는다 (rcl_remap_first_match 와 같다)
  srf_engine::Context second(remapped({{"cmd_vel", "cmd_vel_all"}, {"cmd_vel", "cmd_vel_nav", "controller"}}));
  srf_engine::Node late(second, "controller");
  CHECK_EQ(std::string("cmd_vel_all"), late.resolve_name("cmd_vel"));
  CHECK_EQ(1u, second.unused_remappings().size());
  CHECK_EQ(std::string("controller:cmd_vel:=cmd_vel_nav"), second.unused_remappings()[0]);
}

SRF_TEST(remap_is_applied_once_and_can_swap) {
  srf_engine::Context context(remapped({{"a", "b"}, {"b", "a"}, {"x", "y"}, {"y", "z"}}));
  srf_engine::Node node(context, "swap");
  CHECK_EQ(std::string("b"), node.resolve_name("a"));
  CHECK_EQ(std::string("a"), node.resolve_name("b"));
  CHECK_EQ(std::string("y"), node.resolve_name("x"));
}

SRF_TEST(remap_services_and_actions) {
  using srf_engine::msgs::String;
  srf_engine::Context context(remapped({{"mode", "robot1/mode"}, {"pick", "robot1/pick"}, {"arm/get_parameters", "arm/read"}}));
  srf_engine::Node server(context, "arm"), client(context, "viz");
  auto service = server.create_service<String, String>("mode", [](const String& request) { return String{request.data + "!"}; });
  CHECK_EQ(std::string("robot1/mode"), service.name());
  CHECK_EQ(std::string("go!"), (client.call_service<String, String>("mode", String{"go"}).data));
  CHECK(context.services().has_service("arm/read"));  // 파라미터 서비스도 노드의 서비스다
  CHECK(!context.services().has_service("arm/get_parameters"));
  srf_engine::ActionServer<String, String, String> action(server, "pick", [](srf_engine::ServerGoalHandle<String, String>& handle) { return handle.goal(); });
  srf_engine::ActionClient<String, String, String> caller(client, "pick");
  CHECK_EQ(std::string("robot1/pick"), action.name());
  CHECK(context.services().has_service("robot1/pick/send_goal"));
  const auto result = caller.send_goal(String{"can"})->result(5.0);
  CHECK(result.status == srf_engine::GoalStatus::Succeeded);
}

SRF_TEST(remap_latched_tf_static_rosout_and_parameter_events) {
  using namespace srf_engine;
  Context context(remapped({{"map", "map_office"}, {"tf_static", "robot1/tf_static"}, {ROSOUT_TOPIC_NAME, "robot1/log"}, {"parameter_events", "robot1/events", "mapper"}}));
  int events = 0, logs = 0, transforms = 0;
  std::string late;
  auto event_tap = context.topics().subscribe<ParameterEvent>("robot1/events", [&](const ParameterEvent& event) { events += event.name == "size"; });
  auto log_tap = context.topics().subscribe<msgs::Log>("robot1/log", [&](const msgs::Log&) { ++logs; });
  Node node(context, "mapper");
  node.declare_parameter<double>("size", 1.0);
  node.logger().info("hello");
  node.publish("map", msgs::String{"office"}, QOS_LATCHED);
  node.publish("tf_static", msgs::TFMessage{}, QOS_TF_STATIC);
  Node viewer(context, "viewer");  // 나중에 온 구독자도 바뀐 이름의 마지막 값을 받는다
  viewer.subscribe<msgs::String>("map", [&](const msgs::String& m) { late = m.data; }, QOS_LATCHED);
  viewer.subscribe<msgs::TFMessage>("tf_static", [&](const msgs::TFMessage&) { ++transforms; }, QOS_TF_STATIC);
  CHECK_EQ(1, events);
  CHECK_EQ(1, logs);
  CHECK_EQ(std::string("office"), late);
  CHECK_EQ(1, transforms);
  CHECK(context.unused_remappings().empty());
}

SRF_TEST(remap_unused_rules_are_reported_and_empty_names_rejected) {
  srf_engine::App app(
      [](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        nodes.push_back(std::make_unique<srf_engine::Node>(context, "one"));
        nodes[0]->create_publisher<srf_engine::msgs::String>("scan");
        return nodes;
      },
      remapped({{"scan", "scan2"}, {"scna", "scan3"}, {"scan", "scan4", "two"}}));
  const auto unused = app.context().unused_remappings();
  CHECK_EQ(2u, unused.size());
  CHECK_EQ(std::string("scna:=scan3"), unused[0]);
  CHECK_EQ(std::string("two:scan:=scan4"), unused[1]);
  CHECK_THROWS_AS(srf_engine::Context(remapped({{"scan", ""}})), std::invalid_argument);
  CHECK_THROWS_AS(srf_engine::Context(remapped({{"", "scan"}})), std::invalid_argument);
}
