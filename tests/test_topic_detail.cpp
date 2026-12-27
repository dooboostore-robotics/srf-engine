// 토픽 상세 (ros2 topic info -v 와 같은 내용): 발행자 · 구독마다 App · 노드 · QoS, 그 App 이 센 받음 · 버림
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/net/topic_detail.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::Node;
using srf_engine::msgs::String;

namespace {
Context::Options peer(const std::string& name, std::uint16_t server = 0) {
  Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.announce = false;
  if (server == 0) options.network.host = "127.0.0.1", options.network.relay.enabled = true;
  else options.network.servers = {"127.0.0.1:" + std::to_string(server)};
  return options;
}
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return done();
}
}  // namespace

SRF_TEST(topic_endpoints_name_the_node_and_its_qos) {
  Context context;
  Node driver(context, "driver"), mux(context, "twist_mux");
  auto subscription = mux.subscribe<String>("cmd", [](const String&) {}, srf_engine::QOS_COMMAND);
  const auto of = [&](bool publisher) {
    std::vector<srf_engine::TopicEndpoint> out;
    for (const auto& endpoint : context.topics().endpoints())
      if (endpoint.topic == "cmd" && endpoint.publisher == publisher) out.push_back(endpoint);
    return out;
  };
  CHECK(of(true).empty());  // 구독만 있다
  auto handle = driver.create_publisher<String>("cmd", srf_engine::QOS_LATCHED);
  CHECK_EQ(1u, of(true).size());  // 아직 안 냈어도 발행자다
  driver.publish("cmd", String{"x"}, srf_engine::QOS_CMD_VEL);
  driver.publish("cmd", std::make_shared<const String>(String{"x"}), srf_engine::QOS_CMD_VEL);
  driver.publish("cmd", String{"x"}, srf_engine::QOS_CMD_VEL, srf_engine::net::AppFilter{});
  context.topics().publish("cmd", String{"x"});  // 노드를 거치지 않았다
  const auto publishers = of(true);
  CHECK_EQ(2u, publishers.size());
  CHECK_EQ(std::string("driver"), publishers[0].node);
  CHECK(publishers[0].qos == srf_engine::QOS_CMD_VEL);  // 마지막으로 낸 것
  CHECK_EQ(std::string(""), publishers[1].node);
  const auto subscriptions = of(false);
  CHECK_EQ(1u, subscriptions.size());
  CHECK_EQ(std::string("twist_mux"), subscriptions[0].node);
  CHECK(subscriptions[0].qos == srf_engine::QOS_COMMAND);
  CHECK_EQ(4u, subscriptions[0].stats.received);
  driver.shutdown();
  CHECK_EQ(1u, of(true).size());  // 끝난 노드는 빠진다
  subscription.cancel();
  CHECK(of(false).empty());
}

SRF_TEST(topic_detail_asks_every_app) {
  // viz – hub – robot: 거쳐 닿는 App 의 것도. 받은 메시지를 다시 낸 것은 발행자로 세지 않는다
  Context hub(peer("detail_hub"));
  const auto port = hub.peer_network()->port();
  Context robot(peer("detail_robot", port)), viz(peer("detail_viz", port));
  Node mux(robot, "twist_mux"), teleop(viz, "teleop"), lidar(robot, "lidar");
  std::atomic<int> got{0};
  auto subscription = mux.subscribe<String>("cmd", [&](const String&) { ++got; }, srf_engine::QOS_COMMAND);
  lidar.publish("scan", String{"s"}, srf_engine::QOS_SENSOR_DATA);
  CHECK(eventually([&] { teleop.publish("cmd", String{"go"}, srf_engine::QOS_CMD_VEL); std::this_thread::sleep_for(20ms); return got >= 3; }));
  srf_engine::net::TopicDetail detail;
  CHECK(eventually([&] { detail = srf_engine::net::topic_detail(viz, "cmd"); return detail.subscriptions.size() == 1; }));
  CHECK_EQ(std::string("std_msgs/String"), detail.type);
  CHECK(detail.unknown.empty());
  CHECK_EQ(1u, detail.publishers.size());  // 로봇 · hub 가 받은 것은 그 App 의 발행이 아니다
  if (detail.publishers.size() != 1 || detail.subscriptions.size() != 1) return;
  CHECK_EQ(std::string("detail_viz"), detail.publishers[0].app);
  CHECK_EQ(std::string("teleop"), detail.publishers[0].node);
  CHECK(detail.publishers[0].qos == srf_engine::QOS_CMD_VEL);
  const auto& received = detail.subscriptions[0];
  CHECK_EQ(std::string("detail_robot"), received.app);
  CHECK_EQ(16u, received.app_id.size());
  CHECK_EQ(std::string("twist_mux"), received.node);
  CHECK(received.qos == srf_engine::QOS_COMMAND);
  CHECK(received.stats.received >= 3);
  // 로봇이 늦어 버린 수가 그대로 온다: 옛 속도 명령 (0.3 초) 이 latched 로 남아 있다가 늦게 구독한다
  srf_engine::QoS old = srf_engine::QOS_LATCHED;
  old.lifespan = 0.05;
  lidar.publish("goal", String{"g"}, old);
  std::this_thread::sleep_for(100ms);
  auto late = mux.subscribe<String>("goal", [](const String&) {}, srf_engine::QOS_LATCHED);
  const auto goal = srf_engine::net::topic_detail(viz, "goal");
  CHECK_EQ(1u, goal.subscriptions.size());
  if (!goal.subscriptions.empty()) CHECK_EQ(1u, goal.subscriptions[0].stats.expired);
  CHECK(srf_engine::net::topic_detail(viz, "nothing").type.empty());
  // 지금 스레드의 대상 (viz 가 보는 로봇) 이 다른 App 이어도 모든 App 에 묻는다
  const srf_engine::net::detail::PublishTargetScope only(srf_engine::net::app_id(hub.id()));
  const auto scoped = srf_engine::net::topic_detail(viz, "cmd");
  CHECK_EQ(1u, scoped.subscriptions.size());
  CHECK(scoped.unknown.empty());
}

SRF_TEST(topic_detail_says_which_app_did_not_answer) {
  Context viz(peer("silent_viz"));
  Context robot(peer("silent_robot", viz.peer_network()->port()));
  // endpoints 를 싣지 않는 App 흉내: 있는 척하지 않고 모른다고 적는다
  auto service = robot.services().create_service<srf_engine::msgs::Empty, String>("srf/apps/0123456789abcdef", [](const srf_engine::msgs::Empty&) { return String{"{}"}; });
  CHECK(eventually([&] {
    const auto detail = srf_engine::net::topic_detail(viz, "cmd");
    return detail.unknown.size() == 1 && detail.unknown[0] == "?#012345";
  }));
}
