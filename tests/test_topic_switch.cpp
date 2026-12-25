// 토픽 스위치: 노드가 내는 토픽마다 bool 파라미터 하나로 실행 중에 켜고 끈다 (Node::switch_topic)
#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/net/topic_detail.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using namespace srf_engine;
using msgs::OccupancyGrid;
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
// 표준 파라미터 서비스로 (viz · srf 가 부르는 길)
bool set(Context& context, const std::string& node, const std::string& parameter, bool on) {
  msgs::rcl_interfaces::SetParametersRequest request;
  request.parameters.push_back({parameter, parameter_value_message(ParamValue{on})});
  return context.services().call<msgs::rcl_interfaces::SetParametersRequest, msgs::rcl_interfaces::SetParametersResponse>(node + "/set_parameters", request).results.at(0).successful;
}
Twist moving(double x) {
  Twist twist;
  twist.linear.x = x;
  return twist;
}
OccupancyGrid grid(std::uint32_t width) {
  OccupancyGrid out;
  out.info.width = width;
  return out;
}
}  // namespace

SRF_TEST(topic_switch_exists_for_every_topic_a_node_publishes) {
  Context::Options options;
  options.remappings = {{"scan", "front/scan", ""}};
  Context context(options);
  Node node(context, "sensor", {{"enable_quiet", false}});
  std::atomic<int> scans{0}, quiet{0}, own{0};
  auto s1 = context.topics().subscribe<String>("front/scan", [&](const String&) { ++scans; }, QOS_KEEP_ALL);
  auto s2 = context.topics().subscribe<String>("quiet", [&](const String&) { ++quiet; }, QOS_KEEP_ALL);
  auto s3 = context.topics().subscribe<String>("sensor/deep/state", [&](const String&) { ++own; }, QOS_KEEP_ALL);
  node.switch_topic("scan");  // 켤 때부터 목록에 보인다
  auto handle = node.create_publisher<String>("scan", QOS_KEEP_ALL);
  node.publish("quiet", String{"q"});
  node.publish("sensor/deep/state", String{"d"});
  node.publish("tf", msgs::TFMessage{}, QOS_TF);
  const auto declared = context.parameters().declared("sensor");
  // 이름은 바꾸기 (remapping) 전의 토픽에서. rosout · 진단 · 파라미터 이벤트도
  for (const char* name : {"enable_scan", "enable_quiet", "enable_deep_state", "publish_tf", "enable_rosout", "enable_diagnostics", "enable_parameter_events"}) CHECK(declared.count(name) == 1);
  handle.publish(String{"1"});
  CHECK(eventually([&] { return scans == 1 && own == 1; }));
  settle();
  CHECK_EQ(0, quiet.load());  // 꺼진 채 시작 (yaml): 처음 것도 새지 않는다
  CHECK(set(context, "sensor", "enable_scan", false));
  CHECK(!node.publishes("scan") && node.publishes("quiet") == false && node.publishes("sensor/deep/state"));
  handle.publish(String{"2"});
  node.publish("scan", String{"3"}, QOS_KEEP_ALL);
  context.topics().publish("front/scan", String{"4"}, QOS_KEEP_ALL, "sensor");  // 노드 이름으로 바로 내는 센서
  settle();
  CHECK_EQ(1, scans.load());
  bool listed = false;
  for (const auto& endpoint : net::topic_detail(context, "front/scan").publishers) listed = listed || (endpoint.node == "sensor" && endpoint.parameter == "enable_scan" && !endpoint.on);
  CHECK(listed);
  CHECK(set(context, "sensor", "enable_scan", true));
  handle.publish(String{"5"});
  CHECK(eventually([&] { return scans == 2; }));
}

SRF_TEST(topic_switch_stops_a_moving_robot_with_one_zero) {
  Context context;
  Node node(context, "controller");
  node.switch_topic("cmd_vel", {.warning = "로봇이 선다"});
  std::mutex mutex;
  std::vector<double> got;
  auto s = context.topics().subscribe<Twist>("cmd_vel", [&](const Twist& t) { std::lock_guard lock(mutex); got.push_back(t.linear.x); }, QOS_KEEP_ALL);
  const auto seen = [&] { std::lock_guard lock(mutex); return got; };
  node.publish("cmd_vel", moving(0.2), QOS_CMD_VEL);
  CHECK(set(context, "controller", "enable_cmd_vel", false));
  CHECK(set(context, "controller", "enable_cmd_vel", false));  // 같은 값을 또 줘도 한 번
  node.publish("cmd_vel", moving(0.3), QOS_CMD_VEL);
  settle();
  CHECK(seen() == (std::vector<double>{0.2, 0.0}));
  // 이미 서 있으면 아무것도 내지 않는다 (다른 쪽이 몰고 있는 로봇을 세우지 않게)
  CHECK(set(context, "controller", "enable_cmd_vel", true));
  node.publish("cmd_vel", Twist{}, QOS_CMD_VEL);
  CHECK(set(context, "controller", "enable_cmd_vel", false));
  settle();
  CHECK(seen() == (std::vector<double>{0.2, 0.0, 0.0}));
  // 다른 스레드가 계속 내는 중에 껐다 켜도, 꺼진 뒤 마지막은 0 이다
  CHECK(set(context, "controller", "enable_cmd_vel", true));
  std::atomic<bool> stop{false};
  std::thread loop([&] { while (!stop) node.publish("cmd_vel", moving(0.5), QOS_CMD_VEL), std::this_thread::sleep_for(1ms); });
  for (int i = 0; i < 20; ++i) {
    std::this_thread::sleep_for(7ms);
    CHECK(set(context, "controller", "enable_cmd_vel", false));
    settle();
    CHECK_EQ(0.0, seen().back());
    CHECK(set(context, "controller", "enable_cmd_vel", true));
  }
  stop = true;
  loop.join();
}

namespace {
// 표시한 스레드가 발행하다 (문을 지난 뒤, 나가기 전에) 한 번 멈춘다
thread_local bool t_late = false;
struct PausingTime final : TimeSource {
  mutable std::atomic<int> waiting{0};
  std::atomic<bool> go{false};
  SystemTimeSource real;
  double now() const override { return real.now(); }
  double monotonic() const override {
    if (std::exchange(t_late, false)) {
      ++waiting;
      while (!go) std::this_thread::sleep_for(1ms);
    }
    return real.monotonic();
  }
  bool realtime() const override { return true; }
};
}  // namespace

// 내는 중에 껐다: 늦게 나간 속도 · 진단이 끄는 말 뒤에 남지 않는다 (로봇이 계속 가거나, 떠난 노드가 STALE 로 남았다)
SRF_TEST(topic_switch_has_the_last_word_over_a_publish_on_its_way) {
  for (const bool velocity : {true, false}) {
    const auto time = std::make_shared<PausingTime>();
    Context::Options options;
    options.time_source = time;
    Context context(options);
    Node node(context, "controller", {{"node_diagnostics_period", 0.0}});
    std::mutex mutex;
    std::vector<std::string> got;
    auto s1 = context.topics().subscribe<Twist>("cmd_vel", [&](const Twist& t) { std::lock_guard lock(mutex); got.push_back(t.linear.x == 0.0 ? "off" : "on"); }, QOS_KEEP_ALL);
    auto s2 = context.topics().subscribe<msgs::DiagnosticArray>("diagnostics", [&](const msgs::DiagnosticArray& a) { std::lock_guard lock(mutex); for (const auto& one : a.status) if (one.name == "arm") got.push_back(one.message == DIAGNOSTIC_OFF ? "off" : "on"); }, QOS_KEEP_ALL);
    const auto publish = [&] {
      if (velocity) node.publish("cmd_vel", moving(0.5), QOS_CMD_VEL);
      else node.publish("diagnostics", msgs::DiagnosticArray{{}, {{0, "arm", "ok", "", {}}}});
    };
    publish();
    std::thread late([&] { t_late = true, publish(); }), later([&] { t_late = true, publish(); });
    CHECK(eventually([&] { return time->waiting == 2; }));
    CHECK(set(context, "controller", velocity ? "enable_cmd_vel" : "enable_diagnostics", false));
    time->go = true;
    late.join(), later.join();
    settle();
    std::lock_guard lock(mutex);
    CHECK_EQ(6u, got.size());  // 처음 것 · 끄는 말 · 늦은 둘과 그 뒤의 끄는 말 둘
    CHECK(got.at(1) == "off" && got.back() == "off");
  }
}

SRF_TEST(topic_switch_keeps_latched_values_for_later) {
  Context context;
  Node server(context, "map_server"), costmap(context, "costmap"), other(context, "planner");
  costmap.switch_topic("costmap/costmap", {.clear = true});  // 화면용: 끄면 화면에서도 사라지게 빈 것을
  std::mutex mutex;
  std::vector<std::uint32_t> maps, costs;
  auto s1 = context.topics().subscribe<OccupancyGrid>("map", [&](const OccupancyGrid& m) { std::lock_guard lock(mutex); maps.push_back(m.info.width); }, QOS_LATCHED);
  auto s2 = context.topics().subscribe<OccupancyGrid>("costmap/costmap", [&](const OccupancyGrid& m) { std::lock_guard lock(mutex); costs.push_back(m.info.width); }, QOS_LATCHED);
  const auto is = [&](const std::vector<std::uint32_t>& list, std::vector<std::uint32_t> want) { return eventually([&] { std::lock_guard lock(mutex); return list == want; }, 500ms); };
  server.publish("map", grid(10), QOS_LATCHED);
  costmap.publish("costmap/costmap", grid(5), QOS_LATCHED);
  CHECK(is(maps, {10}) && is(costs, {5}));
  CHECK(set(context, "map_server", "enable_map", false));
  CHECK(set(context, "costmap", "enable_costmap", false));
  settle();
  CHECK(is(maps, {10}));      // 빈 지도는 "지도를 내려라" 로 읽힌다: 내지 않는다
  CHECK(is(costs, {5, 0}));
  CHECK(set(context, "map_server", "enable_map", true));
  settle();
  CHECK(is(maps, {10}));      // 그대로면 다시 내지 않는다 (받는 쪽이 새 지도로 알고 주행을 멈춘다)
  CHECK(set(context, "map_server", "enable_map", false));
  server.publish("map", grid(20), QOS_LATCHED);
  settle();
  CHECK(is(maps, {10}));
  CHECK(set(context, "map_server", "enable_map", true));
  CHECK(is(maps, {10, 20}));  // 꺼진 동안 바뀐 것은 켜면 바로
  CHECK(set(context, "costmap", "enable_costmap", true));
  CHECK(is(costs, {5, 0, 5}));
  // 같은 토픽을 다른 노드도 내고 있으면 그 값을 빈 것으로 덮지 않는다
  other.publish("costmap/costmap", grid(7), QOS_LATCHED);
  CHECK(is(costs, {5, 0, 5, 7}));
  CHECK(set(context, "costmap", "enable_costmap", false));
  settle();
  CHECK(is(costs, {5, 0, 5, 7}));
}

SRF_TEST(topic_switch_uses_the_nodes_own_parameter_and_tells_it) {
  Context context;
  Node node(context, "camera");
  node.declare_parameter<bool>("enable_color", true);  // 노드가 먼저 선언했으면 거기에 묶는다
  node.declare_parameter<std::string>("enable_text", "x");
  std::vector<bool> told;
  node.switch_topic("color/image", {.parameter = "enable_color", .on_change = [&](bool on) { told.push_back(on); }});
  node.switch_topic("color/info", {.parameter = "enable_color"});  // 파라미터 하나가 토픽 둘
  node.switch_topic("depth", {.parameter = "enable_depth", .on = false});
  node.set_parameter("enable_color", false);
  CHECK(!node.publishes("color/image") && !node.publishes("color/info") && !node.publishes("depth"));
  node.set_parameter("enable_color", true);
  CHECK(node.publishes("color/image") && node.publishes("color/info"));
  CHECK(told == (std::vector<bool>{false, true}));
  node.publish("text", String{"x"});  // 이름이 다른 형으로 이미 쓰였다: 던지지 않고 그냥 낸다
  CHECK(node.publishes("text"));
}

SRF_TEST(topic_switch_off_is_not_a_fault) {
  Context::Options options;
  Context context(options);
  nodes::DiagnosticAggregatorNode aggregator(context, "aggregator", {{"period", 0.02}, {"stale_timeout", 0.3}, {"node_diagnostics_period", 0.0}});
  Node node(context, "arm", {{"node_diagnostics_period", 0.05}});
  std::mutex mutex;
  msgs::DiagnosticArray last;
  auto s = context.topics().subscribe<msgs::DiagnosticArray>("diagnostics_agg", [&](const msgs::DiagnosticArray& a) { std::lock_guard lock(mutex); last = a; });
  const auto level = [&]() -> int {
    std::lock_guard lock(mutex);
    for (const auto& status : last.status) if (status.name == "/Nodes/node/arm") return status.level;
    return -1;
  };
  CHECK(eventually([&] { return level() == 0; }));
  CHECK(set(context, "arm", "enable_diagnostics", false));
  CHECK(eventually([&] { return level() == -1; }));
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(-1, level());  // STALE 이 되지 않는다
  CHECK(set(context, "arm", "enable_diagnostics", true));
  CHECK(eventually([&] { return level() == 0; }));

  // deadline 을 약속한 토픽도 끄면 어긴 것이 아니다 (내는 쪽 · 받는 쪽)
  QoS qos = QOS_DEFAULT;
  qos.deadline = 0.05;
  Node viewer(context, "viewer", {{"node_diagnostics_period", 0.0}});
  auto subscription = viewer.subscribe<String>("beat", [](const String&) {}, qos);
  auto beat = node.create_publisher<String>("beat", qos);
  beat.publish(String{});
  settle();
  CHECK(set(context, "arm", "enable_beat", false));
  const auto missed = beat.deadline_missed();
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(missed, beat.deadline_missed());
  CHECK_EQ(0, static_cast<int>(viewer.diagnostic_status().level));
  CHECK_EQ(0, static_cast<int>(node.diagnostic_status().level));
}
