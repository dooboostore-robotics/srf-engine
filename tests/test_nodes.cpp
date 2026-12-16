#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/app.hpp"
#include "srf_engine/extension.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/nodes/twist_mux_node.hpp"
#include "srf_engine/nodes/joint_state_mux_node.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_engine/util/json.hpp"

#include "test_framework.hpp"

#include <unistd.h>

namespace {


struct AddRequest {
  int a = 0;
  int b = 0;
};
struct AddResponse {
  int sum = 0;
};

}  // namespace

SRF_TEST(service_roundtrip_and_errors) {
  srf_engine::Context context;
  srf_engine::Node server_node(context, "server");
  srf_engine::Node client_node(context, "client");
  auto server = server_node.create_service<AddRequest, AddResponse>(
      "add", [](const AddRequest& request) { return AddResponse{request.a + request.b}; });
  const AddResponse response = client_node.call_service<AddRequest, AddResponse>("add", AddRequest{2, 3});
  CHECK_EQ(5, response.sum);
  CHECK(context.services().has_service("add"));
  server.destroy();
  CHECK(!context.services().has_service("add"));
  CHECK_THROWS_AS((client_node.call_service<AddRequest, AddResponse>("add", AddRequest{1, 2})),
                  srf_engine::ServiceNotFoundError);
  auto first = server_node.create_service<AddRequest, AddResponse>("dup", [](const AddRequest&) { return AddResponse{}; });
  (void)first;
  CHECK_THROWS_AS((server_node.create_service<AddRequest, AddResponse>(
                      "dup", [](const AddRequest&) { return AddResponse{}; })),
                  std::runtime_error);
}

SRF_TEST(node_parameter_services) {
  srf_engine::Context context;
  srf_engine::Node node(context, "param_node");
  auto gain = node.declare_parameter("gain", 3);
  srf_engine::Node client(context, "param_client");

  srf_engine::msgs::rcl_interfaces::GetParametersRequest get_request;
  get_request.names = {"gain"};
  const auto get_response = client.call_service<
      srf_engine::msgs::rcl_interfaces::GetParametersRequest,
      srf_engine::msgs::rcl_interfaces::GetParametersResponse>("param_node/get_parameters",
                                                          get_request);
  CHECK_EQ(1U, get_response.values.size());
  CHECK_EQ(std::int64_t{3}, get_response.values[0].integer_value);

  srf_engine::msgs::rcl_interfaces::SetParametersRequest set_request;
  srf_engine::msgs::rcl_interfaces::Parameter parameter;
  parameter.name = "gain";
  parameter.value.type = static_cast<std::uint8_t>(
      srf_engine::msgs::rcl_interfaces::ParameterType::Integer);
  parameter.value.integer_value = 7;
  set_request.parameters.push_back(parameter);
  const auto set_response = client.call_service<
      srf_engine::msgs::rcl_interfaces::SetParametersRequest,
      srf_engine::msgs::rcl_interfaces::SetParametersResponse>("param_node/set_parameters",
                                                          set_request);
  CHECK_EQ(1U, set_response.results.size());
  CHECK(set_response.results[0].successful);
  CHECK_EQ(std::int64_t{7}, gain.value());

  srf_engine::msgs::rcl_interfaces::ListParametersRequest list_request;
  list_request.prefixes = {"ga"};
  const auto list_response = client.call_service<
      srf_engine::msgs::rcl_interfaces::ListParametersRequest,
      srf_engine::msgs::rcl_interfaces::ListParametersResponse>("param_node/list_parameters",
                                                           list_request);
  CHECK(!list_response.result.empty());

  srf_engine::msgs::rcl_interfaces::DescribeParametersRequest describe_request;
  describe_request.names = {"gain"};
  const auto describe_response = client.call_service<
      srf_engine::msgs::rcl_interfaces::DescribeParametersRequest,
      srf_engine::msgs::rcl_interfaces::DescribeParametersResponse>(
      "param_node/describe_parameters", describe_request);
  CHECK_EQ(1U, describe_response.descriptors.size());
  CHECK_EQ(static_cast<std::uint8_t>(srf_engine::msgs::rcl_interfaces::ParameterType::Integer),
           describe_response.descriptors[0].type);

  srf_engine::msgs::rcl_interfaces::SetParametersRequest bad_request;
  srf_engine::msgs::rcl_interfaces::Parameter bad;
  bad.name = "missing";
  bad.value.type = static_cast<std::uint8_t>(
      srf_engine::msgs::rcl_interfaces::ParameterType::Integer);
  bad.value.integer_value = 1;
  bad_request.parameters.push_back(bad);
  const auto bad_response = client.call_service<
      srf_engine::msgs::rcl_interfaces::SetParametersRequest,
      srf_engine::msgs::rcl_interfaces::SetParametersResponse>("param_node/set_parameters",
                                                          bad_request);
  CHECK_EQ(1U, bad_response.results.size());
  CHECK(!bad_response.results[0].successful);
}

SRF_TEST(twist_mux_priority_timeout_and_forwarding) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::TwistMuxNode mux(context, "mux",
                             {{"topics", std::vector<std::string>{"teleop"}},
                              {"cmd_vel_out", std::string("cmd_vel")}});
  srf_engine::msgs::Twist received;
  bool got = false;
  srf_engine::Node monitor(context, "mux_monitor");
  monitor.subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& twist) {
    received = twist;
    got = true;
  });
  monitor.publish("cmd_vel_teleop", srf_engine::msgs::Twist{{0.2, 0.0, 0.0}, {0.0, 0.0, 0.5}});
  CHECK(got);
  CHECK_NEAR(0.2, received.linear.x, 1e-12);
  CHECK_NEAR(0.5, received.angular.z, 1e-12);
}

namespace {

struct RecordingBridge : srf_engine::Extension {
  explicit RecordingBridge(std::vector<std::string>& log) : log_(log) {}
  void start(srf_engine::Context& context) override {
    log_.push_back("bridge:start");
    // 노드가 생성 중에 낸 latched 토픽도 받아야 한다 (브리지가 먼저 시작하므로).
    subscription_ = context.topics().subscribe<srf_engine::msgs::String>(
        "robot_description", [this](const srf_engine::msgs::String& message) { log_.push_back("bridge:got " + message.data); },
        srf_engine::QOS_LATCHED);
  }
  void shutdown() override {
    if (!stopped_) {
      stopped_ = true;
      subscription_.cancel();
      log_.push_back("bridge:shutdown");
    }
  }
  std::vector<std::string>& log_;
  srf_engine::Subscription<srf_engine::msgs::String> subscription_;
  bool stopped_ = false;
};

struct LoggingNode : srf_engine::Node {
  LoggingNode(srf_engine::Context& context, std::vector<std::string>& log) : Node(context, "logging_node"), log_(log) {
    log_.push_back("node:create");
    publish("robot_description", srf_engine::msgs::String{"urdf"}, srf_engine::QOS_LATCHED);
  }
  ~LoggingNode() override { log_.push_back("node:destroy"); }
  std::vector<std::string>& log_;
};

}  // namespace

SRF_TEST(app_starts_bridges_before_nodes_and_stops_them_first) {
  std::vector<std::string> log;
  {
    srf_engine::App app(
        [&](srf_engine::Context& context) {
          std::vector<std::unique_ptr<srf_engine::Node>> nodes;
          nodes.push_back(std::make_unique<LoggingNode>(context, log));
          return nodes;
        },
        {}, srf_engine::extensions(std::make_unique<RecordingBridge>(log)));
    CHECK_EQ(3u, log.size());
    CHECK_EQ(std::string("bridge:start"), log[0]);
    CHECK_EQ(std::string("node:create"), log[1]);
    CHECK_EQ(std::string("bridge:got urdf"), log[2]);
  }
  CHECK_EQ(5u, log.size());
  CHECK_EQ(std::string("bridge:shutdown"), log[3]);
  CHECK_EQ(std::string("node:destroy"), log[4]);
}

SRF_TEST(log_records_caller_location_and_throttles) {
  auto clock = std::make_shared<srf_engine::SimulatedTimeSource>(0.0);
  srf_engine::Context::Options options;
  options.time_source = clock;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "log_node");
  std::vector<srf_engine::msgs::Log> logs;
  node.subscribe<srf_engine::msgs::Log>("rosout", [&](const srf_engine::msgs::Log& log) { logs.push_back(log); }, srf_engine::QOS_KEEP_ALL);

  const std::uint32_t line = __LINE__ + 1;
  node.logger().info("hello %d", 7);
  CHECK_EQ(1u, logs.size());
  CHECK_EQ(std::string("hello 7"), logs[0].msg);
  CHECK_EQ(line, logs[0].line);  // log.hpp가 아니라 부른 줄
  CHECK(std::string(logs[0].file).find("test_nodes.cpp") != std::string::npos);

  for (int i = 0; i < 3; ++i) {
    node.logger().info_once("once");
  }
  CHECK_EQ(2u, logs.size());

  for (int i = 0; i < 10; ++i) {  // 0.0 ~ 0.9초 사이 10번 → 1초 간격이면 1번
    clock->set(0.1 * i);
    node.logger().warn_throttle(1.0, "throttled");
  }
  CHECK_EQ(3u, logs.size());
  clock->set(1.5);
  node.logger().warn_throttle(1.0, "throttled");
  CHECK_EQ(4u, logs.size());
}

SRF_TEST(joint_state_mux_priority) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::JointStateMuxNode mux(context, "joint_state_mux");
  std::vector<double> received;
  srf_engine::Node monitor(context, "joint_mux_monitor");
  monitor.subscribe<srf_engine::msgs::JointState>("arm_joint_command", [&](const srf_engine::msgs::JointState& m) { received = m.position; });
  srf_engine::msgs::JointState moveit, teleop;
  moveit.position = {0.1};
  teleop.position = {0.9};
  monitor.publish("arm_joint_command_moveit", moveit);
  CHECK(received.size() == 1 && std::abs(received[0] - 0.1) < 1e-12);
  monitor.publish("arm_joint_command_teleop", teleop);  // 손 조작 (100) 이 MoveIt (10) 을 이긴다
  CHECK(std::abs(received[0] - 0.9) < 1e-12);
  monitor.publish("arm_joint_command_moveit", moveit);  // 손 조작이 살아 있는 동안 MoveIt 은 막힌다
  CHECK(std::abs(received[0] - 0.9) < 1e-12);
  CHECK_EQ(std::string("teleop"), mux.active());
}

namespace {

bool has_value(const srf_engine::msgs::DiagnosticStatus& status, const std::string& key, const std::string& value = {}) {
  return std::any_of(status.values.begin(), status.values.end(), [&](const srf_engine::msgs::KeyValue& kv) {
    return kv.key == key && (value.empty() || kv.value == value);
  });
}

const srf_engine::msgs::DiagnosticStatus* find_status(const srf_engine::msgs::DiagnosticArray& array, const std::string& name) {
  for (const auto& status : array.status) {
    if (status.name == name) return &status;
  }
  return nullptr;
}

}  // namespace

SRF_TEST(node_diagnostics_lists_interfaces_and_parameters) {
  srf_engine::Context context;
  srf_engine::Node node(context, "probe", {{"node_diagnostics_period", 0.0}});
  auto subscription = node.subscribe<srf_engine::msgs::Twist>("cmd_vel", [](const srf_engine::msgs::Twist&) {});
  node.publish("chatter", srf_engine::msgs::String{"hi"});
  node.publish("chatter", srf_engine::msgs::String{"again"});  // 같은 토픽은 한 번만 남는다
  auto server = node.create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "enable", [](const srf_engine::msgs::SetBoolRequest& request) {
        return srf_engine::msgs::SetBoolResponse{request.data, "ok"};
      });
  srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> action(
      node, "task", [](auto&) { return srf_engine::msgs::String{"done"}; });
  const auto status = node.diagnostic_status();
  CHECK_EQ(std::string("node/probe"), status.name);
  CHECK_EQ(0, static_cast<int>(status.level));
  CHECK(has_value(status, "subscriber/cmd_vel", "geometry_msgs/Twist"));
  CHECK(has_value(status, "publisher/chatter", "std_msgs/String"));
  CHECK(has_value(status, "service/enable", "std_srvs/SetBool_Request"));
  CHECK(has_value(status, "service/probe/list_parameters", "rcl_interfaces/srv/ListParameters_Request"));  // 부모 클래스가 연 파라미터 서비스도 보인다
  CHECK(has_value(status, "action_server/task", "std_msgs/String"));
  CHECK(has_value(status, "param/node_diagnostics_period"));
  CHECK(has_value(status, "param/log_level"));
  CHECK_EQ(1, static_cast<int>(std::count_if(status.values.begin(), status.values.end(),
                                             [](const auto& kv) { return kv.key == "publisher/chatter"; })));
}

SRF_TEST(node_diagnostics_published_on_period) {
  srf_engine::Context::Options options;
  auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.time_source = clock;
  srf_engine::Context context(options);
  std::mutex mutex;
  std::vector<std::string> names;
  srf_engine::Node monitor(context, "monitor", {{"node_diagnostics_period", 0.0}});
  auto subscription = monitor.subscribe<srf_engine::msgs::DiagnosticArray>(
      "diagnostics", [&](const srf_engine::msgs::DiagnosticArray& array) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& status : array.status) names.push_back(status.name);
      });
  srf_engine::Node talker(context, "talker", {{"node_diagnostics_period", 1.0}});
  clock->set(1.05);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(std::find(names.begin(), names.end(), "node/talker") != names.end());
  CHECK(std::find(names.begin(), names.end(), "node/monitor") == names.end());  // 0 이면 끈다
}

SRF_TEST(diagnostic_aggregator_groups_and_marks_stale) {
  srf_engine::Context::Options options;
  auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.time_source = clock;
  srf_engine::Context context(options);
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(context, "agg",
                                                     {{"stale_timeout", 2.0}, {"node_diagnostics_period", 0.0}});
  srf_engine::Node driver(context, "driver", {{"node_diagnostics_period", 0.0}});
  srf_engine::msgs::DiagnosticArray array;
  array.status.push_back({1, "opencr: board", "battery low", "opencr", {}});
  array.status.push_back({0, "node/talker", "", "", {}});
  driver.publish("diagnostics", array);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  auto aggregated = aggregator.aggregate();
  const auto* nodes = find_status(aggregated, "/Nodes");
  const auto* other = find_status(aggregated, "/Other");
  CHECK(nodes != nullptr);
  CHECK(other != nullptr);
  CHECK(find_status(aggregated, "/Nodes/node/talker") != nullptr);
  CHECK(find_status(aggregated, "/Other/opencr: board") != nullptr);
  if (nodes != nullptr) CHECK_EQ(0, static_cast<int>(nodes->level));
  if (other != nullptr) CHECK_EQ(1, static_cast<int>(other->level));
  const auto state = aggregator.toplevel(aggregated);
  CHECK_EQ(std::string("toplevel_state"), state.name);
  CHECK_EQ(1, static_cast<int>(state.level));

  clock->set(3.0);  // stale_timeout(2 s) 동안 새 값이 없다
  aggregated = aggregator.aggregate();
  const auto* talker = find_status(aggregated, "/Nodes/node/talker");
  CHECK(talker != nullptr);
  if (talker != nullptr) CHECK_EQ(3, static_cast<int>(talker->level));
  CHECK_EQ(3, static_cast<int>(aggregator.toplevel(aggregated).level));
}

SRF_TEST(diagnostic_aggregator_publishes_agg_and_toplevel) {
  srf_engine::Context::Options options;
  auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.time_source = clock;
  srf_engine::Context context(options);
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(context, "agg", {{"period", 0.5}, {"node_diagnostics_period", 0.0}});
  std::mutex mutex;
  int agg_count = 0;
  int toplevel_level = -1;
  srf_engine::Node monitor(context, "monitor", {{"node_diagnostics_period", 0.0}});
  auto agg_sub = monitor.subscribe<srf_engine::msgs::DiagnosticArray>(
      "diagnostics_agg", [&](const srf_engine::msgs::DiagnosticArray&) {
        std::lock_guard<std::mutex> lock(mutex);
        ++agg_count;
      });
  auto top_sub = monitor.subscribe<srf_engine::msgs::DiagnosticStatus>(
      "diagnostics_toplevel_state", [&](const srf_engine::msgs::DiagnosticStatus& status) {
        std::lock_guard<std::mutex> lock(mutex);
        toplevel_level = status.level;
      });
  srf_engine::msgs::DiagnosticArray array;
  array.status.push_back({2, "lds03: lidar", "disconnected", "", {}});
  monitor.publish("diagnostics", array);
  clock->set(0.55);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(agg_count >= 1);
  CHECK_EQ(2, toplevel_level);
}

SRF_TEST(node_read_only_parameter_rejects_set_parameters_and_describes_itself) {  // ROS 2 ParameterDescriptor.read_only
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_engine::Node node(context, "read_only_node");
  srf_engine::Node client(context, "read_only_client");
  rcl::ParameterDescriptor wiring;
  wiring.read_only = true;
  wiring.description = "input topic";
  auto topic = node.declare_parameter<std::string>("topic", "scan", wiring);
  auto gain = node.declare_parameter("gain", 3);
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "topic";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = "other";
  request.parameters.push_back(p);
  p = {};
  p.name = "gain";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Integer);
  p.value.integer_value = 9;
  request.parameters.push_back(p);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("read_only_node/set_parameters", request);
  CHECK_EQ(2U, response.results.size());
  if (response.results.size() == 2) {
    CHECK(!response.results[0].successful);
    CHECK(response.results[0].reason.find("읽기 전용") != std::string::npos);
    CHECK(response.results[1].successful);
  }
  CHECK_EQ(std::string("scan"), topic.value());
  CHECK_EQ(std::int64_t{9}, gain.value());
  CHECK_THROWS_AS(node.set_parameter("topic", std::string("x")), srf_engine::ParameterRejectedError);
  rcl::DescribeParametersRequest describe;
  describe.names = {"topic", "gain"};
  const auto described = client.call_service<rcl::DescribeParametersRequest, rcl::DescribeParametersResponse>("read_only_node/describe_parameters", describe);
  CHECK_EQ(2U, described.descriptors.size());
  if (described.descriptors.size() == 2) {
    CHECK(described.descriptors[0].read_only);
    CHECK_EQ(std::string("input topic"), described.descriptors[0].description);
    CHECK(!described.descriptors[1].read_only);
  }
}

SRF_TEST(diagnostic_aggregator_period_changes_take_effect) {  // a period set through the parameter service rebuilds the timer
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(context);
  srf_engine::Node client(context, "period_client");
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "period";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = 0.25;
  request.parameters.push_back(p);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>(aggregator.name() + "/set_parameters", request);
  CHECK(!response.results.empty() && response.results[0].successful);
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (!found && std::abs(timer.period - 0.25) < 1e-9) found = true;
  CHECK(found);
}
