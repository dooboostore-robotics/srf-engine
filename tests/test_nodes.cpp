#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf/app.hpp"
#include "srf/extension.hpp"
#include "srf/context.hpp"
#include "srf/tf/math.hpp"
#include "srf/nodes/diff_drive_odometry.hpp"
#include "srf/nodes/robot_state_publisher.hpp"
#include "srf/nodes/twist_mux.hpp"
#include "srf/msgs/rcl_interfaces.hpp"
#include "srf/parameter_rpc.hpp"
#include "srf/service.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/time/time.hpp"

#include "test_framework.hpp"

namespace {

const char* kUrdf = R"(
<robot name="test_bot">
  <link name="base_footprint"/>
  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/><child link="base_link"/>
    <origin xyz="0 0 0.01" rpy="0 0 0"/>
  </joint>
  <link name="base_link"/>
  <joint name="wheel_left_joint" type="continuous">
    <parent link="base_link"/><child link="wheel_left_link"/>
    <origin xyz="0 0.144 0.023"/><axis xyz="0 0 1"/>
  </joint>
  <link name="wheel_left_link"/>
  <joint name="scan_joint" type="fixed">
    <parent link="base_link"/><child link="base_scan"/>
    <origin xyz="-0.064 0 0.122"/>
  </joint>
  <link name="base_scan"/>
</robot>
)";

struct AddRequest {
  int a = 0;
  int b = 0;
};
struct AddResponse {
  int sum = 0;
};

}  // namespace

SRF_TEST(service_roundtrip_and_errors) {
  srf::Context context;
  srf::Node server_node(context, "server");
  srf::Node client_node(context, "client");
  auto server = server_node.create_service<AddRequest, AddResponse>(
      "add", [](const AddRequest& request) { return AddResponse{request.a + request.b}; });
  const AddResponse response = client_node.call_service<AddRequest, AddResponse>("add", AddRequest{2, 3});
  CHECK_EQ(5, response.sum);
  CHECK(context.services().has_service("add"));
  server.destroy();
  CHECK(!context.services().has_service("add"));
  CHECK_THROWS_AS((client_node.call_service<AddRequest, AddResponse>("add", AddRequest{1, 2})),
                  srf::ServiceNotFoundError);
  auto first = server_node.create_service<AddRequest, AddResponse>("dup", [](const AddRequest&) { return AddResponse{}; });
  (void)first;
  CHECK_THROWS_AS((server_node.create_service<AddRequest, AddResponse>(
                      "dup", [](const AddRequest&) { return AddResponse{}; })),
                  std::runtime_error);
}

SRF_TEST(node_parameter_services) {
  srf::Context context;
  srf::Node node(context, "param_node");
  auto gain = node.declare_parameter("gain", 3);
  srf::Node client(context, "param_client");

  srf::msgs::rcl_interfaces::GetParametersRequest get_request;
  get_request.names = {"gain"};
  const auto get_response = client.call_service<
      srf::msgs::rcl_interfaces::GetParametersRequest,
      srf::msgs::rcl_interfaces::GetParametersResponse>("param_node/get_parameters",
                                                          get_request);
  CHECK_EQ(1U, get_response.values.size());
  CHECK_EQ(std::int64_t{3}, get_response.values[0].integer_value);

  srf::msgs::rcl_interfaces::SetParametersRequest set_request;
  srf::msgs::rcl_interfaces::Parameter parameter;
  parameter.name = "gain";
  parameter.value.type = static_cast<std::uint8_t>(
      srf::msgs::rcl_interfaces::ParameterType::Integer);
  parameter.value.integer_value = 7;
  set_request.parameters.push_back(parameter);
  const auto set_response = client.call_service<
      srf::msgs::rcl_interfaces::SetParametersRequest,
      srf::msgs::rcl_interfaces::SetParametersResponse>("param_node/set_parameters",
                                                          set_request);
  CHECK_EQ(1U, set_response.results.size());
  CHECK(set_response.results[0].successful);
  CHECK_EQ(std::int64_t{7}, gain.value());

  srf::msgs::rcl_interfaces::ListParametersRequest list_request;
  list_request.prefixes = {"ga"};
  const auto list_response = client.call_service<
      srf::msgs::rcl_interfaces::ListParametersRequest,
      srf::msgs::rcl_interfaces::ListParametersResponse>("param_node/list_parameters",
                                                           list_request);
  CHECK(!list_response.result.empty());

  srf::msgs::rcl_interfaces::DescribeParametersRequest describe_request;
  describe_request.names = {"gain"};
  const auto describe_response = client.call_service<
      srf::msgs::rcl_interfaces::DescribeParametersRequest,
      srf::msgs::rcl_interfaces::DescribeParametersResponse>(
      "param_node/describe_parameters", describe_request);
  CHECK_EQ(1U, describe_response.descriptors.size());
  CHECK_EQ(static_cast<std::uint8_t>(srf::msgs::rcl_interfaces::ParameterType::Integer),
           describe_response.descriptors[0].type);

  srf::msgs::rcl_interfaces::SetParametersRequest bad_request;
  srf::msgs::rcl_interfaces::Parameter bad;
  bad.name = "missing";
  bad.value.type = static_cast<std::uint8_t>(
      srf::msgs::rcl_interfaces::ParameterType::Integer);
  bad.value.integer_value = 1;
  bad_request.parameters.push_back(bad);
  const auto bad_response = client.call_service<
      srf::msgs::rcl_interfaces::SetParametersRequest,
      srf::msgs::rcl_interfaces::SetParametersResponse>("param_node/set_parameters",
                                                          bad_request);
  CHECK_EQ(1U, bad_response.results.size());
  CHECK(!bad_response.results[0].successful);
}

SRF_TEST(robot_state_publisher_static_and_joint_tf) {
  srf::Context::Options options;
  options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  srf::Context context(options);
  srf::nodes::RobotStatePublisher rsp(context, "rsp", {{"robot_description", std::string(kUrdf)}});
  srf::Buffer buffer;
  srf::Node listener_node(context, "listener");
  srf::TransformListener listener(buffer, listener_node);
  CHECK(buffer.can_transform("base_link", "base_scan"));
  const auto static_transform = buffer.lookup_transform("base_link", "base_scan");
  CHECK_NEAR(-0.064, static_transform.transform.translation.x, 1e-9);
  CHECK_NEAR(0.122, static_transform.transform.translation.z, 1e-9);

  srf::msgs::JointState joint_state;
  joint_state.header.stamp = 1.0;
  joint_state.name = {"wheel_left_joint"};
  joint_state.position = {0.5};
  listener_node.publish(srf::JOINT_STATES_TOPIC_NAME, joint_state);
  const auto wheel = buffer.lookup_transform("base_link", "wheel_left_link", 1.0);
  const auto yaw = srf::tfmath::to_rpy(wheel.transform.rotation).yaw;
  CHECK_NEAR(0.5, yaw, 1e-6);
}

SRF_TEST(diff_drive_odometry_integrates_wheels) {
  srf::Context::Options options;
  options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  srf::Context context(options);
  srf::nodes::DiffDriveOdometry odometry(context, "odom", {{"publish_tf", false}});
  srf::msgs::Odometry latest;
  bool received = false;
  srf::Node monitor(context, "monitor");
  monitor.subscribe<srf::msgs::Odometry>("odom", [&](const srf::msgs::Odometry& message) {
    latest = message;
    received = true;
  });
  srf::msgs::JointState state;
  state.header.stamp = 0.0;
  state.name = {"wheel_left_joint", "wheel_right_joint"};
  state.position = {0.0, 0.0};
  monitor.publish(srf::JOINT_STATES_TOPIC_NAME, state);
  state.header.stamp = 1.0;
  state.position = {1.0, 1.0};
  monitor.publish(srf::JOINT_STATES_TOPIC_NAME, state);
  CHECK(received);
  CHECK_NEAR(0.033, latest.pose.pose.position.x, 1e-6);
  CHECK_NEAR(0.0, latest.pose.pose.position.y, 1e-6);
  CHECK_NEAR(0.033, latest.twist.twist.linear.x, 1e-6);
  CHECK_EQ(0u, odometry.jumps());
}

SRF_TEST(twist_mux_priority_timeout_and_forwarding) {
  srf::Context::Options options;
  options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  srf::Context context(options);
  srf::nodes::TwistMux mux(context, "mux",
                             {{"topics", std::vector<std::string>{"teleop"}},
                              {"cmd_vel_out", std::string("cmd_vel")}});
  srf::msgs::Twist received;
  bool got = false;
  srf::Node monitor(context, "mux_monitor");
  monitor.subscribe<srf::msgs::Twist>("cmd_vel", [&](const srf::msgs::Twist& twist) {
    received = twist;
    got = true;
  });
  monitor.publish("cmd_vel_teleop", srf::msgs::Twist{{0.2, 0.0, 0.0}, {0.0, 0.0, 0.5}});
  CHECK(got);
  CHECK_NEAR(0.2, received.linear.x, 1e-12);
  CHECK_NEAR(0.5, received.angular.z, 1e-12);
}

namespace {

struct RecordingBridge : srf::Extension {
  explicit RecordingBridge(std::vector<std::string>& log) : log_(log) {}
  void start(srf::Context& context) override {
    log_.push_back("bridge:start");
    // 노드가 생성 중에 낸 latched 토픽도 받아야 한다 (브리지가 먼저 시작하므로).
    subscription_ = context.topics().subscribe<srf::msgs::String>(
        "robot_description", [this](const srf::msgs::String& message) { log_.push_back("bridge:got " + message.data); },
        srf::QOS_LATCHED);
  }
  void shutdown() override {
    if (!stopped_) {
      stopped_ = true;
      subscription_.cancel();
      log_.push_back("bridge:shutdown");
    }
  }
  std::vector<std::string>& log_;
  srf::Subscription<srf::msgs::String> subscription_;
  bool stopped_ = false;
};

struct LoggingNode : srf::Node {
  LoggingNode(srf::Context& context, std::vector<std::string>& log) : Node(context, "logging_node"), log_(log) {
    log_.push_back("node:create");
    publish("robot_description", srf::msgs::String{"urdf"}, srf::QOS_LATCHED);
  }
  ~LoggingNode() override { log_.push_back("node:destroy"); }
  std::vector<std::string>& log_;
};

}  // namespace

SRF_TEST(app_starts_bridges_before_nodes_and_stops_them_first) {
  std::vector<std::string> log;
  {
    srf::App app(
        [&](srf::Context& context) {
          std::vector<std::unique_ptr<srf::Node>> nodes;
          nodes.push_back(std::make_unique<LoggingNode>(context, log));
          return nodes;
        },
        {}, srf::extensions(std::make_unique<RecordingBridge>(log)));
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
  auto clock = std::make_shared<srf::SimulatedTimeSource>(0.0);
  srf::Context::Options options;
  options.time_source = clock;
  srf::Context context(options);
  srf::Node node(context, "log_node");
  std::vector<srf::msgs::Log> logs;
  node.subscribe<srf::msgs::Log>("rosout", [&](const srf::msgs::Log& log) { logs.push_back(log); }, srf::QOS_KEEP_ALL);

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
