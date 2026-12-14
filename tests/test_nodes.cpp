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
#include "srf_engine/tf/math.hpp"
#include "srf_engine/nodes/diff_drive_odometry.hpp"
#include "srf_engine/nodes/resource_monitor.hpp"
#include "srf_engine/nodes/robot_state_publisher.hpp"
#include "srf_engine/nodes/twist_mux.hpp"
#include "srf_engine/nodes/joint_state_mux.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/tf/tf_ros.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_engine/util/json.hpp"

#include "test_framework.hpp"

#include <unistd.h>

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

SRF_TEST(robot_state_publisher_static_and_joint_tf) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::RobotStatePublisher rsp(context, "rsp", {{"robot_description", std::string(kUrdf)}});
  srf_engine::Buffer buffer;
  srf_engine::Node listener_node(context, "listener");
  srf_engine::TransformListener listener(buffer, listener_node);
  CHECK(buffer.can_transform("base_link", "base_scan"));
  const auto static_transform = buffer.lookup_transform("base_link", "base_scan");
  CHECK_NEAR(-0.064, static_transform.transform.translation.x, 1e-9);
  CHECK_NEAR(0.122, static_transform.transform.translation.z, 1e-9);

  srf_engine::msgs::JointState joint_state;
  joint_state.header.stamp = 1.0;
  joint_state.name = {"wheel_left_joint"};
  joint_state.position = {0.5};
  listener_node.publish(srf_engine::JOINT_STATES_TOPIC_NAME, joint_state);
  const auto wheel = buffer.lookup_transform("base_link", "wheel_left_link", 1.0);
  const auto yaw = srf_engine::tfmath::to_rpy(wheel.transform.rotation).yaw;
  CHECK_NEAR(0.5, yaw, 1e-6);
}

SRF_TEST(diff_drive_odometry_integrates_wheels) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::DiffDriveOdometry odometry(context, "odom", {{"publish_tf", false}});
  srf_engine::msgs::Odometry latest;
  bool received = false;
  srf_engine::Node monitor(context, "monitor");
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) {
    latest = message;
    received = true;
  });
  srf_engine::msgs::JointState state;
  state.header.stamp = 0.0;
  state.name = {"wheel_left_joint", "wheel_right_joint"};
  state.position = {0.0, 0.0};
  monitor.publish(srf_engine::JOINT_STATES_TOPIC_NAME, state);
  state.header.stamp = 1.0;
  state.position = {1.0, 1.0};
  monitor.publish(srf_engine::JOINT_STATES_TOPIC_NAME, state);
  CHECK(received);
  CHECK_NEAR(0.033, latest.pose.pose.position.x, 1e-6);
  CHECK_NEAR(0.0, latest.pose.pose.position.y, 1e-6);
  CHECK_NEAR(0.033, latest.twist.twist.linear.x, 1e-6);
  CHECK_EQ(0u, odometry.jumps());
}

SRF_TEST(twist_mux_priority_timeout_and_forwarding) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::TwistMux mux(context, "mux",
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

SRF_TEST(resource_monitor_cpu_percent_from_proc_stat) {
  using namespace srf_engine::nodes;
  // user nice system idle iowait irq softirq steal
  const auto before = parse_proc_stat("cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 50 0 50 350 50 0 0 0 0 0\ncpu1 50 0 50 350 50 0 0 0 0 0\nintr 1\n");
  const auto after = parse_proc_stat("cpu  200 0 200 750 150 0 0 0 0 0\ncpu0 100 0 100 375 75 0 0 0 0 0\ncpu1 100 0 100 375 75 0 0 0 0 0\nintr 2\n");
  CHECK_EQ(static_cast<std::size_t>(3), before.size());  // 전체 + 코어 2
  // 전체: total +300, idle(+iowait) +100 → busy 200 → 66.7 %
  CHECK_NEAR(66.67, cpu_percent(before[0], after[0]), 0.01);
  CHECK_NEAR(0.0, cpu_percent(after[0], after[0]), 1e-9);  // 시간이 안 흘렀으면 0
}

SRF_TEST(resource_monitor_parses_meminfo) {
  const auto mem = srf_engine::nodes::parse_meminfo("MemTotal:  4096000 kB\nMemFree: 100 kB\nMemAvailable:  1024000 kB\nSwapTotal: 2048000 kB\nSwapFree: 2048000 kB\n");
  CHECK_NEAR(4000.0, mem.total_mb, 1e-6);
  CHECK_NEAR(1000.0, mem.available_mb, 1e-6);
  CHECK_NEAR(2000.0, mem.swap_total_mb, 1e-6);
  CHECK_NEAR(2000.0, mem.swap_free_mb, 1e-6);
}

SRF_TEST(resource_monitor_publishes_resources_diagnostics) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  std::vector<srf_engine::msgs::DiagnosticStatus> got;
  auto subscription = context.topics().subscribe<srf_engine::msgs::DiagnosticArray>(
      "diagnostics", [&](const srf_engine::msgs::DiagnosticArray& array) { for (const auto& s : array.status) got.push_back(s); });
  srf_engine::nodes::ResourceMonitor monitor(context, "diagnostics", 0.1);
  time_source->set(0.1);  // 첫 샘플: CPU 비교 대상이 아직 없다
  time_source->set(0.2);  // 둘째부터 cpu 값이 나온다
  CHECK(got.size() >= 2);
  const auto& status = got.back();
  CHECK_EQ(std::string("Resources"), status.name);
  bool has_mem = false, has_cpu = false;
  for (const auto& kv : status.values) {
    has_mem = has_mem || kv.key == "mem_percent";
    has_cpu = has_cpu || kv.key == "cpu_percent";
  }
#ifdef __linux__
  CHECK(has_mem);
  CHECK(has_cpu);
#endif
  // viz(TUI · Qt)가 쓰는 파서: 노드가 낸 항목을 그대로 읽는다
  const auto sample = srf_engine::nodes::parse_resources(srf_engine::msgs::DiagnosticArray{{}, {status}});
  CHECK(sample.has_value());
  CHECK_EQ(status.hardware_id, sample->host);
#ifdef __linux__
  CHECK(sample->mem_percent > 0 && sample->mem_total_mb > 0);
  CHECK(!sample->cores.empty());
#endif
}

SRF_TEST(resource_monitor_parse_resources_reads_all_keys) {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = "Resources";
  status.hardware_id = "pak";
  status.level = 1;
  status.message = "cpu 91%";
  status.values = {{"cpu_percent", "91.5"}, {"cpu_cores_percent", "100,50,0"}, {"mem_percent", "60.0"}, {"mem_used_mb", "2400"},
                   {"mem_total_mb", "4000"}, {"gpu_name", "RTX"}, {"gpu_percent", "7"}, {"load_avg", "1 2 3"}};
  srf_engine::msgs::DiagnosticArray array;
  array.status = {srf_engine::msgs::DiagnosticStatus{}, status};  // 다른 항목이 섞여 있어도
  const auto sample = srf_engine::nodes::parse_resources(array);
  CHECK(sample.has_value());
  CHECK_NEAR(91.5, sample->cpu, 1e-9);
  CHECK_EQ(static_cast<std::size_t>(3), sample->cores.size());
  CHECK_NEAR(50.0, sample->cores[1], 1e-9);
  CHECK(sample->has_gpu);
  CHECK_NEAR(7.0, sample->gpu_percent, 1e-9);
  CHECK_NEAR(-1.0, sample->swap_total_mb, 1e-9);  // 없는 값
  CHECK_EQ(std::string("1 2 3"), sample->load_avg);
  CHECK_EQ(1, sample->level);
  CHECK(!srf_engine::nodes::parse_resources(srf_engine::msgs::DiagnosticArray{}).has_value());
}

SRF_TEST(joint_state_mux_priority) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_engine::nodes::JointStateMux mux(context, "joint_state_mux");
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

SRF_TEST(system_command_exit_code_timeout_and_truncation) {
  using srf_engine::nodes::run_command;
  const auto done = run_command("echo hi; echo err >&2; exit 3", 5.0);
  CHECK_EQ(3, done.exit_code);
  CHECK_EQ(std::string("hi\nerr\n"), done.output);
  CHECK(!done.timed_out && !done.truncated);
  const auto slow = run_command("sleep 5", 0.3);
  CHECK(slow.timed_out);
  CHECK(slow.ms < 2000.0);
  const auto big = run_command("head -c 100000 /dev/zero | tr '\\0' a", 5.0, 1000);
  CHECK_EQ(static_cast<std::size_t>(1000), big.output.size());
  CHECK(big.truncated);
  CHECK_EQ(0, big.exit_code);
#ifdef __linux__
  int leak[2];
  CHECK_EQ(0, pipe(leak));  // CLOEXEC 아닌 fd (엔진의 소켓처럼) 가 셸에 새지 않는다
  const auto fds = run_command("[ -e /proc/$$/fd/" + std::to_string(leak[0]) + " ] && echo leaked || echo clean", 5.0);
  CHECK_EQ(std::string("clean\n"), fds.output);
  close(leak[0]);
  close(leak[1]);
#endif
  {  // 서비스 응답도 선 위 문자열 한계 (65535) 안으로 — 넘으면 잘려 JSON 이 깨진다
    srf_engine::Context context;
    srf_engine::nodes::ResourceMonitor monitor(context, "diagnostics", 1.0);
    const auto reply = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(
        "system/command", srf_engine::msgs::String{R"({"cmd":"head -c 100000 /dev/zero | tr '\\0' '\\033'"})"});
    CHECK(reply.data.size() < 65535);
    const auto json = srf_engine::Json::parse(reply.data);
    CHECK(json.has_value() && (*json)["truncated"].as_bool());
  }
  const auto background = run_command("sleep 3 & echo started", 5.0);  // 뒤로 돌린 자식이 출력 파이프를 쥐고 있어도 sh 가 끝나면 돌아온다
  CHECK(background.ms < 1500.0);
  CHECK_EQ(std::string("started\n"), background.output);
}

SRF_TEST(system_terminal_echo_read_close_and_idle) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  std::mutex mutex;
  std::map<int, std::string> output;
  std::map<int, srf_engine::Json> exits;
  std::size_t biggest = 0;  // 출력 메시지 하나의 최대 바이트
  auto subscription = context.topics().subscribe<srf_engine::msgs::String>("system/terminal/out", [&](const srf_engine::msgs::String& message) {
    const auto json = srf_engine::Json::parse(message.data);
    std::lock_guard<std::mutex> lock(mutex);
    biggest = std::max(biggest, message.data.size());
    const int id = static_cast<int>((*json)["id"].as_int());
    if (json->contains("exit")) exits[id] = *json; else output[id] += (*json)["data"].as_string();
  }, srf_engine::QOS_KEEP_ALL);  // 큰 출력은 한 번에 여러 조각 — 버리지 않게 (viz-web 도 깊게 받는다)
  // 유휴 종료 30 s 로 에코 · 읽기 · 큰 출력을 본다: 200 kB 가 pty 로 오는 데 1 초 넘게 걸릴 수 있어, 1 s 로 두면 출력 중간에 닫혔다.
  // 유휴 종료 자체는 아래에서 파라미터 terminal_idle_s 를 1 s 로 바꿔 본다
  srf_engine::nodes::ResourceMonitor monitor(context, "diagnostics", 1.0, 30.0);
  const auto call = [&](const std::string& name, const std::string& body) {
    return *srf_engine::Json::parse(context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>("system/terminal/" + name, srf_engine::msgs::String{body}).data);
  };
  double t = 0;
  const auto wait_for = [&](const std::function<bool()>& done) {
    for (int i = 0; i < 200; ++i) {
      time_source->set(t += 0.05);
      { std::lock_guard<std::mutex> lock(mutex); if (done()) return true; }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };
  const auto opened = call("open", R"({"cols":100,"rows":30})");
  CHECK(opened["ok"].as_bool());
  const int id = static_cast<int>(opened["id"].as_int());
  CHECK(call("in", R"({"id":)" + std::to_string(id) + R"(,"data":"echo hi$((40+2))\n"})")["ok"].as_bool());
  CHECK(wait_for([&] { return output[id].find("hi42") != std::string::npos; }));
  call("in", R"({"id":)" + std::to_string(id) + R"(,"data":"read x; echo got-$x\n"})");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  call("in", R"({"id":)" + std::to_string(id) + R"(,"data":"abc\n"})");
  CHECK(wait_for([&] { return output[id].find("got-abc") != std::string::npos; }));
  // viz 는 입력을 토픽으로 보낸다 (응답 없음)
  context.topics().publish<srf_engine::msgs::String>("system/terminal/in", srf_engine::msgs::String{R"({"id":)" + std::to_string(id) + R"(,"data":"echo topic$((6*7))\n"})"});
  CHECK(wait_for([&] { return output[id].find("topic42") != std::string::npos; }));
  // 큰 출력은 선 위 문자열 한계 (65535) 안의 조각으로 나뉘어 빠짐없이 온다
  call("in", R"({"id":)" + std::to_string(id) + R"(,"data":"head -c 200000 /dev/zero | tr '\\0' a; echo; echo big-$((1+1))-done\n"})");
  CHECK(wait_for([&] { return output[id].find("big-2-done") != std::string::npos; }));  // 입력 메아리에는 없는 글자 — 명령이 끝났다
  const auto as = std::count(output[id].begin(), output[id].end(), 'a');
  if (as < 200000) std::printf("    'a' %ld 개만 왔다\n", static_cast<long>(as));
  CHECK(as >= 200000);
  CHECK(biggest < 65535);
  CHECK(call("resize", R"({"id":)" + std::to_string(id) + R"(,"cols":120,"rows":40})")["ok"].as_bool());
  CHECK(call("close", R"({"id":)" + std::to_string(id) + "}")["ok"].as_bool());
  CHECK(wait_for([&] { return exits.count(id) != 0; }));
  CHECK_EQ(std::string("close"), exits[id]["reason"].as_string());
  CHECK(!call("in", R"({"id":)" + std::to_string(id) + R"(,"data":"x"})")["ok"].as_bool());  // 닫힌 id
  // 입력이 없으면 (terminal_idle_s = 1) 닫힌다
  context.parameters().set("resource_monitor", "terminal_idle_s", srf_engine::ParamValue{1.0});
  const int idle = static_cast<int>(call("open", "{}")["id"].as_int());
  CHECK(wait_for([&] { return exits.count(idle) != 0; }));
  CHECK_EQ(std::string("idle"), exits[idle]["reason"].as_string());
}
