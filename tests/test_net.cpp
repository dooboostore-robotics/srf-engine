#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <cstring>
#include <set>
#include <thread>

#include "srf/action.hpp"
#include "srf/context.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/msgs/rcl_interfaces.hpp"
#include "srf/net/topic_codec.hpp"
#include "srf/node.hpp"
#include "srf/parameter_rpc.hpp"
#include "srf/net/rpc.hpp"
#include "srf/qos.hpp"

#include "test_framework.hpp"

struct TestBattery {
  double voltage = 0.0;
  double percent = 0.0;
};
SRF_MESSAGE_NAME(TestBattery, "test_robot/Battery")

using namespace std::chrono_literals;

SRF_TEST(net_protocol_frame_roundtrip) {
  // 웹 게이트웨이와 브라우저가 같은 body 포맷을 쓴다.
  srf::net::Frame frame;
  frame.type = srf::net::kFrameTopic;
  frame.topic = "moveit_target";
  frame.kind = srf::net::Kind::String;
  frame.payload = {1, 2, 3, 4};

  const auto body = srf::net::encode_body(frame);
  CHECK_EQ(body.size(), 3U + frame.topic.size() + 1U + frame.payload.size());
  const auto decoded = srf::net::decode_body(body);
  CHECK(decoded.has_value());
  CHECK_EQ(frame.type, decoded->type);
  CHECK_EQ(frame.topic, decoded->topic);
  CHECK(frame.kind == decoded->kind);
  CHECK(frame.payload == decoded->payload);
  CHECK_EQ(frame.topic, srf::net::frame_topic(body).value());

  const auto encoded = srf::net::encode_frame(frame);
  CHECK_EQ(encoded.size(), body.size() + 4U);
  CHECK_EQ(static_cast<std::uint32_t>(body.size()),
           static_cast<std::uint32_t>(encoded[0]) |
               (static_cast<std::uint32_t>(encoded[1]) << 8) |
               (static_cast<std::uint32_t>(encoded[2]) << 16) |
               (static_cast<std::uint32_t>(encoded[3]) << 24));
}

SRF_TEST(net_message_codec_roundtrip) {
  srf::msgs::Path path;
  path.header = srf::msgs::Header{12.5, "map"};
  srf::msgs::PoseStamped pose;
  pose.header = path.header;
  pose.pose.position = {1.0, 2.0, 0.0};
  path.poses.push_back(pose);

  const auto* codec = srf::net::find_topic_type(std::type_index(typeid(srf::msgs::Path)));
  CHECK(codec != nullptr);
  CHECK(codec == srf::net::find_topic_type(srf::net::Kind::Path));
  srf::net::RpcWriter writer;
  codec->encode(writer, &path);
  CHECK(!writer.data.empty());
  const auto decoded = codec->decode(writer.data.data(), writer.data.size());
  CHECK(codec->decode(writer.data.data(), writer.data.size() - 1) == nullptr);  // 잘린 데이터는 거부
  CHECK(decoded != nullptr);
  const auto typed = std::static_pointer_cast<const srf::msgs::Path>(decoded);
  CHECK_EQ(1U, typed->poses.size());
  CHECK_NEAR(1.0, typed->poses[0].pose.position.x, 1e-9);
  CHECK_EQ(std::string("map"), typed->header.frame_id);
}

// depth(16UC1) 는 선 위에서만 zlib 으로 줄고, 받으면 원래 16UC1 그대로
SRF_TEST(net_depth_image_is_compressed_on_the_wire) {
  srf::msgs::Image depth;
  depth.width = 212;
  depth.height = 120;
  depth.encoding = "16UC1";
  depth.step = depth.width * 2;
  depth.data.resize(depth.step * depth.height);
  for (std::size_t i = 0; i < depth.data.size(); i += 2) depth.data[i] = static_cast<std::uint8_t>((i / 64) & 0xff);
  const auto* codec = srf::net::find_topic_type(std::type_index(typeid(srf::msgs::Image)));
  CHECK(codec != nullptr);
  srf::net::RpcWriter writer;
  codec->encode(writer, &depth);
  CHECK(writer.data.size() < depth.data.size() / 2);
  const auto decoded = std::static_pointer_cast<const srf::msgs::Image>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(decoded != nullptr);
  if (decoded != nullptr) {
    CHECK_EQ(std::string("16UC1"), decoded->encoding);
    CHECK(decoded->data == depth.data);
  }
}

namespace {

srf::Context::Options peer_server_options(const std::string& name) {
  srf::Context::Options options;
  options.network.name = name;
  options.network.host = "127.0.0.1";
  options.network.port = 0;
  return options;
}

srf::Context::Options peer_client_options(const std::string& name, std::uint16_t port) {
  srf::Context::Options options;
  options.network.name = name;
  options.network.servers = {"127.0.0.1:" + std::to_string(port)};
  return options;
}

}  // namespace

SRF_TEST(net_peer_roundtrip_topics_and_teleop) {
  srf::Context server_context(peer_server_options("robot"));

  // latched: 클라이언트가 나중에 붙어도 받아야 한다.
  server_context.topics().publish("robot_description", srf::msgs::String{"<robot name='net_test'/>"},
                                  srf::QOS_LATCHED);
  srf::msgs::OccupancyGrid map;
  map.header = srf::msgs::Header{0.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 2;
  map.info.height = 2;
  map.info.origin.orientation.w = 1.0;
  map.data = {0, 100, -1, 50};
  server_context.topics().publish("map", map, srf::QOS_LATCHED);

  srf::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::atomic<bool> got_description{false};
  std::atomic<bool> got_map{false};
  std::atomic<bool> got_scan{false};
  std::mutex mutex;
  std::condition_variable cv;
  client_context.topics().subscribe<srf::msgs::String>(
      "robot_description",
      [&](const srf::msgs::String& message) {
        if (message.data.find("net_test") != std::string::npos) {
          got_description.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_LATCHED);
  client_context.topics().subscribe<srf::msgs::OccupancyGrid>(
      "map",
      [&](const srf::msgs::OccupancyGrid& message) {
        if (message.info.width == 2 && message.data.size() == 4 && message.data[1] == 100) {
          got_map.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_LATCHED);
  client_context.topics().subscribe<srf::msgs::LaserScan>(
      "scan",
      [&](const srf::msgs::LaserScan& message) {
        if (message.ranges.size() == 3) {
          got_scan.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_SENSOR_DATA);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got_description.load() && got_map.load(); }));

  srf::msgs::LaserScan scan;
  scan.header = srf::msgs::Header{1.0, "base_scan"};
  scan.ranges = {1.0F, 2.0F, 3.0F};
  for (int i = 0; i < 20 && !got_scan.load(); ++i) {
    server_context.topics().publish("scan", scan, srf::QOS_SENSOR_DATA);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got_scan.load());

  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_teleop_receive_remap) {
  // 로봇은 원격 cmd_vel을 cmd_vel_teleop으로 받는다 (srf-default-ws/engine/main.cpp와 같은 설정).
  auto server_options = peer_server_options("robot");
  server_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  srf::Context server_context(server_options);
  srf::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));

  std::atomic<bool> got_command{false};
  std::atomic<double> command_linear{0.0};
  std::mutex mutex;
  std::condition_variable cv;
  server_context.topics().subscribe<srf::msgs::Twist>(
      "cmd_vel_teleop",
      [&](const srf::msgs::Twist& twist) {
        command_linear.store(twist.linear.x);
        got_command.store(true);
        cv.notify_all();
      },
      srf::QOS_COMMAND);
  std::unique_lock<std::mutex> lock(mutex);
  for (int i = 0; i < 40 && !got_command.load(); ++i) {
    client_context.topics().publish("cmd_vel", srf::msgs::Twist{{0.17, 0.0, 0.0}, {0.0, 0.0, -0.4}},
                                    srf::QOS_COMMAND);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got_command.load());
  CHECK_NEAR(0.17, command_linear.load(), 1e-9);
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_large_latched_map_roundtrip) {
  srf::Context server_context(peer_server_options("robot"));
  srf::msgs::OccupancyGrid map;
  map.header = srf::msgs::Header{2.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 163;
  map.info.height = 262;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(163U * 262U, static_cast<std::int8_t>(-1));
  map.data[0] = 100;
  map.data[163U * 262U - 1] = 50;
  server_context.topics().publish("map", map, srf::QOS_LATCHED);

  srf::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::atomic<bool> got_map{false};
  std::mutex mutex;
  std::condition_variable cv;
  client_context.topics().subscribe<srf::msgs::OccupancyGrid>(
      "map",
      [&](const srf::msgs::OccupancyGrid& message) {
        if (message.info.width == 163 && message.data.size() == 163U * 262U && message.data.back() == 50) {
          got_map.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_LATCHED);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got_map.load(); }));
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_tf_static_keeps_every_broadcaster) {
  // tf_static은 발행자마다 메시지가 따로다. 발행자 QoS(depth)가 그대로 전달되어
  // 늦게 붙은 피어도 모든 고정 변환을 받아야 한다 (이름 추측으로 depth 1이 되면 하나만 남는다).
  srf::Context server_context(peer_server_options("robot"));
  const auto stamped = [](const std::string& parent, const std::string& child) {
    return srf::msgs::TFMessage{{srf::msgs::TransformStamped{
        srf::msgs::Header{0.0, parent}, child, srf::msgs::Transform{{0.1, 0.0, 0.0}, srf::msgs::Quaternion{}}}}};
  };
  server_context.topics().publish("tf_static", stamped("base_link", "base_scan"), srf::QOS_TF_STATIC);
  server_context.topics().publish("tf_static", stamped("base_link", "imu_link"), srf::QOS_TF_STATIC);
  server_context.topics().publish("tf_static", stamped("base_link", "camera_link"), srf::QOS_TF_STATIC);

  srf::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::mutex mutex;
  std::condition_variable cv;
  std::set<std::string> children;
  client_context.topics().subscribe<srf::msgs::TFMessage>(
      "tf_static",
      [&](const srf::msgs::TFMessage& message) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& transform : message.transforms) {
          children.insert(transform.child_frame_id);
        }
        cv.notify_all();
      },
      srf::QOS_TF_STATIC);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return children.size() == 3; }));
  lock.unlock();

  // 원격에서 다시 발행된 tf_static도 depth를 유지해, 그 프로세스의 늦은 구독자도 셋 다 받는다.
  std::set<std::string> late_children;
  client_context.topics().subscribe<srf::msgs::TFMessage>(
      "tf_static",
      [&](const srf::msgs::TFMessage& message) {
        std::lock_guard<std::mutex> late_lock(mutex);
        for (const auto& transform : message.transforms) {
          late_children.insert(transform.child_frame_id);
        }
        cv.notify_all();
      },
      srf::QOS_TF_STATIC);
  lock.lock();
  CHECK(cv.wait_for(lock, 3s, [&] { return late_children.size() == 3; }));
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_local_only_and_host) {
  srf::Context local;
  CHECK(local.peer_network() == nullptr);

  srf::Context::Options host_options;
  host_options.network.host = "127.0.0.1";
  host_options.network.port = 0;  // 임시 포트
  srf::Context host(host_options);
  CHECK(host.peer_network() != nullptr);
  CHECK(host.peer_network()->port() != 0);
  CHECK(host.peer_network()->peer_endpoints().empty());
}

SRF_TEST(net_peer_topic_mesh_and_latched) {
  srf::Context::Options server_options;
  server_options.network.name = "peer_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);
  CHECK(server.peer_network() != nullptr);
  CHECK(server.peer_network()->port() != 0);

  srf::Context::Options client_options;
  client_options.network.name = "peer_client";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);
  CHECK(client.peer_network() != nullptr);

  std::atomic<bool> got{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<srf::msgs::String>(
      "chatter",
      [&](const srf::msgs::String& message) {
        if (message.data == "hello peer") {
          got.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_DEFAULT);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  // discover/subscribe가 오갈 시간을 준다.
  std::this_thread::sleep_for(200ms);
  for (int i = 0; i < 10 && !got.load(); ++i) {
    server.topics().publish("chatter", srf::msgs::String{"hello peer"}, srf::QOS_DEFAULT);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got.load());

  // latched: 구독 전에 발행된 값도 새 구독자에게 재전송되어야 한다.
  server.topics().publish("map_status", srf::msgs::String{"ready"}, srf::QOS_LATCHED);
  std::atomic<bool> latched{false};
  client.topics().subscribe<srf::msgs::String>(
      "map_status",
      [&](const srf::msgs::String& message) {
        if (message.data == "ready") {
          latched.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_LATCHED);
  CHECK(cv.wait_for(lock, 3s, [&] { return latched.load(); }));

  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_peer_replays_latched_published_before_connect) {
  // 로봇이 먼저 뜨고 Viz가 나중에 붙는 실제 순서. map/robot_description은 연결 전에
  // 한 번만 발행되므로, 새 peer가 구독할 때 latched 캐시에서 재전송되어야 한다.
  srf::Context::Options server_options;
  server_options.network.name = "late_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);
  server.topics().publish("map_status", srf::msgs::String{"ready-before"}, srf::QOS_LATCHED);

  srf::Context::Options client_options;
  client_options.network.name = "late_client";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);

  std::atomic<bool> got{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<srf::msgs::String>(
      "map_status",
      [&](const srf::msgs::String& message) {
        if (message.data == "ready-before") {
          got.store(true);
        }
        cv.notify_all();
      },
      srf::QOS_LATCHED);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got.load(); }));
  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_peer_receive_remap_cmd_vel) {
  srf::Context::Options robot_options;
  robot_options.network.name = "remap_robot";
  robot_options.network.host = "127.0.0.1";
  robot_options.network.port = 0;
  robot_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  srf::Context robot(robot_options);
  CHECK(robot.peer_network() != nullptr);

  srf::Context::Options viz_options;
  viz_options.network.name = "remap_viz";
  viz_options.network.add_server("127.0.0.1", robot.peer_network()->port());
  srf::Context viz(viz_options);
  CHECK(viz.peer_network() != nullptr);

  std::atomic<double> teleop_linear{0.0};
  std::mutex mutex;
  std::condition_variable cv;
  robot.topics().subscribe<srf::msgs::Twist>(
      "cmd_vel_teleop",
      [&](const srf::msgs::Twist& message) {
        teleop_linear.store(message.linear.x);
        cv.notify_all();
      },
      srf::QOS_COMMAND);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !viz.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(300ms);
  srf::msgs::Twist twist;
  twist.linear.x = 0.23;
  for (int i = 0; i < 20 && std::abs(teleop_linear.load() - 0.23) > 1e-9; ++i) {
    viz.topics().publish("cmd_vel", twist, srf::QOS_COMMAND);
    cv.wait_for(lock, 100ms);
  }
  CHECK_NEAR(0.23, teleop_linear.load(), 1e-9);

  lock.unlock();
  viz.shutdown();
  robot.shutdown();
}


namespace {

void register_test_action_codec() {
  auto encode_int = [](const std::any& value) {
    const int number = std::any_cast<int>(value);
    std::vector<std::uint8_t> bytes(4);
    std::memcpy(bytes.data(), &number, sizeof(number));
    return bytes;
  };
  auto decode_int = [](const std::uint8_t* data, std::size_t size) -> std::any {
    if (size != sizeof(int)) {
      return {};
    }
    int number = 0;
    std::memcpy(&number, data, sizeof(number));
    return std::any(number);
  };
  srf::net::ActionCodec codec;
  codec.name = "test_action";
  codec.encode_goal = encode_int;
  codec.decode_goal = decode_int;
  codec.encode_feedback = encode_int;
  codec.decode_feedback = decode_int;
  codec.encode_result = encode_int;
  codec.decode_result = decode_int;
  srf::net::register_action_codec(std::move(codec));
}

}  // namespace

SRF_TEST(net_rpc_service_and_parameter_services) {
  register_test_action_codec();

  srf::Context::Options server_options;
  server_options.network.name = "rpc_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);
  srf::Node server_node(server, "rpc_param_node");
  auto answer = server_node.declare_parameter<std::int64_t>("answer", 1);
  auto add_service = server_node.create_service<srf::msgs::SetBoolRequest,
                                                srf::msgs::SetBoolResponse>(
      "test/add", [](const srf::msgs::SetBoolRequest& request) {
        return srf::msgs::SetBoolResponse{request.data, request.data ? "yes" : "no"};
      });

  srf::Context::Options client_options;
  client_options.network.name = "rpc_client";
  client_options.network.rpc_timeout_sec = 0.4;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  const auto response = client.services().call<srf::msgs::SetBoolRequest,
                                               srf::msgs::SetBoolResponse>(
      "test/add", srf::msgs::SetBoolRequest{true});
  CHECK(response.success);
  CHECK_EQ(std::string("yes"), response.message);

  srf::msgs::rcl_interfaces::SetParametersRequest update;
  srf::msgs::rcl_interfaces::Parameter parameter;
  parameter.name = "answer";
  parameter.value.type = static_cast<std::uint8_t>(
      srf::msgs::rcl_interfaces::ParameterType::Integer);
  parameter.value.integer_value = 42;
  update.parameters.push_back(parameter);
  const auto set_response = client.services().call<
      srf::msgs::rcl_interfaces::SetParametersRequest,
      srf::msgs::rcl_interfaces::SetParametersResponse>(
      "rpc_param_node/set_parameters", update);
  CHECK_EQ(1U, set_response.results.size());
  CHECK(set_response.results[0].successful);
  CHECK_EQ(std::int64_t{42}, answer.value());

  srf::msgs::rcl_interfaces::GetParametersRequest query;
  query.names = {"answer"};
  const auto get_response = client.services().call<
      srf::msgs::rcl_interfaces::GetParametersRequest,
      srf::msgs::rcl_interfaces::GetParametersResponse>(
      "rpc_param_node/get_parameters", query);
  CHECK_EQ(1U, get_response.values.size());
  CHECK_EQ(std::int64_t{42}, get_response.values[0].integer_value);

  bool missing_failed = false;
  try {
    (void)client.services().call<srf::msgs::Empty, srf::msgs::Empty>(
        "missing_service", srf::msgs::Empty{});
  } catch (const std::exception&) {
    missing_failed = true;
  }
  CHECK(missing_failed);

  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_rpc_nav2_actions_roundtrip) {
  srf::Context::Options server_options;
  server_options.network.name = "nav2_action_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);

  using NavigateServer = srf::ActionServer<srf::msgs::nav2::NavigateToPoseGoal,
                                             srf::msgs::nav2::NavigateToPoseFeedback,
                                             srf::msgs::nav2::NavigateToPoseResult>;
  NavigateServer navigate_server(
      server, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION,
      [](srf::ServerGoalHandle<srf::msgs::nav2::NavigateToPoseGoal,
                                srf::msgs::nav2::NavigateToPoseFeedback>& handle) {
        srf::msgs::nav2::NavigateToPoseFeedback feedback;
        feedback.current_pose = handle.goal().pose;
        feedback.distance_remaining = 1.5;
        handle.publish_feedback(feedback);
        srf::msgs::nav2::NavigateToPoseResult result;
        result.error_code = srf::msgs::nav2::NavigateToPoseResult::NONE;
        return result;
      });
  using ThroughServer = srf::ActionServer<srf::msgs::nav2::NavigateThroughPosesGoal,
                                            srf::msgs::nav2::NavigateThroughPosesFeedback,
                                            srf::msgs::nav2::NavigateThroughPosesResult>;
  ThroughServer through_server(
      server, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION,
      [](srf::ServerGoalHandle<srf::msgs::nav2::NavigateThroughPosesGoal,
                                srf::msgs::nav2::NavigateThroughPosesFeedback>& handle) {
        srf::msgs::nav2::NavigateThroughPosesFeedback feedback;
        feedback.current_waypoint = static_cast<std::uint32_t>(handle.goal().poses.size() - 1);
        handle.publish_feedback(feedback);
        srf::msgs::nav2::NavigateThroughPosesResult result;
        result.error_code = srf::msgs::nav2::NavigateThroughPosesResult::NONE;
        return result;
      });

  srf::Context::Options client_options;
  client_options.network.name = "nav2_action_client";
  client_options.network.rpc_timeout_sec = 1.0;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);
  srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal,
                      srf::msgs::nav2::NavigateToPoseFeedback,
                      srf::msgs::nav2::NavigateToPoseResult>
      navigate_client(client, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION);
  srf::ActionClient<srf::msgs::nav2::NavigateThroughPosesGoal,
                      srf::msgs::nav2::NavigateThroughPosesFeedback,
                      srf::msgs::nav2::NavigateThroughPosesResult>
      through_client(client, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION);

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header = srf::msgs::Header{1.0, "map"};
  goal.pose.pose.position = {1.0, 2.0, 0.0};
  std::atomic<double> feedback_distance{0.0};
  auto navigate = navigate_client.send_goal(goal, [&](const srf::msgs::nav2::NavigateToPoseFeedback& feedback) {
    feedback_distance.store(feedback.distance_remaining);
    cv.notify_all();
  });
  const auto navigate_result = navigate->result(3.0);
  CHECK(navigate_result.status == srf::GoalStatus::Succeeded);
  CHECK_EQ(1.5, feedback_distance.load());

  srf::msgs::nav2::NavigateThroughPosesGoal through_goal;
  through_goal.poses.push_back(goal.pose);
  srf::msgs::PoseStamped second;
  second.header = goal.pose.header;
  second.pose.position = {3.0, 4.0, 0.0};
  through_goal.poses.push_back(second);
  std::atomic<int> current_waypoint{-1};
  auto through = through_client.send_goal(
      through_goal, [&](const srf::msgs::nav2::NavigateThroughPosesFeedback& feedback) {
        current_waypoint.store(static_cast<int>(feedback.current_waypoint));
        cv.notify_all();
      });
  const auto through_result = through->result(3.0);
  CHECK(through_result.status == srf::GoalStatus::Succeeded);
  CHECK_EQ(1, current_waypoint.load());

  lock.unlock();
  navigate_client.shutdown();
  through_client.shutdown();
  navigate_server.shutdown();
  through_server.shutdown();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_rpc_action_roundtrip) {
  register_test_action_codec();

  srf::Context::Options server_options;
  server_options.network.name = "action_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);
  srf::ActionServer<int, int, int> action_server(
      server, "test_action", [](srf::ServerGoalHandle<int, int>& handle) {
        handle.publish_feedback(handle.goal() * 2);
        return handle.goal() + 1;
      });

  srf::Context::Options client_options;
  client_options.network.name = "action_client";
  client_options.network.rpc_timeout_sec = 1.0;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);
  std::atomic<int> feedback{0};
  srf::ActionClient<int, int, int> action_client(client, "test_action");

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  auto handle = action_client.send_goal(7, [&](const int& value) {
    feedback.store(value);
    cv.notify_all();
  });
  const auto result = handle->result(3.0);
  CHECK(result.status == srf::GoalStatus::Succeeded);
  CHECK(result.result.has_value());
  CHECK_EQ(8, std::any_cast<int>(result.result));
  CHECK_EQ(14, feedback.load());

  lock.unlock();
  action_client.shutdown();
  action_server.shutdown();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_user_topic_type_registration_and_peer_delivery) {
  srf::net::register_topic_type<TestBattery>(
      64, [](srf::net::RpcWriter& w, const TestBattery& m) { w.f64(m.voltage); w.f64(m.percent); },
      [](srf::net::RpcReader& r, TestBattery& m) {
        m.voltage = r.f64();
        m.percent = r.f64();
        return true;
      },
      [](std::string& out, const TestBattery& m) { out += "{\"voltage\":" + std::to_string(m.voltage) + "}"; });
  const auto* codec = srf::net::find_topic_type("test_robot/Battery");
  CHECK(codec != nullptr);
  CHECK(codec == srf::net::find_topic_type(static_cast<srf::net::Kind>(64)));
  CHECK(codec->to_json != nullptr);
  // 같은 kind를 다른 타입이 쓰면 거부한다. 같은 등록을 반복하는 것은 괜찮다.
  CHECK_THROWS_AS(srf::net::register_topic_type<srf::msgs::Pose2D>(
                      64, [](srf::net::RpcWriter&, const srf::msgs::Pose2D&) {},
                      [](srf::net::RpcReader&, srf::msgs::Pose2D&) { return true; }),
                  std::invalid_argument);

  srf::Context server(peer_server_options("robot"));
  srf::Context client(peer_client_options("viz", server.peer_network()->port()));
  std::atomic<double> voltage{0.0};
  std::atomic<bool> got_param{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<TestBattery>("battery", [&](const TestBattery& m) {
    voltage = m.voltage;
    cv.notify_all();
  }, srf::QOS_KEEP_ALL);
  client.topics().subscribe<srf::ParameterEvent>("parameter_events", [&](const srf::ParameterEvent& e) {
    if (e.name == "speed") {
      got_param = true;
      cv.notify_all();
    }
  }, srf::QOS_KEEP_ALL);
  std::unique_lock<std::mutex> lock(mutex);
  for (int i = 0; i < 40 && (voltage.load() == 0.0 || !got_param.load()); ++i) {
    server.topics().publish("battery", TestBattery{12.3, 80.0});
    server.topics().publish("parameter_events", srf::ParameterEvent{"robot", "speed", false, 0.1, 0.2});
    cv.wait_for(lock, 50ms);
  }
  CHECK_NEAR(12.3, voltage.load(), 1e-9);  // 사용자 타입이 프로세스 사이로 간다
  CHECK(got_param.load());                  // 파라미터 이벤트도 (내장 코덱)
  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_topic_type_json) {
  const auto* codec = srf::net::find_topic_type("nav_msgs/Odometry");
  CHECK(codec != nullptr && codec->to_json != nullptr);
  srf::msgs::Odometry odom;
  odom.header = {1.5, "odom"};
  odom.pose.pose.position.x = 2.0;
  std::string json;
  codec->to_json(json, &odom);
  CHECK(json.find("\"frame_id\":\"odom\"") != std::string::npos);
  CHECK(json.find("\"x\":2") != std::string::npos);
}

namespace {

// 토큰을 건 두 Context가 연결되고 String이 전달되는지 (timeout 안에).
// 받으면 바로 끝난다. 받아야 하는 경우는 넉넉히 기다리고(부하가 있어도 연결·핸드셰이크·구독이 끝나게),
// 거절돼야 하는 경우는 짧게 본다 (오래 기다려도 받을 수 없으므로 결과가 같다).
bool token_pair_delivers(const std::string& server_token, const std::string& client_token, double seconds) {
  auto server_options = peer_server_options("secure_robot");
  server_options.network.token = server_token;
  srf::Context server(server_options);
  auto client_options = peer_client_options("secure_viz", server.peer_network()->port());
  client_options.network.token = client_token;
  srf::Context client(client_options);
  std::atomic<bool> got{false};
  client.topics().subscribe<srf::msgs::String>("secret", [&](const srf::msgs::String&) { got = true; }, srf::QOS_KEEP_ALL);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (!got.load() && std::chrono::steady_clock::now() < deadline) {
    server.topics().publish("secret", srf::msgs::String{"x"});
    std::this_thread::sleep_for(50ms);
  }
  const bool connected = !client.peer_network()->peer_endpoints().empty();
  client.shutdown();
  server.shutdown();
  return got.load() && connected;
}

}  // namespace

SRF_TEST(net_peer_token_auth_is_optional_and_enforced) {
  CHECK(token_pair_delivers("", "", 5.0));              // 기본: 인증 없음
  CHECK(token_pair_delivers("s3cret", "s3cret", 5.0));  // 같은 토큰
  CHECK(!token_pair_delivers("s3cret", "wrong", 1.0));  // 다른 토큰 → 거절
  CHECK(!token_pair_delivers("s3cret", "", 1.0));       // 한쪽만 토큰 → 거절
  CHECK(!token_pair_delivers("", "s3cret", 1.0));
}

SRF_TEST(net_peer_rejects_peer_without_hello) {
  // 예전 빌드처럼 hello 없이 바로 데이터를 보내면 연결을 끊는다 (조용히 잘못 해석하지 않는다).
  srf::Context server(peer_server_options("versioned_robot"));
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(server.peer_network()->port());
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
  auto frame = std::make_shared<srf::net::Frame>();
  frame->type = srf::net::kFramePeerControl;
  frame->topic = "__discover";
  CHECK(srf::net::write_frames(fd, {frame}));
  // 서버가 끊으면 recv가 0(EOF) 또는 오류를 돌려준다. 그 전에 서버의 hello가 먼저 올 수 있으니 끝까지 읽는다.
  timeval timeout{2, 0};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  char buffer[512];
  ssize_t received = 1;
  while (received > 0) {
    received = ::recv(fd, buffer, sizeof(buffer), 0);
  }
  CHECK(received == 0 || (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK));
  ::close(fd);
  server.shutdown();
}

SRF_TEST(net_peer_large_frames_are_fragmented_and_reassembled) {
  // 조각을 켜면(fragment_threshold) 128 KiB를 넘는 프레임은 64 KiB 조각으로 나가고 받는 쪽에서 원래대로 합쳐진다.
  auto server_options = peer_server_options("frag_robot");
  server_options.network.fragment_threshold = 128 * 1024;
  srf::Context server(server_options);
  auto client_options = peer_client_options("frag_viz", server.peer_network()->port());
  client_options.network.fragment_threshold = 128 * 1024;
  srf::Context client(client_options);
  std::atomic<bool> intact{false};
  std::atomic<int> commands{0};
  client.topics().subscribe<srf::msgs::Image>("camera", [&](const srf::msgs::Image& image) {
    bool ok = image.data.size() == 1536 * 1024;
    for (std::size_t i = 0; ok && i < image.data.size(); i += 4093) {
      ok = image.data[i] == static_cast<std::uint8_t>(i * 31);
    }
    intact = ok;
  }, srf::QOS_KEEP_ALL);
  client.topics().subscribe<srf::msgs::Twist>("cmd_vel", [&](const srf::msgs::Twist&) { ++commands; }, srf::QOS_KEEP_ALL);
  srf::msgs::Image image;
  image.data.resize(1536 * 1024);
  for (std::size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<std::uint8_t>(i * 31);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);  // 받으면 바로 끝
  while ((!intact.load() || commands.load() == 0) && std::chrono::steady_clock::now() < deadline) {
    server.topics().publish("camera", image, srf::QOS_KEEP_ALL);
    server.topics().publish("cmd_vel", srf::msgs::Twist{}, srf::QOS_KEEP_ALL);  // 큰 프레임 사이에 끼어든다
    std::this_thread::sleep_for(50ms);
  }
  CHECK(intact.load());
  CHECK(commands.load() > 0);
  client.shutdown();
  server.shutdown();
}

// 사슬(A–B–C)은 중계로 끝까지 가고, 고리(A–B–C–A)에서도 한 번 발행은 각 프로세스에 한 번씩만 (계속 돌지 않는다)
SRF_TEST(net_peer_relay_chain_and_ring_deliver_once) {
  const auto listen = [](const std::string& name) {
    srf::Context::Options options;
    options.network.name = name;
    options.network.host = "127.0.0.1";
    options.network.port = 0;
    options.network.announce = false;
    return options;
  };
  for (const bool ring : {false, true}) {
    srf::Context a(listen("a"));
    auto b_options = listen("b");
    b_options.network.servers = {"127.0.0.1:" + std::to_string(a.peer_network()->port())};
    srf::Context b(b_options);
    auto c_options = listen("c");
    c_options.network.servers = {"127.0.0.1:" + std::to_string(b.peer_network()->port())};
    if (ring) c_options.network.servers.push_back("127.0.0.1:" + std::to_string(a.peer_network()->port()));
    srf::Context c(c_options);
    std::atomic<int> got_a{0}, got_b{0}, got_c{0};
    a.topics().subscribe<srf::msgs::String>("chatter", [&](const srf::msgs::String&) { ++got_a; }, srf::QOS_KEEP_ALL);
    b.topics().subscribe<srf::msgs::String>("chatter", [&](const srf::msgs::String&) { ++got_b; }, srf::QOS_KEEP_ALL);
    c.topics().subscribe<srf::msgs::String>("chatter", [&](const srf::msgs::String&) { ++got_c; }, srf::QOS_KEEP_ALL);
    std::this_thread::sleep_for(1500ms);  // 연결·구독 목록이 오가게
    const auto duplicates = [&] {
      return a.peer_network()->duplicates_dropped() + b.peer_network()->duplicates_dropped() +
             c.peer_network()->duplicates_dropped();
    };
    for (int i = 0; i < 3; ++i) a.topics().publish("chatter", srf::msgs::String{"m" + std::to_string(i)}, srf::QOS_KEEP_ALL);
    // 느린 기계(TSAN)에서도 중계가 끝날 때까지 기다린다 (고정 대기 → 간헐 실패)
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while ((got_a.load() < 3 || got_b.load() < 3 || got_c.load() < 3 || (ring && duplicates() == 0)) &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(50ms);
    }
    const auto settled = duplicates();
    std::this_thread::sleep_for(500ms);
    std::fprintf(stderr, "%s: a=%d b=%d c=%d duplicates=%llu\n", ring ? "ring" : "chain", got_a.load(), got_b.load(),
                 got_c.load(), static_cast<unsigned long long>(duplicates()));
    CHECK_EQ(3, got_a.load());  // 자기 발행 3 (되돌아온 것 없음)
    CHECK_EQ(3, got_b.load());
    CHECK_EQ(3, got_c.load());
    CHECK_EQ(settled, duplicates());  // 더 늘지 않는다 = 돌고 있지 않다
    if (ring) {
      CHECK(settled > 0);  // 다른 길로 온 사본을 버렸다
    } else {
      CHECK_EQ(std::uint64_t{0}, settled);
    }
    c.shutdown();
    b.shutdown();
    a.shutdown();
  }
}
