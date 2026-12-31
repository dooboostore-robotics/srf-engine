#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <memory>
#include <functional>
#include <mutex>
#include <string>
#include <cstring>
#include <set>
#include <thread>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/msgs/srf_msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include <optional>
#include "srf_engine/node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/json.hpp"
#include <algorithm>
#include <future>

#include "srf_engine/net/clock_filter.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"
#include "test_link.hpp"

struct TestBattery {
  double voltage = 0.0;
  double percent = 0.0;
};
SRF_MESSAGE_NAME(TestBattery, "test_robot/Battery")

using namespace std::chrono_literals;

SRF_TEST(net_protocol_frame_roundtrip) {
  // 웹 게이트웨이와 브라우저가 같은 body 포맷을 쓴다.
  srf_engine::net::Frame frame;
  frame.type = srf_engine::net::kFrameTopic;
  frame.topic = "moveit_target";
  frame.kind = srf_engine::net::Kind::String;
  frame.payload = {1, 2, 3, 4};

  const auto body = srf_engine::net::encode_body(frame);
  CHECK_EQ(body.size(), 3U + frame.topic.size() + 1U + frame.payload.size());
  const auto decoded = srf_engine::net::decode_body(body);
  CHECK(decoded.has_value());
  CHECK_EQ(frame.type, decoded->type);
  CHECK_EQ(frame.topic, decoded->topic);
  CHECK(frame.kind == decoded->kind);
  CHECK(frame.payload == decoded->payload);
  CHECK_EQ(frame.topic, srf_engine::net::frame_topic(body).value());

  const auto encoded = srf_engine::net::encode_frame(frame);
  CHECK_EQ(encoded.size(), body.size() + 4U);
  CHECK_EQ(static_cast<std::uint32_t>(body.size()),
           static_cast<std::uint32_t>(encoded[0]) |
               (static_cast<std::uint32_t>(encoded[1]) << 8) |
               (static_cast<std::uint32_t>(encoded[2]) << 16) |
               (static_cast<std::uint32_t>(encoded[3]) << 24));
}

SRF_TEST(net_message_codec_roundtrip) {
  srf_engine::msgs::Path path;
  path.header = srf_engine::msgs::Header{12.5, "map"};
  srf_engine::msgs::PoseStamped pose;
  pose.header = path.header;
  pose.pose.position = {1.0, 2.0, 0.0};
  path.poses.push_back(pose);

  const auto* codec = srf_engine::net::find_topic_type(std::type_index(typeid(srf_engine::msgs::Path)));
  CHECK(codec != nullptr);
  CHECK(codec == srf_engine::net::find_topic_type(srf_engine::net::Kind::Path));
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &path);
  CHECK(!writer.data.empty());
  const auto decoded = codec->decode(writer.data.data(), writer.data.size());
  CHECK(codec->decode(writer.data.data(), writer.data.size() - 1) == nullptr);  // 잘린 데이터는 거부
  CHECK(decoded != nullptr);
  const auto typed = std::static_pointer_cast<const srf_engine::msgs::Path>(decoded);
  CHECK_EQ(1U, typed->poses.size());
  CHECK_NEAR(1.0, typed->poses[0].pose.position.x, 1e-9);
  CHECK_EQ(std::string("map"), typed->header.frame_id);
}

// 64 KiB 넘는 문자열 (큰 URDF) 도 잘리지 않고, 짧은 문자열의 선 위 모양은 그대로 (u16 길이)
SRF_TEST(net_long_string_is_not_truncated) {
  const auto* codec = srf_engine::net::find_topic_type(std::type_index(typeid(srf_engine::msgs::String)));
  CHECK(codec != nullptr);
  for (const std::size_t size : {std::size_t{3}, std::size_t{65534}, std::size_t{65535}, std::size_t{200000}}) {
    const srf_engine::msgs::String text{std::string(size, 'x') + "end"};
    srf_engine::net::RpcWriter writer;
    codec->encode(writer, &text);
    const auto decoded = codec->decode(writer.data.data(), writer.data.size());
    CHECK(decoded != nullptr);
    if (decoded != nullptr) {
      CHECK(std::static_pointer_cast<const srf_engine::msgs::String>(decoded)->data == text.data);
    }
    CHECK(codec->decode(writer.data.data(), writer.data.size() - 1) == nullptr);
  }
  srf_engine::net::RpcWriter small;
  small.str("abc");
  CHECK_EQ(5U, small.data.size());
  CHECK_EQ(3, static_cast<int>(small.data[0]));
}

// 브라우저 · bag 으로 가는 depth(16UC1) 는 zlib 으로 줄고, 받으면 원래 16UC1 그대로
SRF_TEST(net_depth_image_is_compressed_on_the_wire) {
  srf_engine::msgs::Image depth;
  depth.width = 212;
  depth.height = 120;
  depth.encoding = "16UC1";
  depth.step = depth.width * 2;
  depth.data.resize(depth.step * depth.height);
  for (std::size_t i = 0; i < depth.data.size(); i += 2) depth.data[i] = static_cast<std::uint8_t>((i / 64) & 0xff);
  const auto* codec = srf_engine::net::find_topic_type(std::type_index(typeid(srf_engine::msgs::Image)));
  CHECK(codec != nullptr);
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &depth);
  CHECK(writer.data.size() < depth.data.size() / 2);
  const auto decoded = std::static_pointer_cast<const srf_engine::msgs::Image>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(decoded != nullptr);
  if (decoded != nullptr) {
    CHECK_EQ(std::string("16UC1"), decoded->encoding);
    CHECK(decoded->data == depth.data);
  }
}

// Publisher::get_subscription_count: 이 App 의 구독과 다른 App 의 구독을 센다 — 0 이면 비싼 계산 (메시) 을 건너뛴다
SRF_TEST(net_publisher_counts_subscriptions_of_other_apps) {
  srf_engine::Context::Options robot_options;
  robot_options.network.security = false;
  robot_options.network.name = "count_robot", robot_options.network.host = "127.0.0.1", robot_options.network.port = 0;
  srf_engine::Context robot(robot_options);
  const auto publisher = robot.topics().create_publisher<srf_engine::msgs::String>("mesh");
  CHECK_EQ(std::size_t{0}, publisher.get_subscription_count());
  {
    auto local = robot.topics().subscribe<srf_engine::msgs::String>("mesh", [](const srf_engine::msgs::String&) {});
    CHECK_EQ(std::size_t{1}, publisher.get_subscription_count());
    local.cancel();
    CHECK_EQ(std::size_t{0}, publisher.get_subscription_count());
  }
  srf_engine::Context::Options viz_options;
  viz_options.network.security = false;
  viz_options.network.name = "count_viz", viz_options.network.add_server("127.0.0.1", robot.peer_network()->port());
  srf_engine::Context viz(viz_options);
  const auto settles = [&](std::size_t count) {
    for (int i = 0; i < 300 && publisher.get_subscription_count() != count; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return publisher.get_subscription_count() == count;
  };
  {
    auto remote = viz.topics().subscribe<srf_engine::msgs::String>("mesh", [](const srf_engine::msgs::String&) {});
    CHECK(settles(1));
    remote.cancel();
  }
  CHECK(settles(0));
  viz.shutdown();
  robot.shutdown();
  CHECK_EQ(std::size_t{0}, publisher.get_subscription_count());
}

// PointCloud2 는 필드 · 점 바이트 · 플래그가 그대로 오간다
SRF_TEST(net_point_cloud_roundtrip) {
  srf_engine::msgs::PointCloud2 cloud;
  cloud.header = {1.5, "camera_depth_optical_frame"};
  cloud.width = 3;
  cloud.point_step = 16;
  cloud.row_step = 48;
  cloud.is_dense = true;
  for (const char* name : {"x", "y", "z", "rgb"}) {
    cloud.fields.push_back({name, static_cast<std::uint32_t>(cloud.fields.size() * 4), srf_engine::msgs::PointField::FLOAT32, 1});
  }
  cloud.data.resize(48);
  for (std::size_t i = 0; i < cloud.data.size(); ++i) cloud.data[i] = static_cast<std::uint8_t>(i * 7);
  const auto* codec = srf_engine::net::find_topic_type(std::type_index(typeid(srf_engine::msgs::PointCloud2)));
  CHECK(codec != nullptr);
  if (codec == nullptr) return;
  CHECK(codec->kind == srf_engine::net::Kind::PointCloud);
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &cloud);
  const auto decoded = std::static_pointer_cast<const srf_engine::msgs::PointCloud2>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(decoded != nullptr);
  if (decoded == nullptr) return;
  CHECK_EQ(std::string("camera_depth_optical_frame"), decoded->header.frame_id);
  CHECK_EQ(3u, decoded->width);
  CHECK_EQ(16u, decoded->point_step);
  CHECK(decoded->is_dense);
  CHECK_EQ(std::size_t{4}, decoded->fields.size());
  CHECK_EQ(std::string("rgb"), decoded->fields[3].name);
  CHECK_EQ(12u, decoded->fields[3].offset);
  CHECK(decoded->data == cloud.data);
}

// CameraInfo: 필드가 그대로 오가고, 잘린 것 · 왜곡 계수가 터무니없이 많은 것은 버린다
SRF_TEST(net_camera_info_roundtrip) {
  using srf_engine::msgs::CameraInfo;
  CameraInfo info;
  info.header = {3.25, "camera_color_optical_frame"};
  info.height = 480, info.width = 848, info.distortion_model = "plumb_bob", info.d = {0.1, -0.2, 0.001, 0.002, 0.05};
  info.k = {605.1, 0, 424.5, 0, 605.2, 240.5, 0, 0, 1}, info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1}, info.p[0] = 605.1, info.p[10] = 1.0;
  info.binning_x = 2, info.roi.width = 7, info.roi.do_rectify = true;
  const auto* codec = srf_engine::net::find_topic_type(std::string("sensor_msgs/CameraInfo"));
  CHECK(codec != nullptr);
  if (codec == nullptr) return;
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &info);
  const auto got = std::static_pointer_cast<const CameraInfo>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(got != nullptr);
  if (got == nullptr) return;
  CHECK(got->header.frame_id == info.header.frame_id && got->height == 480 && got->width == 848 && got->distortion_model == "plumb_bob");
  CHECK(got->d == info.d && got->k == info.k && got->r == info.r && got->p == info.p);
  CHECK(got->binning_x == 2 && got->roi.width == 7 && got->roi.do_rectify);
  CHECK(codec->decode(writer.data.data(), writer.data.size() - 1) == nullptr);
  info.d.resize(1000);
  srf_engine::net::RpcWriter many;
  codec->encode(many, &info);
  CHECK(codec->decode(many.data.data(), many.data.size()) == nullptr);
  std::string text;
  codec->to_json(text, got.get());
  const auto json = srf_engine::Json::parse(text);
  CHECK(json && (*json)["k"].as_array().size() == 9 && (*json)["roi"]["do_rectify"].as_bool());
}

namespace {
// 오간 것을 돌려준다. 어디서 잘려도 버리는지도 본다
template <class T>
std::shared_ptr<const T> through_codec(const T& message, srf_engine::net::Kind kind, srf_engine::Json& json) {
  const auto* codec = srf_engine::net::find_topic_type(srf_engine::msgs::message_type_name<T>());
  CHECK(codec != nullptr && codec->kind == kind);
  if (codec == nullptr) return nullptr;
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &message);
  for (std::size_t size = 0; size < writer.data.size(); ++size) CHECK(codec->decode(writer.data.data(), size) == nullptr);
  auto got = std::static_pointer_cast<const T>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(got != nullptr);
  std::string text;
  if (got) codec->to_json(text, got.get());
  const auto parsed = srf_engine::Json::parse(text);
  CHECK(parsed.has_value());
  if (parsed) json = *parsed;
  return got;
}
}  // namespace

SRF_TEST(net_joy_roundtrip) {
  using namespace srf_engine;
  Json json;
  const auto joy = through_codec(msgs::Joy{{12.5, "phone"}, {-1.0F, 0.25F}, {0, 1, -7}}, net::Kind::Joy, json);
  CHECK(joy && joy->header.stamp == 12.5 && joy->header.frame_id == "phone");
  CHECK(joy && joy->axes == std::vector<float>({-1.0F, 0.25F}) && joy->buttons == std::vector<std::int32_t>({0, 1, -7}));
  CHECK_EQ(0.25, json["axes"].as_array().at(1).as_double());
  CHECK_EQ(-7, static_cast<int>(json["buttons"].as_array().at(2).as_int()));

  const auto feedback = through_codec(msgs::JoyFeedback{msgs::JoyFeedback::TYPE_RUMBLE, 2, 0.5F}, net::Kind::JoyFeedback, json);
  CHECK(feedback && feedback->type == 1 && feedback->id == 2 && feedback->intensity == 0.5F);
  CHECK_EQ(0.5, json["intensity"].as_double());
}

SRF_TEST(net_battery_state_roundtrip) {
  using namespace srf_engine;
  msgs::BatteryState battery;
  battery.header = {12.5, "phone"};
  battery.percentage = 0.75F;
  battery.power_supply_status = msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
  battery.present = true;
  battery.cell_voltage = {3.5F, 3.75F};
  battery.serial_number = "a1";
  Json json;
  const auto got = through_codec(battery, net::Kind::BatteryState, json);
  CHECK(got && got->percentage == 0.75F && std::isnan(got->voltage) && got->power_supply_status == 1 && got->present);
  CHECK(got && got->cell_voltage == battery.cell_voltage && got->cell_temperature.empty() && got->serial_number == "a1");
  CHECK(json["voltage"].is_null() && json["percentage"].as_double() == 0.75);
}

SRF_TEST(net_audio_roundtrip) {
  using namespace srf_engine;
  msgs::srf_msgs::Audio audio;
  audio.header = {12.5, "phone"};
  audio.sample_rate = 16000;
  audio.data = {1, 2, 3, 255};
  Json json;
  const auto got = through_codec(audio, net::Kind::Audio, json);
  CHECK(got && got->channels == 1 && got->sample_rate == 16000 && got->sample_format == "S16LE" && got->data == audio.data);
  CHECK_EQ(std::string("<4 bytes>"), json["data"].as_string());
}

// NavSatFix: 음수 상태 · 비트 · 공분산이 그대로 오가고, 모르는 고도 (NaN) 는 NaN 으로 남고 JSON 에서는 null
SRF_TEST(net_nav_sat_fix_roundtrip) {
  using srf_engine::msgs::NavSatFix;
  using srf_engine::msgs::NavSatStatus;
  CHECK_EQ(-2, static_cast<int>(NavSatFix{}.status.status));  // ROS 2 의 기본값 STATUS_UNKNOWN
  NavSatFix fix;
  fix.header = {12.5, "gps"};
  fix.status.status = NavSatStatus::STATUS_NO_FIX;
  fix.status.service = NavSatStatus::SERVICE_GPS | NavSatStatus::SERVICE_GALILEO;
  fix.latitude = 37.566535123456;
  fix.longitude = -126.97796919;
  fix.altitude = std::numeric_limits<double>::quiet_NaN();
  for (std::size_t i = 0; i < 9; ++i) fix.position_covariance[i] = 0.5 + static_cast<double>(i);
  fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  const auto* codec = srf_engine::net::find_topic_type(std::string("sensor_msgs/NavSatFix"));
  CHECK(codec != nullptr);
  if (codec == nullptr) return;
  CHECK(codec->kind == srf_engine::net::Kind::NavSatFix);
  srf_engine::net::RpcWriter writer;
  codec->encode(writer, &fix);
  const auto got = std::static_pointer_cast<const NavSatFix>(codec->decode(writer.data.data(), writer.data.size()));
  CHECK(got != nullptr);
  if (got == nullptr) return;
  CHECK_EQ(std::string("gps"), got->header.frame_id);
  CHECK_EQ(-1, static_cast<int>(got->status.status));
  CHECK_EQ(9, static_cast<int>(got->status.service));
  CHECK(got->latitude == fix.latitude && got->longitude == fix.longitude);
  CHECK(std::isnan(got->altitude));
  CHECK(got->position_covariance == fix.position_covariance);
  CHECK_EQ(2, static_cast<int>(got->position_covariance_type));
  CHECK(codec->decode(writer.data.data(), writer.data.size() - 1) == nullptr);  // 잘린 것은 버린다
  std::string text;
  codec->to_json(text, got.get());
  const auto json = srf_engine::Json::parse(text);
  CHECK(json.has_value());
  if (!json) return;
  CHECK((*json)["altitude"].is_null());
  CHECK_EQ(-1, static_cast<int>((*json)["status"]["status"].as_int()));
  CHECK((*json)["latitude"].as_double() == fix.latitude);
  CHECK_EQ(std::size_t{9}, (*json)["position_covariance"].as_array().size());

  // 피어 사이로도 (토픽 gps/fix)
  srf_engine::Context::Options listen, connect;
  listen.network.security = false; connect.network.security = false;
  listen.network.name = "gps_robot";
  listen.network.host = "127.0.0.1";
  listen.network.announce = false;
  srf_engine::Context robot(listen);
  connect.network.name = "gps_viz";
  connect.network.servers = {"127.0.0.1:" + std::to_string(robot.peer_network()->port())};
  srf_engine::Context viz(connect);
  std::atomic<bool> nan{false};
  auto subscription = viz.topics().subscribe<NavSatFix>("gps/fix", [&](const NavSatFix& message) { nan = std::isnan(message.altitude) && message.latitude == 37.566535123456; }, srf_engine::QOS_SENSOR_DATA);
  for (int i = 0; i < 250 && !nan; ++i) {
    robot.topics().publish("gps/fix", fix, srf_engine::QOS_SENSOR_DATA);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  CHECK(nan.load());
}

namespace {

srf_engine::Context::Options peer_server_options(const std::string& name) {
  srf_engine::Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.host = "127.0.0.1";
  options.network.port = 0;
  return options;
}

srf_engine::Context::Options peer_client_options(const std::string& name, std::uint16_t port) {
  srf_engine::Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.servers = {"127.0.0.1:" + std::to_string(port)};
  return options;
}

}  // namespace

SRF_TEST(net_peer_roundtrip_topics_and_teleop) {
  srf_engine::Context server_context(peer_server_options("robot"));

  // latched: 클라이언트가 나중에 붙어도 받아야 한다.
  server_context.topics().publish("robot_description", srf_engine::msgs::String{"<robot name='net_test'/>"},
                                  srf_engine::QOS_LATCHED);
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{0.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 2;
  map.info.height = 2;
  map.info.origin.orientation.w = 1.0;
  map.data = {0, 100, -1, 50};
  server_context.topics().publish("map", map, srf_engine::QOS_LATCHED);

  srf_engine::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::atomic<bool> got_description{false};
  std::atomic<bool> got_map{false};
  std::atomic<bool> got_scan{false};
  std::mutex mutex;
  std::condition_variable cv;
  client_context.topics().subscribe<srf_engine::msgs::String>(
      "robot_description",
      [&](const srf_engine::msgs::String& message) {
        if (message.data.find("net_test") != std::string::npos) {
          got_description.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_LATCHED);
  client_context.topics().subscribe<srf_engine::msgs::OccupancyGrid>(
      "map",
      [&](const srf_engine::msgs::OccupancyGrid& message) {
        if (message.info.width == 2 && message.data.size() == 4 && message.data[1] == 100) {
          got_map.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_LATCHED);
  client_context.topics().subscribe<srf_engine::msgs::LaserScan>(
      "scan",
      [&](const srf_engine::msgs::LaserScan& message) {
        if (message.ranges.size() == 3) {
          got_scan.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_SENSOR_DATA);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got_description.load() && got_map.load(); }));

  srf_engine::msgs::LaserScan scan;
  scan.header = srf_engine::msgs::Header{1.0, "base_scan"};
  scan.ranges = {1.0F, 2.0F, 3.0F};
  for (int i = 0; i < 20 && !got_scan.load(); ++i) {
    server_context.topics().publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got_scan.load());

  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

// 압축은 무손실이어야 한다: 양쪽 레벨이 달라도 · 0 (안 씀) 이 섞여도, 압축이 잘 되는 본문 · 안 되는 본문 · 작은 본문 모두 원본 바이트 그대로 도착한다.
static void compressed_roundtrip(int server_level, int client_level) {
  auto server_options = peer_server_options("robot");
  server_options.network.compression_level = server_level;
  srf_engine::Context server_context(server_options);
  auto client_options = peer_client_options("viz", server_context.peer_network()->port());
  client_options.network.compression_level = client_level;
  srf_engine::Context client_context(client_options);

  std::string squeezable(200000, 'a'), noise(50000, ' ');
  std::uint32_t state = 12345;
  for (std::size_t i = 0; i < squeezable.size(); ++i) squeezable[i] = static_cast<char>('a' + (i / 7) % 5);
  for (auto& c : noise) c = static_cast<char>((state = state * 1664525u + 1013904223u) >> 24);  // 거의 안 줄어든다
  const std::string tiny = "작다";

  std::mutex mutex;
  std::condition_variable cv;
  std::map<std::string, std::string> got;
  for (const char* topic : {"big", "noise", "tiny"}) {
    for (auto* context : {&client_context, &server_context}) {
      context->topics().subscribe<srf_engine::msgs::String>(
          std::string(topic) + (context == &client_context ? "_c" : "_s"),
          [&, topic, context](const srf_engine::msgs::String& message) {
            std::lock_guard<std::mutex> lock(mutex);
            got[std::string(topic) + (context == &client_context ? "_c" : "_s")] = message.data;
            cv.notify_all();
          },
          srf_engine::QOS_SENSOR_DATA);
    }
  }
  std::unique_lock<std::mutex> lock(mutex);
  const auto done = [&] { return got.size() == 6; };
  for (int i = 0; i < 40 && !done(); ++i) {  // 구독이 서로 알려질 때까지 되풀이해서 낸다
    lock.unlock();
    for (const auto& [name, text] : {std::pair<const char*, const std::string&>{"big", squeezable}, {"noise", noise}, {"tiny", tiny}}) {
      server_context.topics().publish(std::string(name) + "_c", srf_engine::msgs::String{text}, srf_engine::QOS_SENSOR_DATA);
      client_context.topics().publish(std::string(name) + "_s", srf_engine::msgs::String{text}, srf_engine::QOS_SENSOR_DATA);
    }
    lock.lock();
    cv.wait_for(lock, 100ms, done);
  }
  CHECK(done());
  CHECK(got["big_c"] == squeezable);
  CHECK(got["big_s"] == squeezable);
  CHECK(got["noise_c"] == noise);
  CHECK(got["noise_s"] == noise);
  CHECK(got["tiny_c"] == tiny);
  CHECK(got["tiny_s"] == tiny);
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_compression_is_lossless_both_sides) { compressed_roundtrip(1, 1); }
SRF_TEST(net_peer_compression_is_lossless_with_different_levels) { compressed_roundtrip(9, 2); }
SRF_TEST(net_peer_compression_off_side_gets_plain_frames) { compressed_roundtrip(1, 0); }

SRF_TEST(net_peer_teleop_receive_remap) {
  // 로봇은 원격 cmd_vel을 cmd_vel_teleop으로 받는다 (default-ws/engine/main.cpp와 같은 설정).
  auto server_options = peer_server_options("robot");
  server_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  srf_engine::Context server_context(server_options);
  srf_engine::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));

  std::atomic<bool> got_command{false};
  std::atomic<double> command_linear{0.0};
  std::mutex mutex;
  std::condition_variable cv;
  server_context.topics().subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_teleop",
      [&](const srf_engine::msgs::Twist& twist) {
        command_linear.store(twist.linear.x);
        got_command.store(true);
        cv.notify_all();
      },
      srf_engine::QOS_COMMAND);
  std::unique_lock<std::mutex> lock(mutex);
  for (int i = 0; i < 40 && !got_command.load(); ++i) {
    client_context.topics().publish("cmd_vel", srf_engine::msgs::Twist{{0.17, 0.0, 0.0}, {0.0, 0.0, -0.4}},
                                    srf_engine::QOS_COMMAND);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got_command.load());
  CHECK_NEAR(0.17, command_linear.load(), 1e-9);
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_large_latched_map_roundtrip) {
  srf_engine::Context server_context(peer_server_options("robot"));
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{2.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 163;
  map.info.height = 262;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(163U * 262U, static_cast<std::int8_t>(-1));
  map.data[0] = 100;
  map.data[163U * 262U - 1] = 50;
  server_context.topics().publish("map", map, srf_engine::QOS_LATCHED);

  srf_engine::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::atomic<bool> got_map{false};
  std::mutex mutex;
  std::condition_variable cv;
  client_context.topics().subscribe<srf_engine::msgs::OccupancyGrid>(
      "map",
      [&](const srf_engine::msgs::OccupancyGrid& message) {
        if (message.info.width == 163 && message.data.size() == 163U * 262U && message.data.back() == 50) {
          got_map.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_LATCHED);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got_map.load(); }));
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

// 보낼 수 없는 크기 (kMaxFrame 초과) 의 latched 지도가 있어도 연결은 그대로여야 한다: 닫히면 다시 붙을 때마다 또 닫힌다
SRF_TEST(net_peer_oversize_frame_does_not_close_the_link) {
  srf_engine::Context server_context(peer_server_options("robot"));
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{2.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 2200;
  map.info.height = 2200;
  map.data.resize(2200U * 2200U);
  std::uint32_t seed = 1;
  for (auto& cell : map.data) {  // 압축되지 않게
    seed = seed * 1664525U + 1013904223U;
    cell = static_cast<std::int8_t>(seed >> 24);
  }
  server_context.topics().publish("map", map, srf_engine::QOS_LATCHED);

  srf_engine::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::atomic<int> got{0};
  client_context.topics().subscribe<srf_engine::msgs::OccupancyGrid>("map", [](const srf_engine::msgs::OccupancyGrid&) {},
                                                                     srf_engine::QOS_LATCHED);
  client_context.topics().subscribe<srf_engine::msgs::Twist>("small", [&](const srf_engine::msgs::Twist&) { ++got; });
  // 첫 메시지가 건너갈 때까지 (붙고 구독이 건너간 뒤 = latched 지도를 보내려 한 뒤) 보낸다. 그 뒤 20 개는 하나도 빠지면 안 된다
  for (int i = 0; i < 500 && got.load() == 0; ++i) {
    server_context.topics().publish("small", srf_engine::msgs::Twist{});
    std::this_thread::sleep_for(20ms);
  }
  CHECK(got.load() > 0);
  std::this_thread::sleep_for(200ms);  // 가는 중이던 것이 다 닿게
  const int before = got.load();
  for (int i = 0; i < 20; ++i) {
    server_context.topics().publish("small", srf_engine::msgs::Twist{});
    std::this_thread::sleep_for(20ms);
  }
  for (int i = 0; i < 250 && got.load() < before + 20; ++i) std::this_thread::sleep_for(20ms);
  CHECK_EQ(before + 20, got.load());
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_tf_static_keeps_every_broadcaster) {
  // tf_static은 발행자마다 메시지가 따로다. 발행자 QoS(depth)가 그대로 전달되어
  // 늦게 붙은 피어도 모든 고정 변환을 받아야 한다 (이름 추측으로 depth 1이 되면 하나만 남는다).
  srf_engine::Context server_context(peer_server_options("robot"));
  const auto stamped = [](const std::string& parent, const std::string& child) {
    return srf_engine::msgs::TFMessage{{srf_engine::msgs::TransformStamped{
        srf_engine::msgs::Header{0.0, parent}, child, srf_engine::msgs::Transform{{0.1, 0.0, 0.0}, srf_engine::msgs::Quaternion{}}}}};
  };
  server_context.topics().publish("tf_static", stamped("base_link", "base_scan"), srf_engine::QOS_TF_STATIC);
  server_context.topics().publish("tf_static", stamped("base_link", "imu_link"), srf_engine::QOS_TF_STATIC);
  server_context.topics().publish("tf_static", stamped("base_link", "camera_link"), srf_engine::QOS_TF_STATIC);

  srf_engine::Context client_context(peer_client_options("viz", server_context.peer_network()->port()));
  std::mutex mutex;
  std::condition_variable cv;
  std::set<std::string> children;
  client_context.topics().subscribe<srf_engine::msgs::TFMessage>(
      "tf_static",
      [&](const srf_engine::msgs::TFMessage& message) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& transform : message.transforms) {
          children.insert(transform.child_frame_id);
        }
        cv.notify_all();
      },
      srf_engine::QOS_TF_STATIC);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return children.size() == 3; }));
  lock.unlock();

  // 원격에서 다시 발행된 tf_static도 depth를 유지해, 그 프로세스의 늦은 구독자도 셋 다 받는다.
  std::set<std::string> late_children;
  client_context.topics().subscribe<srf_engine::msgs::TFMessage>(
      "tf_static",
      [&](const srf_engine::msgs::TFMessage& message) {
        std::lock_guard<std::mutex> late_lock(mutex);
        for (const auto& transform : message.transforms) {
          late_children.insert(transform.child_frame_id);
        }
        cv.notify_all();
      },
      srf_engine::QOS_TF_STATIC);
  lock.lock();
  CHECK(cv.wait_for(lock, 3s, [&] { return late_children.size() == 3; }));
  lock.unlock();
  client_context.shutdown();
  server_context.shutdown();
}

SRF_TEST(net_peer_local_only_and_host) {
  srf_engine::Context local;
  CHECK(local.peer_network() == nullptr);

  srf_engine::Context::Options host_options;
  host_options.network.security = false;
  host_options.network.host = "127.0.0.1";
  host_options.network.port = 0;  // 임시 포트
  srf_engine::Context host(host_options);
  CHECK(host.peer_network() != nullptr);
  CHECK(host.peer_network()->port() != 0);
  CHECK(host.peer_network()->peer_endpoints().empty());
}

SRF_TEST(net_peer_topic_mesh_and_latched) {
  srf_engine::Context::Options server_options;
  server_options.network.security = false;
  server_options.network.name = "peer_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf_engine::Context server(server_options);
  CHECK(server.peer_network() != nullptr);
  CHECK(server.peer_network()->port() != 0);

  srf_engine::Context::Options client_options;
  client_options.network.security = false;
  client_options.network.name = "peer_client";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context client(client_options);
  CHECK(client.peer_network() != nullptr);

  std::atomic<bool> got{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<srf_engine::msgs::String>(
      "chatter",
      [&](const srf_engine::msgs::String& message) {
        if (message.data == "hello peer") {
          got.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_DEFAULT);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  // discover/subscribe가 오갈 시간을 준다.
  std::this_thread::sleep_for(200ms);
  for (int i = 0; i < 10 && !got.load(); ++i) {
    server.topics().publish("chatter", srf_engine::msgs::String{"hello peer"}, srf_engine::QOS_DEFAULT);
    cv.wait_for(lock, 50ms);
  }
  CHECK(got.load());

  // latched: 구독 전에 발행된 값도 새 구독자에게 재전송되어야 한다.
  server.topics().publish("map_status", srf_engine::msgs::String{"ready"}, srf_engine::QOS_LATCHED);
  std::atomic<bool> latched{false};
  client.topics().subscribe<srf_engine::msgs::String>(
      "map_status",
      [&](const srf_engine::msgs::String& message) {
        if (message.data == "ready") {
          latched.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_LATCHED);
  CHECK(cv.wait_for(lock, 3s, [&] { return latched.load(); }));

  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_peer_relay_forgets_latched_of_a_gone_peer) {
  // viz 같은 오래 사는 중계 peer 가, 끊긴 로봇의 latched 값 (slam_status) 을 나중에 붙은 새 로봇에게 다시 보내면 안 된다
  srf_engine::Context::Options relay_options;
  relay_options.network.security = false;
  relay_options.network.name = "relay";
  relay_options.network.host = "127.0.0.1";
  relay_options.network.port = 0;
  relay_options.network.relay.enabled = true;
  srf_engine::Context relay(relay_options);
  relay.topics().subscribe<srf_engine::msgs::String>("slam_status", [](const srf_engine::msgs::String&) {}, srf_engine::QOS_LATCHED);
  srf_engine::Context::Options robot_options;
  robot_options.network.security = false;
  robot_options.network.servers = {"127.0.0.1:" + std::to_string(relay.peer_network()->port())};
  std::mutex mutex;
  std::condition_variable cv;
  const auto wait_for = [&](std::chrono::milliseconds limit, const std::function<bool()>& done) {
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, limit, done);
  };
  {
    robot_options.network.name = "old_robot";
    srf_engine::Context old_robot(robot_options);
    old_robot.topics().publish("slam_status", srf_engine::msgs::String{"old"}, srf_engine::QOS_LATCHED);
    robot_options.network.name = "watcher";
    srf_engine::Context watcher(robot_options);
    std::atomic<bool> seen{false};
    watcher.topics().subscribe<srf_engine::msgs::String>("slam_status", [&](const srf_engine::msgs::String& m) {
      if (m.data == "old") seen.store(true);
      cv.notify_all();
    }, srf_engine::QOS_LATCHED);
    CHECK(wait_for(5s, [&] { return seen.load(); }));  // 살아 있는 동안은 중계된다
    watcher.shutdown();
    old_robot.shutdown();
  }
  CHECK(wait_for(5s, [&] { return relay.peer_network()->peer_endpoints().empty(); }));
  robot_options.network.name = "new_robot";
  srf_engine::Context new_robot(robot_options);
  std::atomic<bool> stale{false};
  new_robot.topics().subscribe<srf_engine::msgs::String>("slam_status", [&](const srf_engine::msgs::String& m) {
    if (m.data == "old") stale.store(true);
  }, srf_engine::QOS_LATCHED);
  CHECK(wait_for(5s, [&] { return !new_robot.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(800ms);
  CHECK(!stale.load());
  new_robot.shutdown();
  relay.shutdown();
}

SRF_TEST(net_peer_replays_latched_published_before_connect) {
  // 로봇이 먼저 뜨고 Viz가 나중에 붙는 실제 순서. map/robot_description은 연결 전에
  // 한 번만 발행되므로, 새 peer가 구독할 때 latched 캐시에서 재전송되어야 한다.
  srf_engine::Context::Options server_options;
  server_options.network.security = false;
  server_options.network.name = "late_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf_engine::Context server(server_options);
  server.topics().publish("map_status", srf_engine::msgs::String{"ready-before"}, srf_engine::QOS_LATCHED);

  srf_engine::Context::Options client_options;
  client_options.network.security = false;
  client_options.network.name = "late_client";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context client(client_options);

  std::atomic<bool> got{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<srf_engine::msgs::String>(
      "map_status",
      [&](const srf_engine::msgs::String& message) {
        if (message.data == "ready-before") {
          got.store(true);
        }
        cv.notify_all();
      },
      srf_engine::QOS_LATCHED);
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return got.load(); }));
  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_peer_receive_remap_cmd_vel) {
  srf_engine::Context::Options robot_options;
  robot_options.network.security = false;
  robot_options.network.name = "remap_robot";
  robot_options.network.host = "127.0.0.1";
  robot_options.network.port = 0;
  robot_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  srf_engine::Context robot(robot_options);
  CHECK(robot.peer_network() != nullptr);

  srf_engine::Context::Options viz_options;
  viz_options.network.security = false;
  viz_options.network.name = "remap_viz";
  viz_options.network.add_server("127.0.0.1", robot.peer_network()->port());
  srf_engine::Context viz(viz_options);
  CHECK(viz.peer_network() != nullptr);

  std::atomic<double> teleop_linear{0.0};
  std::mutex mutex;
  std::condition_variable cv;
  robot.topics().subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_teleop",
      [&](const srf_engine::msgs::Twist& message) {
        teleop_linear.store(message.linear.x);
        cv.notify_all();
      },
      srf_engine::QOS_COMMAND);

  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !viz.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(300ms);
  srf_engine::msgs::Twist twist;
  twist.linear.x = 0.23;
  for (int i = 0; i < 20 && std::abs(teleop_linear.load() - 0.23) > 1e-9; ++i) {
    viz.topics().publish("cmd_vel", twist, srf_engine::QOS_COMMAND);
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
  srf_engine::net::ActionCodec codec;
  codec.name = "test_action";
  codec.encode_goal = encode_int;
  codec.decode_goal = decode_int;
  codec.encode_feedback = encode_int;
  codec.decode_feedback = decode_int;
  codec.encode_result = encode_int;
  codec.decode_result = decode_int;
  srf_engine::net::register_action_codec(std::move(codec));
}

}  // namespace

SRF_TEST(net_rpc_service_and_parameter_services) {
  register_test_action_codec();

  srf_engine::Context::Options server_options;
  server_options.network.security = false;
  server_options.network.name = "rpc_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf_engine::Context server(server_options);
  srf_engine::Node server_node(server, "rpc_param_node");
  auto answer = server_node.declare_parameter<std::int64_t>("answer", 1);
  auto add_service = server_node.create_service<srf_engine::msgs::SetBoolRequest,
                                                srf_engine::msgs::SetBoolResponse>(
      "test/add", [](const srf_engine::msgs::SetBoolRequest& request) {
        return srf_engine::msgs::SetBoolResponse{request.data, request.data ? "yes" : "no"};
      });

  srf_engine::Context::Options client_options;
  client_options.network.security = false;
  client_options.network.name = "rpc_client";
  client_options.network.rpc_timeout_sec = 0.4;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context client(client_options);

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  const auto response = client.services().call<srf_engine::msgs::SetBoolRequest,
                                               srf_engine::msgs::SetBoolResponse>(
      "test/add", srf_engine::msgs::SetBoolRequest{true});
  CHECK(response.success);
  CHECK_EQ(std::string("yes"), response.message);

  srf_engine::msgs::rcl_interfaces::SetParametersRequest update;
  srf_engine::msgs::rcl_interfaces::Parameter parameter;
  parameter.name = "answer";
  parameter.value.type = static_cast<std::uint8_t>(
      srf_engine::msgs::rcl_interfaces::ParameterType::Integer);
  parameter.value.integer_value = 42;
  update.parameters.push_back(parameter);
  const auto set_response = client.services().call<
      srf_engine::msgs::rcl_interfaces::SetParametersRequest,
      srf_engine::msgs::rcl_interfaces::SetParametersResponse>(
      "rpc_param_node/set_parameters", update);
  CHECK_EQ(1U, set_response.results.size());
  CHECK(set_response.results[0].successful);
  CHECK_EQ(std::int64_t{42}, answer.value());

  srf_engine::msgs::rcl_interfaces::GetParametersRequest query;
  query.names = {"answer"};
  const auto get_response = client.services().call<
      srf_engine::msgs::rcl_interfaces::GetParametersRequest,
      srf_engine::msgs::rcl_interfaces::GetParametersResponse>(
      "rpc_param_node/get_parameters", query);
  CHECK_EQ(1U, get_response.values.size());
  CHECK_EQ(std::int64_t{42}, get_response.values[0].integer_value);

  bool missing_failed = false;
  try {
    (void)client.services().call<srf_engine::msgs::Empty, srf_engine::msgs::Empty>(
        "missing_service", srf_engine::msgs::Empty{});
  } catch (const std::exception&) {
    missing_failed = true;
  }
  CHECK(missing_failed);

  lock.unlock();
  client.shutdown();
  server.shutdown();
}

// 화면을 닫을 때: 답 없는 서버를 기다리던 호출이 제한 시간 (여기 30 초) 전에 깨고, 그 스레드의 다음 호출은 보내지도 않는다. 다른 스레드는 그대로다
SRF_TEST(net_rpc_call_stop_ends_the_waiting_calls_of_a_thread) {
  using srf_engine::msgs::String;
  srf_engine::Context::Options options;
  options.network.security = options.network.announce = false;
  options.network.name = "silent", options.network.host = "127.0.0.1", options.network.port = 0;
  srf_engine::Context server(options);
  std::atomic<bool> release{false};
  std::atomic<int> asked{0};
  auto silent = server.services().create_service<String, String>("silent", [&](const String& request) {
    for (++asked; !release;) std::this_thread::sleep_for(5ms);
    return request;
  });
  options.network.name = "viewer", options.network.rpc_timeout_sec = 30.0;
  options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context viewer(options);
  for (int i = 0; i < 1000 && viewer.services().owners("silent").empty(); ++i) std::this_thread::sleep_for(5ms);
  std::atomic<bool> stop{false};
  std::atomic<int> ended{0};
  std::string first, second, other;
  std::thread closing([&] {
    srf_engine::net::detail::call_stop() = &stop;
    for (auto* error : {&first, &second}) try { (void)viewer.services().call<String, String>("silent", String{"a"}); } catch (const std::exception& e) { *error = e.what(); }
    ++ended;
  });
  std::thread stays([&] { other = viewer.services().call<String, String>("silent", String{"b"}).data; ++ended; });
  for (int i = 0; i < 600 && asked == 0; ++i) std::this_thread::sleep_for(5ms);
  CHECK_EQ(1, asked.load());
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(0, ended.load());
  const auto begin = std::chrono::steady_clock::now();
  stop = true;
  closing.join();
  CHECK(std::chrono::steady_clock::now() - begin < 1s);
  CHECK(first.find("the caller is closing") != std::string::npos && second.find("the caller is closing") != std::string::npos);
  CHECK_EQ(1, ended.load());
  release = true;
  stays.join();
  CHECK_EQ(std::string("b"), other);
  CHECK_EQ(2, asked.load());  // 두 번째는 보내지 않았다
}

SRF_TEST(net_rpc_action_roundtrip) {
  register_test_action_codec();

  srf_engine::Context::Options server_options;
  server_options.network.security = false;
  server_options.network.name = "action_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf_engine::Context server(server_options);
  srf_engine::ActionServer<int, int, int> action_server(
      server, "test_action", [](srf_engine::ServerGoalHandle<int, int>& handle) {
        if (handle.goal() < 0) throw std::runtime_error("no");
        handle.publish_feedback(handle.goal() * 2);
        return handle.goal() + 1;
      });

  srf_engine::Context::Options client_options;
  client_options.network.security = false;
  client_options.network.name = "action_client";
  client_options.network.rpc_timeout_sec = 1.0;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf_engine::Context client(client_options);
  std::atomic<int> feedback{0};
  srf_engine::ActionClient<int, int, int> action_client(client, "test_action");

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
  CHECK(result.status == srf_engine::GoalStatus::Succeeded);
  CHECK(result.result.has_value());
  CHECK_EQ(8, std::any_cast<int>(result.result));
  CHECK_EQ(14, feedback.load());

  // 결과 없이 끝난 goal (중단) 도 끝났다고 온다 — 안 오면 보낸 쪽이 끝없이 기다린다
  const auto aborted = action_client.send_goal(-1)->result(3.0);
  CHECK(aborted.status == srf_engine::GoalStatus::Aborted);
  CHECK(!aborted.result.has_value());

  lock.unlock();
  action_client.shutdown();
  action_server.shutdown();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_action_result_of_another_version_ends_the_goal_as_unknown) {
  register_test_action_codec();
  srf_engine::net::ActionCodec newer;  // 결과가 한 바이트 더 긴 앱
  newer.name = "test_action";
  newer.encode_result = [](const std::any&) { return std::vector<std::uint8_t>(5); };
  srf_engine::ActionEvent event;
  event.goal_id = "g", event.has_result = true, event.result = 1, event.status = srf_engine::GoalStatus::Succeeded;
  srf_engine::net::register_action_codec(std::move(newer));
  const auto bytes = srf_engine::net::encode_action_event("test_action/_action/event", event);
  register_test_action_codec();
  const auto read = srf_engine::net::decode_action_event("test_action/_action/event", bytes.data(), bytes.size());
  CHECK(read.has_value());
  CHECK(read->has_result && !read->result.has_value());
  CHECK(read->status == srf_engine::GoalStatus::Unknown);
}

SRF_TEST(net_user_topic_type_registration_and_peer_delivery) {
  srf_engine::net::register_topic_type<TestBattery>(
      64, [](srf_engine::net::RpcWriter& w, const TestBattery& m) { w.f64(m.voltage); w.f64(m.percent); },
      [](srf_engine::net::RpcReader& r, TestBattery& m) {
        m.voltage = r.f64();
        m.percent = r.f64();
        return true;
      },
      [](std::string& out, const TestBattery& m) { out += "{\"voltage\":" + std::to_string(m.voltage) + "}"; });
  const auto* codec = srf_engine::net::find_topic_type("test_robot/Battery");
  CHECK(codec != nullptr);
  CHECK(codec == srf_engine::net::find_topic_type(static_cast<srf_engine::net::Kind>(64)));
  CHECK(codec->to_json != nullptr);
  // 같은 kind를 다른 타입이 쓰면 거부한다. 같은 등록을 반복하는 것은 괜찮다.
  CHECK_THROWS_AS(srf_engine::net::register_topic_type<srf_engine::msgs::Pose2D>(
                      64, [](srf_engine::net::RpcWriter&, const srf_engine::msgs::Pose2D&) {},
                      [](srf_engine::net::RpcReader&, srf_engine::msgs::Pose2D&) { return true; }),
                  std::invalid_argument);

  srf_engine::Context server(peer_server_options("robot"));
  srf_engine::Context client(peer_client_options("viz", server.peer_network()->port()));
  std::atomic<double> voltage{0.0};
  std::atomic<bool> got_param{false};
  std::mutex mutex;
  std::condition_variable cv;
  client.topics().subscribe<TestBattery>("battery", [&](const TestBattery& m) {
    voltage = m.voltage;
    cv.notify_all();
  }, srf_engine::QOS_KEEP_ALL);
  client.topics().subscribe<srf_engine::ParameterEvent>("parameter_events", [&](const srf_engine::ParameterEvent& e) {
    if (e.name == "speed") {
      got_param = true;
      cv.notify_all();
    }
  }, srf_engine::QOS_KEEP_ALL);
  std::unique_lock<std::mutex> lock(mutex);
  for (int i = 0; i < 40 && (voltage.load() == 0.0 || !got_param.load()); ++i) {
    server.topics().publish("battery", TestBattery{12.3, 80.0});
    server.topics().publish("parameter_events", srf_engine::ParameterEvent{"robot", "speed", false, 0.1, 0.2});
    cv.wait_for(lock, 50ms);
  }
  CHECK_NEAR(12.3, voltage.load(), 1e-9);  // 사용자 타입이 프로세스 사이로 간다
  CHECK(got_param.load());                  // 파라미터 이벤트도 (내장 코덱)
  lock.unlock();
  client.shutdown();
  server.shutdown();
}

SRF_TEST(net_topic_type_json) {
  const auto* codec = srf_engine::net::find_topic_type("nav_msgs/Odometry");
  CHECK(codec != nullptr && codec->to_json != nullptr);
  srf_engine::msgs::Odometry odom;
  odom.header = {1.5, "odom"};
  odom.pose.pose.position.x = 2.0;
  std::string json;
  codec->to_json(json, &odom);
  CHECK(json.find("\"frame_id\":\"odom\"") != std::string::npos);
  CHECK(json.find("\"x\":2") != std::string::npos);

  // 내장 타입 모두 to_json 이 있고 바른 JSON 이다. 필드 이름 · 중첩은 메시지 정의 그대로, 바이트 배열은 "<N bytes>"
  const auto of = [](auto message) {
    std::string text;
    const auto* type = srf_engine::net::find_topic_type(std::type_index(typeid(message)));
    if (type != nullptr && type->to_json != nullptr) type->to_json(text, &message);
    return srf_engine::Json::parse(text).value_or(srf_engine::Json{});
  };
  for (int kind = 1; kind < 64; ++kind) {
    const auto* type = srf_engine::net::find_topic_type(static_cast<srf_engine::net::Kind>(kind));
    if (type != nullptr) CHECK(type->to_json != nullptr);
  }
  CHECK_EQ(std::size_t{36}, of(odom)["pose"]["covariance"].as_array().size());
  CHECK(of(odom)["pose"]["pose"]["position"]["x"].as_double() == 2.0 && of(odom)["twist"]["twist"].is_object());
  const auto imu = of(srf_engine::msgs::Imu{});
  for (const char* key : {"orientation_covariance", "angular_velocity_covariance", "linear_acceleration_covariance"}) CHECK_EQ(std::size_t{9}, imu[key].as_array().size());
  srf_engine::msgs::Image image;
  image.data.resize(921600);
  CHECK_EQ(std::string("<921600 bytes>"), of(image)["data"].as_string());
  srf_engine::msgs::PointCloud2 cloud;
  cloud.fields = {{"x", 0, srf_engine::msgs::PointField::FLOAT32, 1}};
  cloud.row_step = 48;
  cloud.is_dense = true;
  const auto points = of(cloud);
  CHECK_EQ(std::string("<0 bytes>"), points["data"].as_string());
  CHECK(points["fields"].as_array().size() == 1 && points["fields"].as_array()[0]["name"].as_string() == "x" && points["fields"].as_array()[0]["datatype"].as_int() == 7);
  CHECK(points["is_dense"].as_bool() && !points["is_bigendian"].as_bool() && points["row_step"].as_int() == 48);
  srf_engine::msgs::DiagnosticStatus status;  // 키도 사용자가 정한 글이다
  status.values = {{"a \"b\"", "1"}};
  CHECK_EQ(std::string("1"), of(status)["values"]["a \"b\""].as_string());
}

namespace {

// 서버가 listed 의 공개키를 적고 (비면 누구나), viz 는 서버의 것이라며 known 의 공개키를 적었을 때 (비면 확인 없이) 두 Context가 연결되고 String이 전달되는지 (timeout 안에).
// 받으면 바로 끝난다. 받아야 하는 경우는 넉넉히 기다리고(부하가 있어도 연결·핸드셰이크·구독이 끝나게),
// 거절돼야 하는 경우는 짧게 본다 (오래 기다려도 받을 수 없으므로 결과가 같다).
bool pair_delivers(const std::string& listed, const std::string& known, double seconds, bool server_encrypts = true, bool viz_encrypts = true) {
  auto server_options = peer_server_options("secure_robot");
  server_options.network.security = !listed.empty();
  server_options.network.secret_key = secret_key("robot");
  server_options.network.encrypt = server_encrypts;
  if (!listed.empty()) server_options.network.add_client("secure_viz", public_key(listed));
  srf_engine::Context server(server_options);
  auto client_options = peer_client_options("secure_viz", server.peer_network()->port());
  client_options.network.security = !known.empty();
  client_options.network.trust_known_apps = true;
  client_options.network.secret_key = secret_key("viz");
  client_options.network.encrypt = viz_encrypts;
  if (!known.empty()) client_options.network.servers.at(0).public_key = public_key(known);
  srf_engine::Context client(client_options);
  std::atomic<bool> got{false};
  client.topics().subscribe<srf_engine::msgs::String>("secret", [&](const srf_engine::msgs::String&) { got = true; }, srf_engine::QOS_KEEP_ALL);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (!got.load() && std::chrono::steady_clock::now() < deadline) {
    server.topics().publish("secret", srf_engine::msgs::String{"x"});
    std::this_thread::sleep_for(50ms);
  }
  const bool connected = !client.peer_network()->peer_endpoints().empty();
  client.shutdown();
  server.shutdown();
  return got.load() && connected;
}

}  // namespace

// 서버마다 다른 열쇠: 한 App 이 서버 둘에 붙고, 자기에게 들어오는 연결은 자기 목록으로 가린다
SRF_TEST(net_peer_each_server_has_its_own_key) {
  using srf_engine::msgs::String;
  const auto server = [](const std::string& name, const std::vector<std::string>& lets) {
    auto options = peer_server_options(name);
    options.network.security = true;
    options.network.secret_key = secret_key(name);
    for (const auto& client : lets) options.network.add_client(client, public_key(client));
    options.network.announce = false;
    return options;
  };
  srf_engine::Context first(server("tk_first", {"tk_hub", "tk_viz"})), second(server("tk_second", {"tk_hub", "tk_viz"})), wrong(server("tk_wrong", {"tk_hub"}));
  auto hub_options = server("tk_hub", {"tk_viz"});
  hub_options.network.relay.enabled = true;
  hub_options.network.add_server("127.0.0.1", first.peer_network()->port(), public_key("tk_first"));
  hub_options.network.add_server("127.0.0.1", second.peer_network()->port(), public_key("tk_second"));
  hub_options.network.add_server("127.0.0.1", wrong.peer_network()->port(), public_key("not wrong"));
  srf_engine::Context hub(hub_options);
  const auto viewer = [&](const std::string& name, const std::string& hub_key) {
    srf_engine::Context::Options options;
    options.network.security = !hub_key.empty();
    options.network.trust_known_apps = true;
    options.network.name = name;
    options.network.secret_key = secret_key(name);
    options.network.add_server("127.0.0.1", hub.peer_network()->port(), hub_key);
    return options;
  };
  auto viz_options = viewer("tk_viz", public_key("tk_hub"));  // 중계 너머의 두 App 의 공개키도 알아야 받는다
  viz_options.network.add_app("tk_first", public_key("tk_first"));
  viz_options.network.add_app("tk_second", public_key("tk_second"));
  srf_engine::Context viz(viz_options), stranger(viewer("tk_stranger", "")), thief(viewer("tk_thief", public_key("tk_hub")));  // 공개키를 안다고 들어오지 못한다
  std::atomic<int> from_first{0}, from_second{0}, leaked{0};
  auto s = viz.topics().subscribe<String>("said", [&](const String& m) { ++(m.data == "first" ? from_first : m.data == "second" ? from_second : leaked); }, srf_engine::QOS_KEEP_ALL);
  auto s2 = stranger.topics().subscribe<String>("said", [&](const String&) { ++leaked; }, srf_engine::QOS_KEEP_ALL);
  auto s3 = thief.topics().subscribe<String>("said", [&](const String&) { ++leaked; }, srf_engine::QOS_KEEP_ALL);
  for (int i = 0; i < 160 && (from_first < 3 || from_second < 3); ++i) {  // 중계 App 을 거쳐서도 온다
    first.topics().publish("said", String{"first"}, srf_engine::QOS_KEEP_ALL);
    second.topics().publish("said", String{"second"}, srf_engine::QOS_KEEP_ALL);
    wrong.topics().publish("said", String{"wrong"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(50ms);
  }
  CHECK(from_first >= 3 && from_second >= 3);
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(0, leaked.load());
  CHECK_EQ(std::size_t{3}, hub.peer_network()->peers().size());  // first · second · viz
  CHECK(wrong.peer_network()->peers().empty() && stranger.peer_network()->peers().empty() && thief.peer_network()->peers().empty());
  // 앱 정보에는 목록이 있다 · 없다만, 비밀키는 없다
  const auto about = [](srf_engine::Context& context) {
    return context.services().call<srf_engine::msgs::Empty, String>("srf/apps/" + srf_engine::net::app_tag("", context.id(), 16).substr(1), {}).data;
  };
  CHECK(about(hub).find("secret_key:") == std::string::npos && about(hub).find(secret_key("tk_hub").substr(15, 12)) == std::string::npos);
  CHECK((*srf_engine::Json::parse(about(hub)))["links"].as_array().at(0)["encrypted"].as_bool());
  CHECK((*srf_engine::Json::parse(about(hub)))["authenticated"].as_bool());
  CHECK(!(*srf_engine::Json::parse(about(stranger)))["authenticated"].as_bool());  // 누구나 붙는 App 이다
}

SRF_TEST(net_peer_security_is_the_same_on_both_sides_and_enforced) {
  CHECK(pair_delivers("", "", 5.0));          // 둘 다 끔: 확인하지 않는다
  CHECK(pair_delivers("viz", "robot", 5.0));  // 서로의 공개키를 안다
  CHECK(!pair_delivers("other", "robot", 1.0));  // 목록에 다른 키 → 거절
  CHECK(!pair_delivers("viz", "other", 1.0));    // 적어 둔 서버가 아니다 (가짜) → 붙지 않는다
  CHECK(!pair_delivers("viz", "", 1.0));         // 한쪽만 켬 → 거절
  CHECK(!pair_delivers("", "robot", 1.0));
  // 암호화: 양쪽이 같아야 한다. 보안을 끈 연결은 이 옵션을 보지 않는다
  CHECK(pair_delivers("viz", "robot", 5.0, false, false));
  CHECK(!pair_delivers("viz", "robot", 1.0, true, false) && !pair_delivers("viz", "robot", 1.0, false, true));
  CHECK(pair_delivers("", "", 5.0, true, false));
  // 비밀키 없이 목록을 두거나 상대의 키를 적은 것 · 잘못된 키는 뜰 때 거절한다. 글에 비밀이 나오지 않는다
  const auto fails = [](const std::function<void(srf_engine::net::PeerNetworkOptions&)>& change) -> std::string {
    auto options = peer_server_options("weak");
    options.network.security = true;
    change(options.network);
    try {
      srf_engine::Context context(options);
      return {};
    } catch (const std::invalid_argument& error) {
      return error.what();
    }
  };
  CHECK(fails([](auto& n) { n.add_client("/.*/", public_key("viz")); }).find("비밀키가 없다") != std::string::npos);
  CHECK(fails([](auto& n) { n.add_server("127.0.0.1", 1, public_key("viz")); }).find("비밀키가 없다") != std::string::npos);
  CHECK(fails([](auto& n) { n.secret_key = secret_key("robot"), n.add_server("127.0.0.1", 1, "hunter2"); }).find("not a public key") != std::string::npos);
  const auto swapped = fails([](auto& n) { n.secret_key = secret_key("robot"), n.add_app("viz", secret_key("viz")); });
  CHECK(!swapped.empty() && swapped.find(secret_key("viz").substr(15, 12)) == std::string::npos);
}

namespace {
// 제어 프레임 하나를 보내고 서버가 연결을 끊는가
bool server_drops_after(const std::string& topic, const std::string& payload) {
  srf_engine::Context server(peer_server_options("versioned_robot"));
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(server.peer_network()->port());
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
  auto frame = std::make_shared<srf_engine::net::Frame>();
  frame->type = srf_engine::net::kFramePeerControl;
  frame->topic = topic;
  frame->kind = srf_engine::net::Kind::String;
  frame->payload.assign(payload.begin(), payload.end());
  CHECK(srf_engine::net::write_frames(fd, {frame}));
  // 서버가 끊으면 recv가 0(EOF) 또는 오류를 돌려준다. 그 전에 서버의 hello가 먼저 올 수 있으니 끝까지 읽는다.
  timeval timeout{2, 0};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  char buffer[512];
  ssize_t received = 1;
  while (received > 0) {
    received = ::recv(fd, buffer, sizeof(buffer), 0);
  }
  const bool dropped = received == 0 || (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK);
  ::close(fd);
  server.shutdown();
  return dropped;
}
}  // namespace

SRF_TEST(net_peer_rejects_peer_without_hello) {
  // hello 없이 바로 데이터를 보내면 연결을 끊는다 (조용히 잘못 해석하지 않는다).
  CHECK(server_drops_after("__discover", ""));
}

SRF_TEST(net_peer_rejects_hello_without_app_id) {
  CHECK(server_drops_after("__hello", "srf\nversion=" + std::to_string(srf_engine::net::kPeerProtocolVersion) + "\nauth=0\nname=no_id\npack=none"));
}

namespace {
int raw_connect(std::uint16_t port) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return ::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 ? fd : (::close(fd), -1);
}
// 서버가 seconds 안에 끊었나 (hello 는 읽고 버린다)
bool closed_within(int fd, int seconds) {
  timeval timeout{seconds, 0};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  char buffer[512];
  ssize_t received = 1;
  while (received > 0) received = ::recv(fd, buffer, sizeof(buffer), 0);
  return received == 0 || (errno != EAGAIN && errno != EWOULDBLOCK);
}
}  // namespace

SRF_TEST(net_peer_limits_unauthenticated_connections) {
  srf_engine::Context server(peer_server_options("guarded_robot"));
  const auto port = server.peer_network()->port();
  {  // 인증 전 큰 프레임 (1 MB 라고 적은 머리) → 바로 끊는다 (메모리를 먼저 잡지 않는다)
    const int fd = raw_connect(port);
    CHECK(fd >= 0);
    const std::uint8_t header[7] = {0x40, 0x42, 0x0F, 0x00, 0x01, 0x00, 0x00};
    CHECK(::send(fd, header, sizeof(header), 0) == static_cast<ssize_t>(sizeof(header)));
    CHECK(closed_within(fd, 2));
    ::close(fd);
  }
  {  // 핸드셰이크 중인 연결 16 개가 차 있으면 17 번째는 바로 닫는다, 그리고 5 초 안에 핸드셰이크를 안 하면 끊는다
    std::vector<int> idle;
    for (int i = 0; i < 16; ++i) idle.push_back(raw_connect(port));
    std::this_thread::sleep_for(300ms);
    const int extra = raw_connect(port);
    CHECK(closed_within(extra, 1));
    ::close(extra);
    CHECK(closed_within(idle.front(), 8));
    for (const int fd : idle) ::close(fd);
  }
  CHECK(pair_delivers("", "", 5.0));  // 보통 연결은 그대로
  server.shutdown();
}

SRF_TEST(net_peer_large_frames_are_fragmented_and_reassembled) {
  // 조각을 켜면(fragment_threshold) 128 KiB를 넘는 프레임은 64 KiB 조각으로 나가고 받는 쪽에서 원래대로 합쳐진다.
  auto server_options = peer_server_options("frag_robot");
  server_options.network.fragment_threshold = 128 * 1024;
  srf_engine::Context server(server_options);
  auto client_options = peer_client_options("frag_viz", server.peer_network()->port());
  client_options.network.fragment_threshold = 128 * 1024;
  srf_engine::Context client(client_options);
  std::atomic<bool> intact{false};
  std::atomic<int> commands{0};
  client.topics().subscribe<srf_engine::msgs::Image>("camera", [&](const srf_engine::msgs::Image& image) {
    bool ok = image.data.size() == 1536 * 1024;
    for (std::size_t i = 0; ok && i < image.data.size(); i += 4093) {
      ok = image.data[i] == static_cast<std::uint8_t>(i * 31);
    }
    intact = ok;
  }, srf_engine::QOS_KEEP_ALL);
  client.topics().subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist&) { ++commands; }, srf_engine::QOS_KEEP_ALL);
  srf_engine::msgs::Image image;
  image.data.resize(1536 * 1024);
  for (std::size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<std::uint8_t>(i * 31);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);  // 받으면 바로 끝
  while ((!intact.load() || commands.load() == 0) && std::chrono::steady_clock::now() < deadline) {
    server.topics().publish("camera", image, srf_engine::QOS_KEEP_ALL);
    server.topics().publish("cmd_vel", srf_engine::msgs::Twist{}, srf_engine::QOS_KEEP_ALL);  // 큰 프레임 사이에 끼어든다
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
    srf_engine::Context::Options options;
    options.network.security = false;
    options.network.name = name;
    options.network.host = "127.0.0.1";
    options.network.port = 0;
    options.network.announce = false;
    options.network.relay.enabled = true;
    return options;
  };
  for (const bool ring : {false, true}) {
    srf_engine::Context a(listen("a"));
    auto b_options = listen("b");
    b_options.network.servers = {"127.0.0.1:" + std::to_string(a.peer_network()->port())};
    srf_engine::Context b(b_options);
    auto c_options = listen("c");
    c_options.network.servers = {"127.0.0.1:" + std::to_string(b.peer_network()->port())};
    if (ring) c_options.network.servers.push_back("127.0.0.1:" + std::to_string(a.peer_network()->port()));
    srf_engine::Context c(c_options);
    std::atomic<int> got_a{0}, got_b{0}, got_c{0};
    a.topics().subscribe<srf_engine::msgs::String>("chatter", [&](const srf_engine::msgs::String&) { ++got_a; }, srf_engine::QOS_KEEP_ALL);
    b.topics().subscribe<srf_engine::msgs::String>("chatter", [&](const srf_engine::msgs::String&) { ++got_b; }, srf_engine::QOS_KEEP_ALL);
    c.topics().subscribe<srf_engine::msgs::String>("chatter", [&](const srf_engine::msgs::String&) { ++got_c; }, srf_engine::QOS_KEEP_ALL);
    // 연결이 다 서고 (고리면 셋 다 peer 둘) 구독 목록이 오가게 — 고정 1.5 s 는 바쁠 때 고리의 한 변이 아직 없어 중복이 0 으로 나왔다
    const std::size_t links = ring ? 2 : 1;
    const auto deadline_links = std::chrono::steady_clock::now() + 5s;
    while ((a.peer_network()->peer_endpoints().size() < links || b.peer_network()->peer_endpoints().size() < 2 ||
            c.peer_network()->peer_endpoints().size() < links) && std::chrono::steady_clock::now() < deadline_links)
      std::this_thread::sleep_for(20ms);
    std::this_thread::sleep_for(500ms);
    const auto duplicates = [&] {
      return a.peer_network()->duplicates_dropped() + b.peer_network()->duplicates_dropped() +
             c.peer_network()->duplicates_dropped();
    };
    for (int i = 0; i < 3; ++i) a.topics().publish("chatter", srf_engine::msgs::String{"m" + std::to_string(i)}, srf_engine::QOS_KEEP_ALL);
    // 느린 기계(TSAN)에서도 중계가 끝날 때까지 기다린다 (고정 대기 → 간헐 실패)
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while ((got_a.load() < 3 || got_b.load() < 3 || got_c.load() < 3 ) &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(50ms);
    }
    // The first copies dropped are not all of them: under load, copies taking the long way round the ring
    // are still in flight. Wait until the count stops changing, then check that it stays there.
    auto settled = duplicates();
    for (std::uint64_t last = ~std::uint64_t{0}; settled != last && std::chrono::steady_clock::now() < deadline;) {
      last = settled;
      std::this_thread::sleep_for(300ms);
      settled = duplicates();
    }
    std::this_thread::sleep_for(500ms);
    std::fprintf(stderr, "%s: a=%d b=%d c=%d duplicates=%llu\n", ring ? "ring" : "chain", got_a.load(), got_b.load(),
                 got_c.load(), static_cast<unsigned long long>(duplicates()));
    CHECK_EQ(3, got_a.load());  // 자기 발행 3 (되돌아온 것 없음)
    CHECK_EQ(3, got_b.load());
    CHECK_EQ(3, got_c.load());
    CHECK_EQ(settled, duplicates());  // 더 늘지 않는다 = 돌고 있지 않다
    CHECK_EQ(std::uint64_t{0}, settled);  // 고리여도 고른 길로 한 번만 간다: 버릴 사본이 없다
    c.shutdown();
    b.shutdown();
    a.shutdown();
  }
}

namespace {
srf_engine::Context::Options relay_options(const std::string& name, std::vector<std::uint16_t> servers = {}) {
  srf_engine::Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.host = "127.0.0.1";
  options.network.port = 0;
  options.network.announce = false;
  options.network.rpc_timeout_sec = 2.0;
  options.network.relay.enabled = true;
  for (const auto port : servers) options.network.servers.push_back("127.0.0.1:" + std::to_string(port));
  return options;
}
template <typename F>
bool eventually(F done, std::chrono::milliseconds limit = 5000ms) {
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!done() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(20ms);
  return done();
}
}  // namespace

// A ← B ← C: 가운데 B 에 구독자 · 서비스가 없어도 C 의 구독은 A 까지, 서비스 · 액션은 양쪽으로 B 를 거쳐 닿는다
SRF_TEST(net_peer_relays_subscriptions_services_and_actions_through_a_middle_peer) {
  register_test_action_codec();
  srf_engine::Context a(relay_options("relay_a"));
  srf_engine::Context b(relay_options("relay_b", {a.peer_network()->port()}));
  srf_engine::Context c(relay_options("relay_c", {b.peer_network()->port()}));
  std::atomic<int> c_got{0}, a_got{0};
  auto c_sub = c.topics().subscribe<srf_engine::msgs::String>("down", [&](const srf_engine::msgs::String&) { ++c_got; }, srf_engine::QOS_KEEP_ALL);
  auto a_sub = a.topics().subscribe<srf_engine::msgs::String>("up", [&](const srf_engine::msgs::String&) { ++a_got; }, srf_engine::QOS_KEEP_ALL);
  auto a_service = a.services().create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "a/echo", [](const srf_engine::msgs::SetBoolRequest& r) { return srf_engine::msgs::SetBoolResponse{r.data, "from a"}; });
  auto c_service = c.services().create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "c/echo", [](const srf_engine::msgs::SetBoolRequest& r) { return srf_engine::msgs::SetBoolResponse{r.data, "from c"}; });
  srf_engine::ActionServer<int, int, int> action_server(a, "test_action", [](srf_engine::ServerGoalHandle<int, int>& handle) {
    handle.publish_feedback(handle.goal() * 2);
    return handle.goal() + 1;
  });
  srf_engine::ActionClient<int, int, int> action_client(c, "test_action");  // 코덱은 A · C 만 안다 — B 는 디코드 없이 넘긴다
  // 구독 · 서비스 광고가 두 단계로 퍼질 때까지
  CHECK(eventually([&] {
    const auto at_c = c.peer_network()->remote_services(), at_a = a.peer_network()->remote_services();
    return std::count(at_c.begin(), at_c.end(), "a/echo") == 1 && std::count(at_a.begin(), at_a.end(), "c/echo") == 1;
  }));
  CHECK(eventually([&] {
    a.topics().publish("down", srf_engine::msgs::String{"x"}, srf_engine::QOS_KEEP_ALL);
    c.topics().publish("up", srf_engine::msgs::String{"y"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(30ms);
    return c_got.load() > 0 && a_got.load() > 0;
  }));
  // 한 번 발행은 한 번 (중계가 되풀이하지 않는다)
  const int before = c_got.load();
  a.topics().publish("down", srf_engine::msgs::String{"once"}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(before + 1, c_got.load());
  const auto from_a = c.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("a/echo", {true});
  CHECK_EQ(std::string("from a"), from_a.message);
  const auto from_c = a.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("c/echo", {false});
  CHECK_EQ(std::string("from c"), from_c.message);
  CHECK(!from_c.success);
  std::atomic<int> feedback{0};
  auto handle = action_client.send_goal(7, [&](const int& value) { feedback.store(value); });
  const auto result = handle->result(3.0);
  CHECK(result.status == srf_engine::GoalStatus::Succeeded);
  CHECK(result.result.has_value() && std::any_cast<int>(result.result) == 8);
  CHECK_EQ(14, feedback.load());
  action_client.shutdown();
  action_server.shutdown();
  c.shutdown();
  b.shutdown();
  a.shutdown();
}

// 고리 (A–B–C–A) 에서 서비스는 가장 가까운 길 하나로 한 번만 불린다, latched 는 늦게 붙은 쪽도 가운데를 거쳐 받는다
SRF_TEST(net_peer_relay_ring_calls_service_once_and_late_subscriber_gets_latched) {
  srf_engine::Context a(relay_options("ring_a"));
  srf_engine::Context b(relay_options("ring_b", {a.peer_network()->port()}));
  srf_engine::Context c(relay_options("ring_c", {b.peer_network()->port(), a.peer_network()->port()}));
  std::atomic<int> calls{0};
  auto service = c.services().create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "c/count", [&](const srf_engine::msgs::SetBoolRequest&) {
        ++calls;
        return srf_engine::msgs::SetBoolResponse{true, ""};
      });
  CHECK(eventually([&] {
    const auto at_b = b.peer_network()->remote_services();
    return std::count(at_b.begin(), at_b.end(), "c/count") == 1;
  }));
  std::this_thread::sleep_for(200ms);  // A 의 중계 광고도 B 에 닿게 (그래도 C 직접이 가깝다)
  for (int i = 0; i < 5; ++i) (void)b.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("c/count", {true});
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(5, calls.load());
  c.shutdown();
  b.shutdown();
  a.shutdown();

  // latched: A 가 먼저 발행, 한참 뒤 C 가 B 를 거쳐 구독
  srf_engine::Context la(relay_options("late_a"));
  srf_engine::Context lb(relay_options("late_b", {la.peer_network()->port()}));
  srf_engine::Context lc(relay_options("late_c", {lb.peer_network()->port()}));
  CHECK(eventually([&] { return !lc.peer_network()->peer_endpoints().empty() && lb.peer_network()->peer_endpoints().size() == 2; }));
  la.topics().publish("latched_map", srf_engine::msgs::String{"map"}, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(200ms);
  std::atomic<int> got{0};
  auto sub = lc.topics().subscribe<srf_engine::msgs::String>("latched_map", [&](const srf_engine::msgs::String& m) {
    if (m.data == "map") ++got;
  }, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return got.load() > 0; }));
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(1, got.load());
  lc.shutdown();
  lb.shutdown();
  la.shutdown();
}

// 공개키와 이름을 다 알아도 비밀키가 없으면 못 붙는다. 서버는 그것을 보이기 전에는 아무 답도 하지 않는다. hello 를 두 번 보내면 끊는다
SRF_TEST(net_peer_keys_resist_a_client_without_the_secret_and_repeated_hello) {
  auto server_options = relay_options("reflect_robot");
  server_options.network.secret_key = secret_key("robot");
  server_options.network.add_client("viz", public_key("viz"));
  srf_engine::Context server(server_options);
  const auto port = server.peer_network()->port();
  const auto control = [](int fd, const std::string& topic, const std::string& text) {
    auto frame = std::make_shared<srf_engine::net::Frame>();
    frame->type = srf_engine::net::kFramePeerControl;
    frame->topic = topic;
    frame->kind = srf_engine::net::Kind::String;
    frame->payload.assign(text.begin(), text.end());
    return srf_engine::net::write_frames(fd, {frame});
  };
  const std::string hello = "srf\nversion=" + std::to_string(srf_engine::net::kPeerProtocolVersion) + "\nauth=1\nname=viz\nid=1\npack=zstd\nencrypt=1\nkey=" + public_key("viz");
  for (const std::string& answer : {std::string(), std::string(48, '0'), std::string(96, '\0'), std::string(200, 'x')}) {
    const int fd = raw_connect(port);
    CHECK(fd >= 0 && control(fd, "__hello", hello) && control(fd, "__auth", answer));
    timeval timeout{2, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    srf_engine::net::FrameReader reader(fd);
    srf_engine::net::Frame frame;
    std::string answers;
    while (reader.read(frame)) answers += frame.topic + " ";
    CHECK_EQ(std::string("__hello "), answers);
    CHECK(closed_within(fd, 2));
    ::close(fd);
  }
  const int twice = raw_connect(port);
  CHECK(control(twice, "__hello", hello) && control(twice, "__hello", hello));
  CHECK(closed_within(twice, 2));
  ::close(twice);
  CHECK(server.peer_network()->peer_endpoints().empty());
  server.shutdown();
}

// 고리에서 구독을 끊으면 서로의 광고가 받쳐 남지 않고 사라진다 (그 뒤 발행은 아무 데로도 안 간다)
SRF_TEST(net_peer_ring_subscription_fades_after_unsubscribe) {
  srf_engine::Context a(relay_options("fade_a"));
  srf_engine::Context b(relay_options("fade_b", {a.peer_network()->port()}));
  srf_engine::Context c(relay_options("fade_c", {b.peer_network()->port(), a.peer_network()->port()}));
  std::atomic<int> got{0};
  {
    auto sub = c.topics().subscribe<srf_engine::msgs::String>("fade", [&](const srf_engine::msgs::String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
    CHECK(eventually([&] {
      a.topics().publish("fade", srf_engine::msgs::String{"x"}, srf_engine::QOS_KEEP_ALL);
      std::this_thread::sleep_for(30ms);
      return got.load() > 0;
    }));
    sub.cancel();  // 손잡이는 소멸해도 구독을 끊지 않는다 (명시적으로)
  }
  std::this_thread::sleep_for(1000ms);
  const auto traffic = [&] { return a.peer_network()->duplicates_dropped() + b.peer_network()->duplicates_dropped() + c.peer_network()->duplicates_dropped(); };
  const auto before = traffic();
  for (int i = 0; i < 20; ++i) a.topics().publish("fade", srf_engine::msgs::String{"y"}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(before, traffic());
  c.shutdown();
  b.shutdown();
  a.shutdown();
}

// viewer ← pak ← pa23 (pak 이 중계): 같은 이름 latched 를 둘이 한 번씩 내면, viewer 의 늦은 구독도 둘 다 (보낸 App 과 함께) 받아야 한다.
//   로컬 latched 기록이 토픽마다 depth 개만 두면 마지막에 온 App 의 값이 앞 App 의 값을 덮는다 (중계 재전송은 이미 본 (origin, seq) 라 버려진다)
SRF_TEST(net_peer_late_latched_subscriber_gets_each_relayed_apps_value) {
  using srf_engine::msgs::String;
  srf_engine::Context viewer(relay_options("lv_viewer"));
  srf_engine::Context pak(relay_options("lv_pak", {viewer.peer_network()->port()}));
  srf_engine::Context pa23(relay_options("lv_pa23", {pak.peer_network()->port()}));
  pak.topics().publish("lv/slam_status", String{"pak"}, srf_engine::QOS_LATCHED);
  pa23.topics().publish("lv/slam_status", String{"pa23"}, srf_engine::QOS_LATCHED);
  using Got = std::set<std::pair<std::string, std::uint64_t>>;
  const Got want{{"pak", pak.id()}, {"pa23", pa23.id()}};
  std::mutex mutex;
  Got first, late;
  const auto into = [&](Got& got) {
    return [&mutex, &got](const String& message) {
      std::lock_guard<std::mutex> lock(mutex);
      got.insert({message.data, srf_engine::net::message_origin().id});
    };
  };
  const auto read = [&](Got& got) {
    std::lock_guard<std::mutex> lock(mutex);
    return got;
  };
  auto s1 = viewer.topics().subscribe<String>("lv/slam_status", into(first), srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return read(first) == want; }));
  std::this_thread::sleep_for(200ms);
  // 화면 (패널) 을 나중에 연 것처럼 같은 토픽을 한 번 더 구독한다
  auto s2 = viewer.topics().subscribe<String>("lv/slam_status", into(late), srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return read(late) == want; }, 2000ms));
  CHECK(read(late) == want);
  pa23.shutdown();
  pak.shutdown();
  viewer.shutdown();
}

// 허브 (중계, 로봇 셋에 붙은 뷰어 --peer-port) 에 나중에 붙은 App 도 로봇마다의 latched 값을 다 받는다.
//   보내기 큐의 KEEP_LAST 를 토픽만으로 세면 허브가 다시 보내는 세 로봇의 slam_status 가 서로 밀어내 하나만 갔다
SRF_TEST(net_peer_hub_replays_each_robots_latched_value_to_a_late_app) {
  using srf_engine::msgs::String;
  std::vector<std::unique_ptr<srf_engine::Context>> robots;
  std::vector<std::uint16_t> ports;
  std::set<std::string> want;
  for (int i = 0; i < 3; ++i) {
    robots.push_back(std::make_unique<srf_engine::Context>(relay_options("hub_robot" + std::to_string(i))));
    robots.back()->topics().publish("hub/slam_status", String{"r" + std::to_string(i)}, srf_engine::QOS_LATCHED);
    ports.push_back(robots.back()->peer_network()->port());
    want.insert("r" + std::to_string(i));
  }
  srf_engine::Context hub(relay_options("hub_viewer", ports));
  std::mutex mutex;
  std::set<std::string> at_hub, late;
  auto s1 = hub.topics().subscribe<String>("hub/slam_status", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    at_hub.insert(m.data);
  }, srf_engine::QOS_LATCHED);
  CHECK((eventually([&] { std::lock_guard<std::mutex> lock(mutex); return at_hub == want; })));
  srf_engine::Context probe(relay_options("hub_probe", {hub.peer_network()->port()}));
  auto s2 = probe.topics().subscribe<String>("hub/slam_status", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    late.insert(m.data);
  }, srf_engine::QOS_LATCHED);
  CHECK((eventually([&] { std::lock_guard<std::mutex> lock(mutex); return late == want; }, 3000ms)));
  probe.shutdown();
  hub.shutdown();
  for (auto& robot : robots) robot->shutdown();
}

// App 40 개가 같은 latched 토픽을 내도 늦은 구독이 40 개 다 받는다 (App 수 상한 없음 — 메모리는 살아 있는 App 수 × depth)
SRF_TEST(net_peer_late_latched_subscriber_gets_all_40_apps) {
  using srf_engine::msgs::String;
  srf_engine::Context viewer(relay_options("many_viewer"));
  std::vector<std::unique_ptr<srf_engine::Context>> robots;
  std::set<std::string> want;
  for (int i = 0; i < 40; ++i) {
    auto options = relay_options("many_" + std::to_string(i), {viewer.peer_network()->port()});
    options.executor_threads = 1;
    robots.push_back(std::make_unique<srf_engine::Context>(options));
    robots.back()->topics().publish("many/status", String{std::to_string(i)}, srf_engine::QOS_LATCHED);
    want.insert(std::to_string(i));
  }
  std::mutex mutex;
  std::set<std::string> first, late;
  auto s1 = viewer.topics().subscribe<String>("many/status", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    first.insert(m.data);
  }, srf_engine::QOS_LATCHED);
  CHECK((eventually([&] { std::lock_guard<std::mutex> lock(mutex); return first == want; }, 10000ms)));
  auto s2 = viewer.topics().subscribe<String>("many/status", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    late.insert(m.data);
  }, srf_engine::QOS_LATCHED);
  CHECK((eventually([&] { std::lock_guard<std::mutex> lock(mutex); return late == want; }, 2000ms)));
  for (auto& robot : robots) robot->shutdown();
  viewer.shutdown();
}

// 끊긴 App 의 latched 값은 viewer 의 기록에서 사라진다 (중계로 온 App 도 — 중계가 __gone 으로 알린다).
//   같은 App 이 다른 길로 아직 붙어 있으면 지우지 않는다. 다시 붙은 App 은 새 값만 보인다
SRF_TEST(net_peer_forgets_latched_of_a_disconnected_app) {
  using srf_engine::msgs::String;
  using Got = std::set<std::pair<std::string, std::uint64_t>>;
  srf_engine::Context viewer(relay_options("gone_viewer"));
  auto pak = std::make_unique<srf_engine::Context>(relay_options("gone_pak", {viewer.peer_network()->port()}));
  // pa23 는 pak 을 거쳐서도, viewer 에 바로도 닿는다 (두 길)
  auto pa23 = std::make_unique<srf_engine::Context>(
      relay_options("gone_pa23", {pak->peer_network()->port(), viewer.peer_network()->port()}));
  // 셋째 로봇은 pak 을 거쳐서만 닿는다
  auto far = std::make_unique<srf_engine::Context>(relay_options("gone_far", {pak->peer_network()->port()}));
  const std::uint64_t pak_id = pak->id(), pa23_id = pa23->id(), far_id = far->id();
  std::mutex mutex;
  Got first;
  auto s1 = viewer.topics().subscribe<String>("gone/status", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    first.insert({m.data, srf_engine::net::message_origin().id});
  }, srf_engine::QOS_LATCHED);
  pak->topics().publish("gone/status", String{"pak"}, srf_engine::QOS_LATCHED);
  pa23->topics().publish("gone/status", String{"pa23"}, srf_engine::QOS_LATCHED);
  far->topics().publish("gone/status", String{"far"}, srf_engine::QOS_LATCHED);
  CHECK((eventually([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return first == Got{{"pak", pak_id}, {"pa23", pa23_id}, {"far", far_id}};
  })));
  // 늦은 구독이 지금 기록에서 받는 것
  const auto late = [&](const Got& want) {
    auto got = std::make_shared<Got>();
    auto got_mutex = std::make_shared<std::mutex>();
    auto sub = viewer.topics().subscribe<String>("gone/status", [got, got_mutex](const String& m) {
      std::lock_guard<std::mutex> lock(*got_mutex);
      got->insert({m.data, srf_engine::net::message_origin().id});
    }, srf_engine::QOS_LATCHED);
    eventually([&] { std::lock_guard<std::mutex> lock(*got_mutex); return *got == want; }, 1000ms);
    std::this_thread::sleep_for(100ms);
    std::lock_guard<std::mutex> lock(*got_mutex);
    return *got;
  };
  // far 가 pak 에서 끊긴다: viewer 는 pak 의 __gone 으로 안다
  far->shutdown();
  CHECK((eventually([&] { return late({{"pak", pak_id}, {"pa23", pa23_id}}) == Got{{"pak", pak_id}, {"pa23", pa23_id}}; })));
  // pak 이 끊긴다: pak 값은 사라지고, pa23 은 viewer 에 바로 붙어 있으니 남는다
  pak->shutdown();
  CHECK((eventually([&] { return late({{"pa23", pa23_id}}) == Got{{"pa23", pa23_id}}; })));
  std::this_thread::sleep_for(300ms);
  CHECK((late({{"pa23", pa23_id}}) == Got{{"pa23", pa23_id}}));
  // pa23 도 끊기면 아무것도 남지 않는다
  pa23->shutdown();
  CHECK((eventually([&] { return late({}).empty(); })));
  // 같은 이름으로 다시 켠 로봇: 새 값만
  auto again = std::make_unique<srf_engine::Context>(relay_options("gone_pa23", {viewer.peer_network()->port()}));
  again->topics().publish("gone/status", String{"pa23-new"}, srf_engine::QOS_LATCHED);
  const Got fresh{{"pa23-new", again->id()}};
  CHECK((eventually([&] { return late(fresh) == fresh; })));
  again->shutdown();
  viewer.shutdown();
}

// 같은 토픽을 두 App 이 내도 App (이름 · id) 으로 · 내용으로 골라 받는다 (중계를 거쳐도, 늦은 latched 구독도).
//   같은 이름의 서비스를 두 App 이 내도 골라 부른다. srf app graph 의 srf/apps/<id> 가 App 몫을 준다
SRF_TEST(net_peer_filters_subscriptions_and_calls_by_app) {
  using srf_engine::msgs::String;
  srf_engine::Context a(relay_options("flt_a"));
  srf_engine::Context b(relay_options("flt_b", {a.peer_network()->port()}));
  srf_engine::Context c(relay_options("flt_c", {b.peer_network()->port()}));
  auto who_a = a.services().create_service<String, String>("flt/who", [](const String&) { return String{"a"}; });
  auto who_c = c.services().create_service<String, String>("flt/who", [](const String&) { return String{"c"}; });
  std::mutex mutex;
  std::vector<std::string> from_a, kept, from_b;
  const auto into = [&](std::vector<std::string>& list) {
    return [&mutex, &list](const String& message) {
      std::lock_guard<std::mutex> lock(mutex);
      list.push_back(message.data);
    };
  };
  auto s1 = c.topics().subscribe<String>("flt/dup", into(from_a), srf_engine::QOS_KEEP_ALL, srf_engine::net::app_named("flt_a"));
  auto s2 = c.topics().subscribe<String>("flt/dup", into(kept), srf_engine::QOS_KEEP_ALL,
                                         [](const String& message) { return message.data.rfind("keep", 0) == 0; });
  auto s3 = c.topics().subscribe<String>("flt/dup", into(from_b), srf_engine::QOS_KEEP_ALL, srf_engine::net::app_id(b.id()));
  const auto count = [&](std::vector<std::string>& list) {
    std::lock_guard<std::mutex> lock(mutex);
    return list.size();
  };
  CHECK(eventually([&] {
    a.topics().publish("flt/dup", String{"warm"}, srf_engine::QOS_KEEP_ALL);
    b.topics().publish("flt/dup", String{"warm"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(30ms);
    return count(from_a) > 0 && count(from_b) > 0;
  }));
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK_EQ(std::size_t{0}, kept.size());  // warm 은 내용 필터에 걸린다
    from_a.clear();
    from_b.clear();
  }
  for (const char* text : {"keep-a", "x-a"}) a.topics().publish("flt/dup", String{text}, srf_engine::QOS_KEEP_ALL);
  for (const char* text : {"keep-b", "x-b"}) b.topics().publish("flt/dup", String{text}, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return count(from_a) == 2 && count(kept) == 2 && count(from_b) == 2; }));
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(mutex);
    std::sort(kept.begin(), kept.end());
    CHECK(from_a == (std::vector<std::string>{"keep-a", "x-a"}));
    CHECK(from_b == (std::vector<std::string>{"keep-b", "x-b"}));
    CHECK(kept == (std::vector<std::string>{"keep-a", "keep-b"}));
  }

  // latched: 처음 구독이 받아 둔 기록에서 늦은 구독이 App 으로 고른다 (기록이 보낸 App 을 기억한다)
  a.topics().publish("flt/map", String{"map-a"}, srf_engine::QOS_LATCHED);
  std::atomic<int> first{0};
  auto l1 = c.topics().subscribe<String>("flt/map", [&](const String&) { ++first; }, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return first.load() > 0; }));
  std::atomic<int> late_a{0}, late_b{0};
  auto l2 = c.topics().subscribe<String>("flt/map", [&](const String&) { ++late_a; }, srf_engine::QOS_LATCHED, srf_engine::net::app_named("flt_a"));
  auto l3 = c.topics().subscribe<String>("flt/map", [&](const String&) { ++late_b; }, srf_engine::QOS_LATCHED, srf_engine::net::app_named("flt_b"));
  CHECK(eventually([&] { return late_a.load() == 1; }));
  CHECK_EQ(0, late_b.load());

  // 같은 이름 서비스: 고른 App 으로 (중계를 거쳐도, 내 것이 있어도)
  const auto call = [](srf_engine::Context& from, const srf_engine::net::AppFilter& to) {
    return from.services().call<String, String>("flt/who", String{}, to).data;
  };
  CHECK(eventually([&] {
    try {
      return call(b, srf_engine::net::app_named("flt_c")) == "c" && call(c, srf_engine::net::app_named("flt_a")) == "a";
    } catch (const std::exception&) {
      return false;
    }
  }));
  CHECK_EQ(std::string("a"), call(b, srf_engine::net::app_id(a.id())));
  CHECK_EQ(std::string("c"), call(a, srf_engine::net::app_id(c.id())));
  CHECK_EQ(std::string("c"), call(c, {}));  // 고르지 않으면 내 것
  bool missing = false;
  try {
    (void)call(c, srf_engine::net::app_named("flt_nobody"));
  } catch (const srf_engine::ServiceNotFoundError&) {
    missing = true;
  }
  CHECK(missing);

  // srf/apps 토픽: 각 App 이 자기 소개를 낸다 (중계로 c 에 a 의 것도)
  std::atomic<bool> heard_a{false};
  auto apps = c.topics().subscribe<String>("srf/apps", [&](const String& message) {
    const auto json = srf_engine::Json::parse(message.data);
    if (json && (*json)["app"].as_string() == "flt_a" && (*json)["links"].is_array()) heard_a = true;
  });
  CHECK(eventually([&] { return heard_a.load(); }));

  // srf app graph: c 에서 a 의 몫을 (b 를 거쳐) 부른다
  char id[17];
  std::snprintf(id, sizeof(id), "%016llx", static_cast<unsigned long long>(a.id()));
  const auto graph = srf_engine::Json::parse(
      c.services().call<srf_engine::msgs::Empty, String>(std::string("srf/apps/") + id, {}).data);
  CHECK(graph.has_value());
  if (graph) {
    CHECK_EQ(std::string("flt_a"), (*graph)["app"].as_string());
    CHECK_EQ(std::size_t{1}, (*graph)["links"].as_array().size());
    CHECK_EQ(std::string("flt_b"), (*graph)["links"].as_array()[0]["app"].as_string());
    CHECK_EQ(std::string("in"), (*graph)["links"].as_array()[0]["dir"].as_string());
    // 2 초마다 잰 왕복 지연 (loopback 이라 작다) — srf/apps 를 한 번 들었으면 한 번은 쟀다
    const double rtt = (*graph)["links"].as_array()[0]["rtt_ms"].as_double(-1.0);
    CHECK(rtt >= 0.0 && rtt < 1000.0);
    bool publishes = false;
    for (const auto& topic : (*graph)["publishes"].as_array()) publishes |= topic.as_string() == "flt/dup";
    CHECK(publishes);
  }
  c.shutdown();
  b.shutdown();
  a.shutdown();
}

SRF_TEST(net_message_origin_names_the_sending_app) {
  srf_engine::Context server(peer_server_options("origin_robot"));
  srf_engine::Context client(peer_client_options("origin_viz", server.peer_network()->port()));
  CHECK(server.id() != 0);
  CHECK(server.id() != client.id());
  CHECK_EQ(std::string("origin_viz"), client.name());  // network.name 만 줘도 App 이름이 된다

  std::mutex mutex;
  std::optional<srf_engine::net::MessageOrigin> from_peer, from_self, from_call;
  auto subscription = server.topics().subscribe<srf_engine::msgs::String>(
      "origin_test",
      [&](const srf_engine::msgs::String& message) {
        std::lock_guard<std::mutex> lock(mutex);
        (message.data == "peer" ? from_peer : from_self) = srf_engine::net::message_origin();
      },
      srf_engine::QOS_KEEP_ALL);
  auto service = server.services().create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "origin_test/call", [&](const srf_engine::msgs::SetBoolRequest&) {
        std::lock_guard<std::mutex> lock(mutex);
        from_call = srf_engine::net::message_origin();
        return srf_engine::msgs::SetBoolResponse{true, ""};
      });

  const auto deadline = std::chrono::steady_clock::now() + 5s;
  const auto got_peer = [&] {
    std::lock_guard<std::mutex> lock(mutex);
    return from_peer.has_value();
  };
  while (!got_peer() && std::chrono::steady_clock::now() < deadline) {
    client.topics().publish("origin_test", srf_engine::msgs::String{"peer"});
    std::this_thread::sleep_for(50ms);
  }
  server.topics().publish("origin_test", srf_engine::msgs::String{"self"});
  (void)client.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "origin_test/call", srf_engine::msgs::SetBoolRequest{true});
  std::this_thread::sleep_for(100ms);

  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(from_peer.has_value() && from_peer->remote());
    CHECK(from_peer && from_peer->id == client.id());
    CHECK(from_peer && from_peer->name == "origin_viz");
    CHECK(from_self.has_value() && !from_self->remote());  // 같은 App 안에서 발행 → 0
    CHECK(from_call && from_call->id == client.id());       // 서비스 핸들러도 부른 App 을 안다
  }
  CHECK(!srf_engine::net::message_origin().remote());  // 콜백 밖
  bool listed = false;
  for (const auto& peer : server.peer_network()->peers()) {
    listed = listed || (peer.id == client.id() && peer.name == "origin_viz");
  }
  CHECK(listed);
  client.shutdown();
  server.shutdown();
}

// goal 손잡이가 보낸 App 을 안다: 다른 App 이 보낸 goal = 그 App 의 id (peers() 의 id 와 같다), 이 App 안에서 보낸 goal = 0
SRF_TEST(net_action_goal_handle_knows_the_sending_app) {
  register_test_action_codec();
  srf_engine::Context server(peer_server_options("goal_origin_robot"));
  srf_engine::Context client(peer_client_options("goal_origin_viz", server.peer_network()->port()));
  std::atomic<std::uint64_t> seen{~std::uint64_t{0}};
  std::atomic<bool> same{false};
  srf_engine::ActionServer<int, int, int> action_server(server, "test_action", [&](srf_engine::ServerGoalHandle<int, int>& handle) {
    seen.store(handle.origin());
    const auto from = srf_engine::net::message_origin();  // 실행 중에도 같은 App (이름까지)
    same.store(from.id == handle.origin() && from.name == (from.remote() ? "goal_origin_viz" : ""));
    return handle.goal();
  });
  srf_engine::ActionClient<int, int, int> remote(client, "test_action");
  srf_engine::ActionClient<int, int, int> local(server, "test_action");
  CHECK(eventually([&] {
    const auto services = client.peer_network()->remote_services();
    return std::count(services.begin(), services.end(), "test_action/send_goal") == 1;
  }));

  CHECK(remote.send_goal(1)->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(seen.load() == client.id());
  CHECK(same.exchange(false));
  bool listed = false;
  for (const auto& peer : server.peer_network()->peers()) listed = listed || peer.id == seen.load();
  CHECK(listed);
  CHECK(local.send_goal(2)->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(seen.load() == 0);
  CHECK(same.load());

  remote.shutdown();
  local.shutdown();
  action_server.shutdown();
  client.shutdown();
  server.shutdown();
}

// goal 을 받은 App 이 끊기면 기다림이 바로 끝난다 (Unknown). 다시 붙으면 새 goal 을 보낸다 — 직접 붙었을 때 · 가운데 App 을 거칠 때
SRF_TEST(net_action_goal_ends_as_unknown_when_the_server_is_lost_and_a_new_goal_works) {
  register_test_action_codec();
  for (const bool relayed : {false, true}) {
    auto hub_options = peer_server_options("lost_hub");
    hub_options.network.relay.enabled = true;
    auto hub = std::make_unique<srf_engine::Context>(hub_options);
    const auto run_until_cancel = [](srf_engine::ServerGoalHandle<int, int>& handle) {
      while (handle.goal() == 0 && !handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      return handle.goal();
    };
    const auto start_robot = [&](std::uint16_t port) {
      auto options = relayed ? peer_client_options("lost_robot", hub->peer_network()->port()) : peer_server_options("lost_robot");
      if (!relayed) options.network.port = port;
      return std::make_unique<srf_engine::Context>(options);
    };
    auto robot = start_robot(0);
    const auto port = robot->peer_network()->port();
    auto server = std::make_unique<srf_engine::ActionServer<int, int, int>>(*robot, "test_action", run_until_cancel);
    srf_engine::Context viz(peer_client_options("lost_viz", relayed ? hub->peer_network()->port() : port));
    srf_engine::ActionClient<int, int, int> client(viz, "test_action");
    const auto ready = [&] {
      const auto services = viz.peer_network()->remote_services();
      return std::count(services.begin(), services.end(), "test_action/send_goal") == 1;
    };
    CHECK(eventually(ready));

    const auto waiting = client.send_goal(0);
    CHECK(waiting->accepted());
    CHECK(waiting->result(0.3).status == srf_engine::GoalStatus::Accepted);  // 가는 중
    robot->peer_network()->shutdown();                                          // 연결만 끊긴다 — goal 은 로봇에서 계속된다
    CHECK(waiting->result(5.0).status == srf_engine::GoalStatus::Unknown);
    server.reset();
    robot.reset();

    robot = start_robot(port);  // 다시 붙었다
    server = std::make_unique<srf_engine::ActionServer<int, int, int>>(*robot, "test_action", run_until_cancel);
    CHECK(eventually(ready));
    CHECK(client.send_goal(7)->result(3.0).status == srf_engine::GoalStatus::Succeeded);
    client.shutdown();
    server.reset();
  }
}

// 실제 구성: 로봇들이 가운데 viz (서버) 로 접속한다. 고른 로봇만 받고, viz 가 다른 로봇에게 되넘기지 않는다
SRF_TEST(net_publish_to_reaches_only_the_chosen_app_when_robots_connect_to_the_server) {
  using srf_engine::msgs::String;
  srf_engine::Context v(relay_options("pubsrv_viz"));
  const auto port = v.peer_network()->port();
  srf_engine::Context r1(relay_options("pubsrv_r1", {port}));
  srf_engine::Context r2(relay_options("pubsrv_r2", {port}));
  std::atomic<int> got1{0}, got2{0};
  auto s1 = r1.topics().subscribe<String>("pubsrv/cmd", [&](const String&) { ++got1; }, srf_engine::QOS_KEEP_ALL);
  auto s2 = r2.topics().subscribe<String>("pubsrv/cmd", [&](const String&) { ++got2; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] {
    v.topics().publish("pubsrv/cmd", String{"warm"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(30ms);
    return got1 > 0 && got2 > 0;
  }));
  std::this_thread::sleep_for(200ms);
  got1 = 0;
  got2 = 0;
  for (int i = 0; i < 3; ++i) v.topics().publish("pubsrv/cmd", String{"only-1"}, srf_engine::QOS_KEEP_ALL, srf_engine::net::app_named("pubsrv_r1"));
  CHECK(eventually([&] { return got1 == 3; }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(3, got1.load());
  CHECK_EQ(0, got2.load());
}

// 가운데 App (viz) 이 relay=false 면 붙은 로봇끼리 토픽이 넘어가지 않는다 (relay=true 면 넘어간다). 기본은 끔
static int robot_b_hears_robot_a(bool relay) {
  using srf_engine::msgs::String;
  auto hub_options = relay_options("relay_hub");
  hub_options.network.relay.enabled = relay;
  srf_engine::Context hub(hub_options);
  const auto port = hub.peer_network()->port();
  srf_engine::Context a(relay_options("relay_a", {port}));
  srf_engine::Context b(relay_options("relay_b", {port}));
  std::atomic<int> got{0};
  auto sub = b.topics().subscribe<String>("relay/cmd_vel", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  for (int i = 0; i < 40; ++i) {  // 구독이 퍼질 시간을 준다
    a.topics().publish("relay/cmd_vel", String{"x"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(25ms);
  }
  std::this_thread::sleep_for(200ms);
  return got.load();
}

SRF_TEST(net_relay_false_keeps_robots_from_hearing_each_other_through_the_hub) {
  CHECK(!srf_engine::net::PeerNetworkOptions{}.relay.enabled);
  CHECK(robot_b_hears_robot_a(true) > 0);
  CHECK_EQ(0, robot_b_hears_robot_a(false));
}

// PublishTargetScope 안의 서비스 호출은 (대상을 따로 안 줘도) 그 App 의 서비스로 간다 — 같은 이름을 로봇 둘이 제공해도
SRF_TEST(net_service_call_in_target_scope_reaches_the_chosen_app) {
  using srf_engine::msgs::String;
  srf_engine::Context hub(relay_options("callscope_hub"));
  const auto port = hub.peer_network()->port();
  srf_engine::Context a(relay_options("callscope_a", {port}));
  srf_engine::Context b(relay_options("callscope_b", {port}));
  auto sa = a.services().create_service<String, String>("callscope/who", [](const String&) { return String{"a"}; });
  auto sb = b.services().create_service<String, String>("callscope/who", [](const String&) { return String{"b"}; });
  const auto who = [&](const std::string& app) {
    const srf_engine::net::detail::PublishTargetScope scope(srf_engine::net::app_named(app));
    return hub.services().call<String, String>("callscope/who", String{}).data;
  };
  CHECK(eventually([&] { try { return who("callscope_a") == "a" && who("callscope_b") == "b"; } catch (const std::exception&) { return false; } }));
  for (int i = 0; i < 5; ++i) {
    CHECK_EQ(std::string("a"), who("callscope_a"));
    CHECK_EQ(std::string("b"), who("callscope_b"));
  }
}

SRF_TEST(net_publish_to_reaches_only_the_chosen_app) {
  using srf_engine::msgs::String;
  srf_engine::Context r1(relay_options("pubto_r1"));
  srf_engine::Context r2(relay_options("pubto_r2"));
  srf_engine::Context v(relay_options("pubto_viz", {r1.peer_network()->port(), r2.peer_network()->port()}));
  std::atomic<int> got1{0}, got2{0};
  auto s1 = r1.topics().subscribe<String>("pubto/cmd", [&](const String&) { ++got1; }, srf_engine::QOS_KEEP_ALL);
  auto s2 = r2.topics().subscribe<String>("pubto/cmd", [&](const String&) { ++got2; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] {  // 둘 다 구독이 알려질 때까지 (대상 없이)
    v.topics().publish("pubto/cmd", String{"warm"}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(30ms);
    return got1 > 0 && got2 > 0;
  }));
  std::this_thread::sleep_for(200ms);
  got1 = 0;
  got2 = 0;
  for (int i = 0; i < 3; ++i) v.topics().publish("pubto/cmd", String{"only-1"}, srf_engine::QOS_KEEP_ALL, srf_engine::net::app_named("pubto_r1"));
  v.topics().publish("pubto/cmd", String{"only-2"}, srf_engine::QOS_KEEP_ALL, srf_engine::net::app_id(r2.id()));
  CHECK(eventually([&] { return got1 == 3 && got2 == 1; }));
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(3, got1.load());
  CHECK_EQ(1, got2.load());
}

namespace {
// 시스템 시계가 shift 초 어긋난 PC 흉내 (실시간으로 흐른다)
class ShiftedTime final : public srf_engine::TimeSource {
 public:
  explicit ShiftedTime(double shift) : shift_(shift) {}
  [[nodiscard]] double now() const override { return system_.now() + shift_.load(); }
  [[nodiscard]] double monotonic() const override { return system_.monotonic(); }
  [[nodiscard]] bool realtime() const override { return true; }
  void set_shift(double shift) { shift_ = shift; }

 private:
  srf_engine::SystemTimeSource system_;
  std::atomic<double> shift_;
};

std::optional<srf_engine::net::ClockOffset> clock_of(srf_engine::Context& context, const srf_engine::Context& other) {
  for (const auto& clock : context.peer_network()->clocks())
    if (clock.id == other.id()) return clock;
  return std::nullopt;
}
}  // namespace

SRF_TEST(clock_filter_trusts_the_shortest_round_trip) {
  srf_engine::net::ClockFilter filter;
  CHECK(!filter.best(0.0));
  double truth = 1.2, mine = 0.0;  // 상대 시계가 1.2 초 앞선다. mine: 내 시계 − 단조 시각
  const auto exchange = [&](double at, double go, double back) { const double t0 = at - go - back + mine; filter.add(t0, t0 + go + truth, t0 + go + truth, at + mine, at); };
  const auto right = [&](double at) { return std::abs(filter.best(at)->offset - truth) <= filter.best(at)->uncertainty + 1e-9; };
  exchange(100.0, 0.500, 0.002);  // 가는 길만 0.5 초 밀렸다: 차이가 0.25 초 틀리지만 불확실도 안
  CHECK_NEAR(1.449, filter.best(100.0)->offset, 1e-6);
  CHECK(right(100.0));
  exchange(102.0, 0.002, 0.500);  // 이번에는 오는 길만: 두 표본의 안 밀린 쪽끼리 겹친다
  CHECK_NEAR(0.0021, filter.best(102.0)->uncertainty, 1e-6);
  for (int i = 0; i < 300; ++i) exchange(104.0 + 2 * i, 3.0, 0.002);  // 10 분을 밀려도 밀리기 전에 잰 것을 쓴다 (나이만큼 덜 믿고)
  CHECK(right(704.0));
  CHECK(filter.best(704.0)->uncertainty < 0.035);
  // 내 시계를 1 초 앞으로 맞췄다. 연결은 아직 밀려 있다
  mine += 1.0, truth -= 1.0;
  exchange(706.0, 3.0, 0.002);
  CHECK(right(706.0));
  CHECK(filter.best(706.0)->uncertainty < 0.035);
  // 상대 시계가 뒤로 0.5 초 뛰었다: 안 밀린 쪽의 끝과 어긋난다. 옛것을 버린다
  truth -= 0.5;
  exchange(708.0, 0.002, 3.0);
  CHECK(right(708.0));
  truth += 0.5;  // 앞으로: 밀린 쪽의 늦음 (3 초) 보다 작아 모르다가, 밀린 것이 풀리면 안다
  exchange(710.0, 0.002, 0.002);
  CHECK(right(710.0));
  CHECK_NEAR(0.002, filter.best(710.0)->uncertainty, 1e-6);
  filter.add(712.0, 712.0, 712.0, 711.0, 712.0);  // 재는 사이 내 시계가 뒤로 뛰었다: 그 표본은 버린다
  CHECK(right(712.0));
}

SRF_TEST(net_clock_offsets_of_direct_and_relayed_apps) {
  // a (+1.2 초) – hub – b (−0.3 초), 시뮬 시간 App 하나
  const auto options = [](const std::string& name, std::shared_ptr<srf_engine::TimeSource> time, std::vector<std::uint16_t> servers = {}) {
    auto out = relay_options(name, std::move(servers));
    out.time_source = std::move(time);
    return out;
  };
  srf_engine::Context hub(relay_options("clock_hub"));
  const auto port = hub.peer_network()->port();
  auto shifted = std::make_shared<ShiftedTime>(1.2);
  srf_engine::Context a(options("clock_a", shifted, {port}));
  srf_engine::Context b(options("clock_b", std::make_shared<ShiftedTime>(-0.3), {port}));
  srf_engine::Context sim(options("clock_sim", std::make_shared<srf_engine::SimulatedTimeSource>(5.0), {port}));
  std::mutex mutex;
  srf_engine::msgs::DiagnosticStatus status;
  auto health = hub.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& message) {
    if (srf_engine::net::message_origin().remote()) return;  // hub 자신의 것만
    std::lock_guard<std::mutex> lock(mutex);
    if (message.status[0].name == "network/clock") status = message.status[0];
  });
  const auto good = [](const std::optional<srf_engine::net::ClockOffset>& clock) { return clock && clock->uncertainty < 0.05; };  // 바쁘면 첫 표본이 늦다: 좋은 것이 올 때까지
  CHECK(eventually([&] { return good(clock_of(hub, a)) && good(clock_of(hub, b)) && clock_of(hub, sim) && good(clock_of(a, b)) && good(clock_of(b, a)) && clock_of(a, sim) && good(clock_of(a, hub)); }, 8000ms));
  const auto check = [](const std::optional<srf_engine::net::ClockOffset>& clock, double truth, int hops) {
    if (!clock) return CHECK(clock.has_value());
    CHECK(!clock->simulated && clock->off);
    CHECK_EQ(hops, clock->hops);
    CHECK_NEAR(truth, clock->offset, clock->uncertainty + 1e-3);
    CHECK(clock->uncertainty < 0.05);
  };
  check(clock_of(hub, a), 1.2, 0);
  check(clock_of(hub, b), -0.3, 0);
  check(clock_of(a, hub), -1.2, 0);
  check(clock_of(a, b), -1.5, 1);  // 연결마다의 차이를 더한다
  check(clock_of(b, a), 1.5, 1);
  CHECK(clock_of(hub, sim)->simulated && !clock_of(hub, sim)->off);
  CHECK_EQ(std::string("simulated time"), srf_engine::net::to_string(*clock_of(a, sim)));
  CHECK(sim.peer_network()->clocks().empty());  // 시뮬 시간은 견줄 것이 없다
  const bool told = eventually([&] {
    std::lock_guard<std::mutex> lock(mutex);
    const auto at = status.message.find("clock_a +");
    const double shown = at == std::string::npos ? 0.0 : std::strtod(status.message.c_str() + at + 9, nullptr);  // 늦은 표본이면 몇십 ms 어긋난다
    return status.level == 1 && status.message.find("chrony") != std::string::npos && shown > 1.0 && shown < 1.4;
  });
  CHECK(told);
  if (!told) {
    std::lock_guard<std::mutex> lock(mutex);
    std::printf("보인 글: %s\n", status.message.c_str());
  }
  // srf/apps 의 자기 몫에도 같은 값
  char id[17];
  std::snprintf(id, sizeof(id), "%016llx", static_cast<unsigned long long>(hub.id()));
  const auto graph = srf_engine::Json::parse(hub.services().call<srf_engine::msgs::Empty, srf_engine::msgs::String>(std::string("srf/apps/") + id, {}).data);
  CHECK(graph && (*graph)["clocks"].as_array().size() == 3);
  // 시계를 맞추면 (chrony) 몇 초 안에 따라온다, 끊기면 목록에서 빠진다
  shifted->set_shift(0.0);
  CHECK(eventually([&] { const auto clock = clock_of(hub, a); return clock && std::abs(clock->offset) < 0.05 && !clock->off; }, 8000ms));
  b.shutdown();
  CHECK(eventually([&] { return !clock_of(hub, b) && !clock_of(a, b); }, 12000ms));
}

// 노드가 QoS 의 depth 보다 많아도, 줄이 밀린 채로 나가도 마찬가지다
SRF_TEST(net_diagnostics_forget_every_node_of_a_big_app_that_left) {
  srf_engine::Context robot(relay_options("robot"));
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(robot, "aggregator", {{"period", 0.05}, {"stale_timeout", 0.5}, {"node_diagnostics_period", 0.0}});
  std::mutex mutex;
  std::set<std::string> now;
  auto s = robot.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics_agg", [&](const srf_engine::msgs::DiagnosticArray& array) {
    std::lock_guard<std::mutex> lock(mutex);
    now.clear();
    for (const auto& status : array.status) if (status.name.rfind("/Nodes/node/viz", 0) == 0) now.insert(status.name);
  });
  const auto count = [&] { std::lock_guard<std::mutex> lock(mutex); return now.size(); };
  auto busy = robot.topics().subscribe<srf_engine::msgs::String>("busy", [](const srf_engine::msgs::String&) {});
  srf_engine::Context viz(relay_options("viz", {robot.peer_network()->port()}));
  std::vector<std::unique_ptr<srf_engine::Node>> nodes;
  for (int n = 0; n < 40; ++n) nodes.push_back(std::make_unique<srf_engine::Node>(viz, "viz" + std::to_string(n), std::map<std::string, srf_engine::ParamValue>{{"node_diagnostics_period", 0.2}}));
  CHECK(eventually([&] { return count() == 40; }, 20000ms));
  for (std::size_t n = 0; n < nodes.size(); ++n) {  // 노드가 직접 내는 것은 기본 depth (10) 다
    srf_engine::msgs::DiagnosticArray array;
    array.status.push_back({0, "node/viz" + std::to_string(n), "ok", "", {}});
    nodes[n]->publish("diagnostics", std::move(array));
  }
  nodes.front()->publish("busy", srf_engine::msgs::String{std::string(4000000, 'x')});  // 줄에 큰 것이 있는 채로 나간다
  viz.shutdown();
  CHECK(eventually([&] { return count() == 0; }, 5000ms));
}

// 정상으로 나간 App 의 노드는 다른 App 의 진단에 STALE 로 남지 않는다 (노드가 App 의 것이든 · App 보다 먼저 사라지든)
SRF_TEST(net_diagnostics_forget_an_app_that_left_normally) {
  srf_engine::Context robot(relay_options("robot"));
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(robot, "aggregator", {{"period", 0.05}, {"stale_timeout", 0.5}, {"node_diagnostics_period", 0.0}});
  std::mutex mutex;
  std::set<std::string> now, ever;
  auto s = robot.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics_agg", [&](const srf_engine::msgs::DiagnosticArray& array) {
    std::lock_guard<std::mutex> lock(mutex);
    now.clear();
    for (const auto& status : array.status) if (status.name.rfind("/Nodes/node/viz", 0) == 0) now.insert(status.name), ever.insert(status.name);
  });
  std::size_t made = 0;
  for (int i = 0; i < 20; ++i) {
    srf_engine::Context viz(relay_options("viz", {robot.peer_network()->port()}));
    std::vector<std::unique_ptr<srf_engine::Node>> nodes;
    for (int n = 0; n < 5; ++n, ++made) nodes.push_back(std::make_unique<srf_engine::Node>(viz, "viz" + std::to_string(made), std::map<std::string, srf_engine::ParamValue>{{"node_diagnostics_period", 0.2}}));
    auto cloud = nodes.front()->create_wall_timer(0.001, [&] { nodes.front()->publish("busy", srf_engine::msgs::String{std::string(200000, 'x')}); });  // 나가는 순간에도 보내고 있다
    auto busy = robot.topics().subscribe<srf_engine::msgs::String>("busy", [](const srf_engine::msgs::String&) {});
    CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return ever.size() == made; }));
    if (i % 2 == 0) viz.shutdown();
    nodes.clear();
  }
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return now.empty(); }, 20000ms));
}

// 나간 App 이 이미 보낸 것은 콜백까지 간다 (나간다는 마지막 말이 거기 있다). 마지막 말이 사라지던 길 셋:
// 1. 서버에 붙어 있는 스레드가 꺼지는 것을 보고 큐를 기다리지 않고 닫았다
SRF_TEST(net_leaving_sends_what_is_queued) {
  auto options = relay_options("robot");
  options.executor_threads = 0;  // 콜백이 읽기 스레드에서: 콜백이 도는 동안 안 읽는다
  srf_engine::Context robot(options);
  std::atomic<int> got{0};
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("out", [&](const srf_engine::msgs::String& text) {
    if (++got == 1) std::this_thread::sleep_for(300ms);
    if (text.data == "last") got = 1000;
  }, srf_engine::QOS_KEEP_ALL);
  auto leaving = relay_options("viz", {robot.peer_network()->port()});
  leaving.network.compression_level = 0;  // 크기 그대로
  srf_engine::Context viz(leaving);
  auto out = viz.topics().create_publisher<srf_engine::msgs::String>("out", srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return out.get_subscription_count() > 0; }));
  for (int i = 0; i < 30; ++i) out.publish(srf_engine::msgs::String{std::string(1'000'000, 'x')});  // 커널 버퍼보다 많다: 큐에 남는다
  out.publish(srf_engine::msgs::String{"last"});
  viz.shutdown();
  CHECK(eventually([&] { return got == 1000; }));
}

// 2. 받는 쪽이 나간 App 에게 보내다 실패하면, 이미 와 있는 것을 안 읽고 닫았다
SRF_TEST(net_a_failed_send_does_not_lose_what_has_arrived) {
  auto options = relay_options("robot");
  options.executor_threads = 0;
  srf_engine::Context robot(options);
  std::atomic<bool> reading{false}, failed{false}, last{false};
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("out", [&](const srf_engine::msgs::String& text) {
    if (text.data == "first")
      for (reading = true; !failed;) std::this_thread::sleep_for(5ms);  // 아래의 보내기가 다 실패할 때까지 콜백에 있는다
    if (text.data == "last") last = true;
  }, srf_engine::QOS_KEEP_ALL);
  auto viz = std::make_unique<srf_engine::Context>(relay_options("viz", {robot.peer_network()->port()}));
  auto v = viz->topics().subscribe<srf_engine::msgs::String>("in", [](const srf_engine::msgs::String&) {});
  auto out = viz->topics().create_publisher<srf_engine::msgs::String>("out", srf_engine::QOS_KEEP_ALL);
  auto in = robot.topics().create_publisher<srf_engine::msgs::String>("in");
  CHECK(eventually([&] { return out.get_subscription_count() > 0 && in.get_subscription_count() > 0; }));
  out.publish(srf_engine::msgs::String{"first"});
  CHECK(eventually([&] { return reading.load(); }));
  out.publish(srf_engine::msgs::String{"last"});
  viz.reset();  // 로봇은 아직 "first" 의 콜백에 있다
  for (int i = 0; i < 20; ++i) in.publish(srf_engine::msgs::String{"x"}), std::this_thread::sleep_for(10ms);  // 나간 App 에게: 실패한다
  CHECK(!last);
  failed = true;
  CHECK(eventually([&] { return last.load(); }));
}

// 3. 끊긴 App 의 것을 구독 큐에서 지웠다. 콜백이 느려도 떠난 App 의 이름은 남지 않는다
SRF_TEST(net_slow_callbacks_still_get_what_a_gone_app_sent) {
  auto options = relay_options("robot");
  options.executor_threads = 2;  // 콜백이 읽기 스레드 밖에서: 끊긴 것을 콜백보다 먼저 안다
  srf_engine::Context robot(options);
  std::mutex mutex;
  std::string got;
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("out", [&](const srf_engine::msgs::String& text) {
    std::this_thread::sleep_for(150ms);
    std::lock_guard<std::mutex> lock(mutex);
    got += text.data;
  }, srf_engine::QOS_KEEP_ALL);
  std::atomic<bool> gone{false};
  const auto listener = robot.topics().on_origin_gone([&](std::uint64_t) { gone = true; });
  auto viz = std::make_unique<srf_engine::Context>(relay_options("viz", {robot.peer_network()->port()}));
  auto out = viz->topics().create_publisher<srf_engine::msgs::String>("out", srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return out.get_subscription_count() > 0; }));
  for (const char* text : {"1", "2", "3", "4", "5"}) out.publish(srf_engine::msgs::String{text});
  viz.reset();
  CHECK(eventually([&] { return gone.load(); }));
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return got == "12345"; }));
}

// 큐가 가득 차 기다리던 발행은 상대가 나가면 곧 풀린다 (읽기 스레드의 콜백이 기다리고 있어도)
SRF_TEST(net_a_publisher_waiting_for_space_is_released_when_the_other_app_leaves) {
  auto options = relay_options("robot");
  options.executor_threads = 0;
  options.network.compression_level = 0;
  srf_engine::Context robot(options);
  std::atomic<bool> started{false}, done{false};
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("go", [&](const srf_engine::msgs::String&) {
    started = true;
    for (int i = 0; i < 100; ++i) robot.topics().publish("out", srf_engine::msgs::String{std::string(1'000'000, 'x')}, srf_engine::QOS_KEEP_ALL);  // 큐 (64 MB) 보다 많다
    done = true;
  });
  SlowLink link(robot.peer_network()->port(), 5'000'000);
  srf_engine::Context viz(relay_options("viz", {link.port}));
  auto v = viz.topics().subscribe<srf_engine::msgs::String>("out", [](const srf_engine::msgs::String&) {}, srf_engine::QOS_KEEP_ALL);
  auto go = viz.topics().create_publisher<srf_engine::msgs::String>("go");
  auto out = robot.topics().create_publisher<srf_engine::msgs::String>("out", srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return go.get_subscription_count() > 0 && out.get_subscription_count() > 0; }));
  go.publish(srf_engine::msgs::String{"go"});
  CHECK(eventually([&] { return started.load(); }));
  std::this_thread::sleep_for(500ms);
  CHECK(!done);
  link.refuse = true, link.cut();
  CHECK(eventually([&] { return done.load(); }, 1200ms));  // 기다리는 끝 (2 초) 이 아니라 끊김이 깨운다
}

// 끊긴 길의 읽기 스레드가 콜백에 묶여 정리가 늦어도, 살아 있는 다른 길로 바로 돌린다 (토픽 · 서비스)
SRF_TEST(net_a_cut_way_is_not_used_while_its_reader_is_busy) {
  srf_engine::Context hub(relay_options("hub"));
  srf_engine::Context viz(relay_options("viz", {hub.peer_network()->port()}));
  SlowLink link(viz.peer_network()->port(), 1'000'000'000);
  auto options = relay_options("robot", {hub.peer_network()->port(), link.port});
  options.executor_threads = 0;  // 콜백이 읽기 스레드에서 돈다
  srf_engine::Context robot(options);
  std::mutex mutex;
  std::set<std::string> got;
  auto s = viz.topics().subscribe<srf_engine::msgs::String>("tick", [&](const srf_engine::msgs::String& text) { std::lock_guard<std::mutex> lock(mutex); got.insert(text.data); }, srf_engine::QOS_KEEP_ALL);
  auto who = viz.services().create_service<srf_engine::msgs::String, srf_engine::msgs::String>("who", [](const srf_engine::msgs::String&) { return srf_engine::msgs::String{"viz"}; });
  std::atomic<bool> busy{false}, free{false};
  auto slow = robot.topics().subscribe<srf_engine::msgs::String>("slow", [&](const srf_engine::msgs::String&) {
    busy = true;
    while (!free) std::this_thread::sleep_for(5ms);
  }, srf_engine::QOS_KEEP_ALL);
  const auto say = [&](const std::string& text) { robot.topics().publish("tick", srf_engine::msgs::String{text}, srf_engine::QOS_KEEP_ALL); };
  CHECK(eventually([&] { return robot.peer_network()->peers().size() == 2 && viz.peer_network()->peers().size() == 2; }));
  std::this_thread::sleep_for(1s);  // 두 길이 다 알려진 뒤
  viz.topics().publish("slow", srf_engine::msgs::String{"x"}, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return busy.load(); }));
  link.refuse = true, link.cut();
  for (int i = 0; i < 25; ++i) say("cut"), std::this_thread::sleep_for(20ms);  // 끊긴 것은 보내 봐야 안다
  for (int i = 0; i < 20; ++i) say(std::to_string(i));
  const bool all = eventually([&] { std::lock_guard<std::mutex> lock(mutex); return got.size() == 21; }, 2000ms);
  std::string answer;
  try {
    answer = robot.services().call<srf_engine::msgs::String, srf_engine::msgs::String>("who", {}).data;
  } catch (const std::exception& error) {
    answer = error.what();
  }
  free = true;  // 확인하기 전에: 떨어져도 매달리지 않게
  CHECK(all);
  CHECK_EQ(std::string("viz"), answer);
}

// 거쳐 가는 App 에서 그런 일이 나도: 그 App 을 거쳐 보내던 App 이 다른 (더 먼) 길로 돌린다
SRF_TEST(net_a_relay_takes_back_a_cut_way_while_its_reader_is_busy) {
  srf_engine::Context far(relay_options("far"));
  srf_engine::Context middle(relay_options("middle", {far.peer_network()->port()}));
  srf_engine::Context viz(relay_options("viz", {middle.peer_network()->port()}));
  SlowLink link(viz.peer_network()->port(), 1'000'000'000);
  auto options = relay_options("near", {link.port});
  options.executor_threads = 0;
  options.network.compression_level = 0;  // 지나간 바이트로 길을 본다
  srf_engine::Context near(options);
  srf_engine::Context robot(relay_options("robot", {near.peer_network()->port(), far.peer_network()->port()}));
  std::mutex mutex;
  std::set<std::string> got;
  auto s = viz.topics().subscribe<srf_engine::msgs::String>("tick", [&](const srf_engine::msgs::String& text) { std::lock_guard<std::mutex> lock(mutex); got.insert(text.data); }, srf_engine::QOS_KEEP_ALL);
  auto who = viz.services().create_service<srf_engine::msgs::String, srf_engine::msgs::String>("who", [](const srf_engine::msgs::String&) { return srf_engine::msgs::String{"viz"}; });
  std::atomic<bool> busy{false}, free{false};
  auto slow = near.topics().subscribe<srf_engine::msgs::String>("slow", [&](const srf_engine::msgs::String&) {
    busy = true;
    while (!free) std::this_thread::sleep_for(5ms);
  }, srf_engine::QOS_KEEP_ALL);
  const auto say = [&](const std::string& text) { robot.topics().publish("tick", srf_engine::msgs::String{text}, srf_engine::QOS_KEEP_ALL); };
  CHECK(eventually([&] { return robot.peer_network()->peers().size() == 2 && viz.peer_network()->peers().size() == 2; }));
  std::this_thread::sleep_for(1s);  // 두 길이 다 알려진 뒤
  viz.topics().publish("slow", srf_engine::msgs::String{"x"}, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return busy.load(); }));
  const auto passed = link.passed.load();
  say(std::string(100'000, 'x'));
  const bool by_near = eventually([&] { return link.passed.load() > passed + 1000; }, 2000ms);  // 가까운 길로 가고 있었다
  link.refuse = true, link.cut();
  for (int i = 0; i < 25; ++i) say("cut"), std::this_thread::sleep_for(20ms);
  for (int i = 0; i < 20; ++i) say(std::to_string(i));
  const bool all = eventually([&] {
    std::lock_guard<std::mutex> lock(mutex);
    for (int i = 0; i < 20; ++i) if (got.count(std::to_string(i)) == 0) return false;
    return true;
  }, 2000ms);
  std::string answer;
  try {
    answer = robot.services().call<srf_engine::msgs::String, srf_engine::msgs::String>("who", {}).data;
  } catch (const std::exception& error) {
    answer = error.what();
  }
  free = true;
  CHECK(by_near);
  CHECK(all);
  CHECK_EQ(std::string("viz"), answer);
}

// 끊겼다 다시 붙은 App 의 남은 것은 다시 그 App 의 몫이다: 다른 App 이 떠날 때 함께 버리지 않는다
SRF_TEST(net_what_a_returned_app_sent_is_its_own_again) {
  auto options = relay_options("robot");
  options.executor_threads = 2;
  srf_engine::Context robot(options);
  std::atomic<bool> busy{false}, go{false};
  std::mutex mutex;
  std::string got;
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("out", [&](const srf_engine::msgs::String& text) {
    busy = true;
    while (!go) std::this_thread::sleep_for(5ms);
    std::lock_guard<std::mutex> lock(mutex);
    got += text.data;
  }, srf_engine::QoS{1});
  std::atomic<int> gone{0};
  const auto listener = robot.topics().on_origin_gone([&](std::uint64_t) { ++gone; });
  SlowLink link(robot.peer_network()->port(), 1'000'000'000);
  srf_engine::Context a(relay_options("a", {link.port}));
  srf_engine::Context b(relay_options("b", {robot.peer_network()->port()}));
  auto from_a = a.topics().create_publisher<srf_engine::msgs::String>("out"), from_b = b.topics().create_publisher<srf_engine::msgs::String>("out");
  CHECK(eventually([&] { return from_a.get_subscription_count() > 0 && from_b.get_subscription_count() > 0; }));
  from_b.publish(srf_engine::msgs::String{"0"});  // 콜백을 막는다
  CHECK(eventually([&] { return busy.load(); }));
  from_a.publish(srf_engine::msgs::String{"A"});
  std::this_thread::sleep_for(300ms);
  link.refuse = true, link.cut();
  CHECK(eventually([&] { return gone == 1; }));
  link.refuse = false;
  CHECK(eventually([&] { return robot.peer_network()->peers().size() == 2; }));
  std::this_thread::sleep_for(500ms);  // 다시 붙은 App 의 목록이 올 때까지
  from_b.publish(srf_engine::msgs::String{"B"});
  b.shutdown();
  CHECK(eventually([&] { return gone == 2; }));
  go = true;
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return got.ends_with("B"); }));
  CHECK_EQ(std::string("0AB"), got);
}

// 이 PC 로만 연 App 은 알림도 이 PC 안에만: 밖으로 나가면 LAN 주소로도 온다. 같은 PC 에서 찾는 것은 여럿이어도 된다
SRF_TEST(net_an_app_open_only_to_this_pc_is_announced_only_on_this_pc) {
  auto options = relay_options("inside");
  options.network.host = "127.0.0.1";
  options.network.announce = true;
  options.network.discovery_port = 19099;
  srf_engine::Context inside(options);
  const auto look = [] { return srf_engine::net::discover(2.5, 19099); };
  auto other = std::async(std::launch::async, look);
  for (const auto& found : {look(), other.get()}) {
    const auto app = std::find_if(found.begin(), found.end(), [](const auto& peer) { return peer.name == "inside"; });
    CHECK(app != found.end());
    if (app != found.end()) CHECK_EQ(std::string("127.0.0.1"), app->host);
  }
}

// 떠난 App 들의 남은 것은 모두 합쳐 깊이 하나만큼이다: 붙었다 떠나기를 되풀이해도 막힌 콜백의 큐가 커지지 않는다
SRF_TEST(net_apps_that_come_and_go_do_not_grow_a_queue) {
  auto options = relay_options("robot");
  options.executor_threads = 2;
  srf_engine::Context robot(options);
  std::atomic<bool> go{false};
  std::mutex mutex;
  std::string got;
  auto s = robot.topics().subscribe<srf_engine::msgs::String>("out", [&](const srf_engine::msgs::String& text) {
    while (!go) std::this_thread::sleep_for(5ms);
    std::lock_guard<std::mutex> lock(mutex);
    got += text.data;
  }, srf_engine::QoS{3});
  std::atomic<int> gone{0};
  const auto listener = robot.topics().on_origin_gone([&](std::uint64_t) { ++gone; });
  for (int i = 0; i < 9; ++i) {
    srf_engine::Context viz(relay_options("viz", {robot.peer_network()->port()}));
    auto out = viz.topics().create_publisher<srf_engine::msgs::String>("out");
    CHECK(eventually([&] { return out.get_subscription_count() > 0; }));
    out.publish(srf_engine::msgs::String{std::to_string(i)});
    viz.shutdown();
    CHECK(eventually([&] { return gone == i + 1; }));
  }
  go = true;
  CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return got.ends_with("8"); }));
  CHECK_EQ(std::string("0678"), got);  // 0 은 이미 콜백에 있었다
}

// 말없이 끊긴 App (전원 · kill -9 · 선) 의 노드는 STALE 로 남는다: 죽은 로봇이 화면에서 사라지지 않게
SRF_TEST(net_diagnostics_keep_an_app_that_died_as_stale) {
  srf_engine::Context robot(relay_options("robot"));
  srf_engine::nodes::DiagnosticAggregatorNode aggregator(robot, "aggregator", {{"period", 0.05}, {"stale_timeout", 0.5}, {"node_diagnostics_period", 0.0}});
  std::atomic<int> level{-1};
  auto s = robot.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics_agg", [&](const srf_engine::msgs::DiagnosticArray& array) {
    int now = -1;
    for (const auto& status : array.status) if (status.name == "/Nodes/node/driver") now = status.level;
    level = now;
  });
  std::atomic<bool> gone{false};
  const auto listener = robot.topics().on_origin_gone([&](std::uint64_t) { gone = true; });
  SlowLink link(robot.peer_network()->port(), 100'000'000);
  srf_engine::Context viz(relay_options("viz", {link.port}));
  srf_engine::Node driver(viz, "driver", {{"node_diagnostics_period", 0.2}});
  CHECK(eventually([&] { return level == 0; }));
  link.refuse = true, link.cut();
  CHECK(eventually([&] { return gone.load(); }));
  CHECK(eventually([&] { return level == 3; }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(3, level.load());
}

SRF_TEST(net_clock_offset_text) {
  srf_engine::net::ClockOffset clock{"a", 1, 1.234, 0.0041};
  CHECK_EQ(std::string("+1.23 s (±4.1 ms)"), srf_engine::net::to_string(clock));
  clock.offset = -0.0123, clock.uncertainty = 0.012;
  CHECK_EQ(std::string("-12 ms (±12 ms)"), srf_engine::net::to_string(clock));
}
