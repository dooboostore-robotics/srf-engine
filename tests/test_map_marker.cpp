// 지도 마커·구역 (map_marker): 3D 구역 판정, 파일, 노드 서비스·수명, 지도와 묶기, 코덱.
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <vector>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/nodes/map/map_io.hpp"
#include "srf_engine/nodes/cartographer.hpp"
#include "srf_engine/nodes/map/map_marker.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/tf/math.hpp"

#include "test_framework.hpp"

namespace {

namespace fs = std::filesystem;
using srf_engine::msgs::MapMarker;
using srf_engine::msgs::MapMarkers;
using srf_engine::msgs::MapZone;

MapZone square(const std::string& name, const std::string& kind, double x0, double y0, double x1, double y1) {
  MapZone zone;
  zone.name = name;
  zone.kind = kind;
  zone.polygon = {{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}};
  return zone;
}

MapMarkers sample() {
  MapMarkers m;
  MapMarker bin;
  bin.name = "bin_can";
  bin.kind = "drop";
  bin.pose.position = {7.6, 2.9, 0.1};
  bin.pose.orientation = srf_engine::tfmath::from_yaw(1.2);
  bin.scale = {0.24, 0.24, 0.1};
  bin.properties = {{"category", "can"}, {"capacity", "5"}, {"note", "빨간 바구니, 안쪽"}};
  m.markers.push_back(bin);
  MapMarker detected = bin;  // 일시 마커 (저장 안 함)
  detected.name = "detected_1";
  detected.persistent = false;
  m.markers.push_back(detected);
  MapZone walkway = square("walkway", "keepout", 0, 7.2, 24, 8.2);
  m.zones.push_back(walkway);
  MapZone slow = square("near_mat", "speed", 3.0, 3.0, 5.0, 5.0);
  slow.properties = {{"speed_limit", "0.1"}};
  m.zones.push_back(slow);
  MapZone shelf;  // 기운 3D 상자
  shelf.name = "shelf_slot";
  shelf.kind = "info";
  shelf.shape = "box";
  shelf.pose.position = {10, 5, 1.0};
  shelf.pose.orientation = srf_engine::tfmath::from_yaw(0.785398);
  shelf.size = {1.0, 0.5, 0.4};
  m.zones.push_back(shelf);
  MapZone reach;
  reach.name = "arm_reach";
  reach.kind = "info";
  reach.shape = "sphere";
  reach.pose.position = {2, 2, 0.2};
  reach.size = {0.35, 0, 0};
  m.zones.push_back(reach);
  return m;
}

fs::path temp_dir(const std::string& tag) {
  const fs::path path = fs::temp_directory_path() / ("srf_map_marker_" + tag);
  fs::remove_all(path);
  fs::create_directories(path);
  return path;
}

template <class F>
bool wait_until(F f, double seconds = 3.0) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (f()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return f();
}

}  // namespace

SRF_TEST(map_marker_zone_contains_2d_and_3d) {
  using srf_engine::nodes::zone_contains;
  const auto m = sample();
  const MapZone& walkway = m.zones[0];
  CHECK(zone_contains(walkway, 5, 7.5));
  CHECK(!zone_contains(walkway, 5, 6.9));
  MapZone prism = walkway;  // 높이 범위가 있으면 z도 본다
  prism.min_z = 0.0;
  prism.max_z = 2.0;
  CHECK(zone_contains(prism, 5, 7.5, 1.0));
  CHECK(!zone_contains(prism, 5, 7.5, 2.5));
  CHECK(zone_contains(prism, 5, 7.5));  // z 없이 = 바닥 투영
  const MapZone& shelf = m.zones[2];      // 45° 기운 1.0 x 0.5 x 0.4 상자
  CHECK(zone_contains(shelf, 10.3, 5.3, 1.0));   // 긴 변 방향(대각선)
  CHECK(!zone_contains(shelf, 10.3, 4.7, 1.0));  // 짧은 변 바깥
  CHECK(!zone_contains(shelf, 10, 5, 1.3));      // 위로 벗어남
  CHECK(srf_engine::nodes::zone_footprint(shelf).size() >= 4);
  const MapZone& reach = m.zones[3];
  CHECK(zone_contains(reach, 2.2, 2.0, 0.3));
  CHECK(!zone_contains(reach, 2.2, 2.0, 0.6));
  CHECK_NEAR(0.1, srf_engine::nodes::speed_limit_at(m, 4, 4).value_or(-1), 1e-9);
  CHECK(!srf_engine::nodes::speed_limit_at(m, 1, 1).has_value());
  CHECK(srf_engine::nodes::find_marker(m, "bin_can") != nullptr);
  CHECK_EQ(std::string("5"), srf_engine::nodes::marker_property(m.markers[0].properties, "capacity").value_or(""));
  CHECK_EQ(1u, srf_engine::nodes::zones_at(m, 5, 7.5, "keepout").size());
}

SRF_TEST(map_marker_yaml_round_trip) {
  auto original = sample();
  original.markers[0].owner = "detector";
  const std::string text = srf_engine::nodes::markers_to_yaml(original);
  const auto back = srf_engine::nodes::markers_from_yaml(text);
  CHECK_EQ(1u, back.markers.size());  // 일시 마커는 저장하지 않는다
  CHECK_EQ(4u, back.zones.size());
  CHECK_EQ(std::string("bin_can"), back.markers[0].name);
  CHECK_EQ(std::string("detector"), back.markers[0].owner);  // owner 는 properties 가 아니라 마커 속성이다
  CHECK(srf_engine::nodes::marker_property(back.markers[0].properties, "owner") == std::nullopt);
  CHECK_NEAR(0.1, back.markers[0].pose.position.z, 1e-9);
  CHECK_NEAR(1.2, srf_engine::tfmath::yaw_of(back.markers[0].pose.orientation), 1e-6);
  CHECK_EQ(std::string("빨간 바구니, 안쪽"), srf_engine::nodes::marker_property(back.markers[0].properties, "note").value_or(""));
  CHECK_EQ(std::string("box"), back.zones[2].shape);
  CHECK_NEAR(0.4, back.zones[2].size.z, 1e-9);
  CHECK_EQ(std::string("sphere"), back.zones[3].shape);
  CHECK_EQ(std::string("0.1"), srf_engine::nodes::marker_property(back.zones[1].properties, "speed_limit").value_or(""));
  // 사람이 손으로 쓴 형식 (yaw, 주석)
  const auto hand = srf_engine::nodes::markers_from_yaml(
      "# 직접 쓴 마커\nmarkers:\n  - name: home\n    kind: home\n    owner: tester\n    position: [0.5, 1.0]\n    yaw: 1.57  # 북쪽\n"
      "zones:\n  - name: cell\n    kind: info\n    polygon: [[0,0], [2,0], [2,2]]\n    owner: robot\n");
  CHECK_EQ(1u, hand.markers.size());
  CHECK_EQ(std::string("tester"), hand.markers[0].owner);
  CHECK_EQ(std::string("robot"), hand.zones[0].owner);
  CHECK_NEAR(1.57, srf_engine::tfmath::yaw_of(hand.markers[0].pose.orientation), 1e-6);
  CHECK_EQ(3u, hand.zones[0].polygon.size());
  // 길 (path): 점 순서를 그대로 저장·읽고, 넓이가 없다
  srf_engine::msgs::MapMarkers route;
  srf_engine::msgs::MapZone path;
  path.name = "bin_30_route";
  path.kind = "route";
  path.shape = "path";
  path.polygon = {{0, 0, 0}, {1, 0, 0}, {1, 2, 0}};
  route.zones.push_back(path);
  const auto route_back = srf_engine::nodes::markers_from_yaml(srf_engine::nodes::markers_to_yaml(route));
  CHECK_EQ(std::string("path"), route_back.zones[0].shape);
  CHECK_EQ(3u, route_back.zones[0].polygon.size());
  CHECK_NEAR(2.0, route_back.zones[0].polygon[2].y, 1e-9);
  CHECK(!srf_engine::nodes::zone_contains(route_back.zones[0], 0.9, 0.5));
  CHECK(srf_engine::nodes::zone_footprint(route_back.zones[0]).empty());
  bool threw = false;
  try {
    (void)srf_engine::nodes::markers_from_yaml("markers:\n  - name: x\n    wrong_key: 1\n");
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);  // 모르는 키는 조용히 넘기지 않는다
}

SRF_TEST(map_marker_node_upsert_remove_lifetime) {
  srf_engine::Context context;
  // latest/updates는 구독 콜백보다 오래 살아야 한다. client보다 먼저 선언한다.
  MapMarkers latest;
  int updates = 0;
  srf_engine::nodes::MapMarker server(context, "map_marker");
  srf_engine::Node client(context, "client");
  [[maybe_unused]] auto subscription =
      client.subscribe<MapMarkers>("map_markers", [&](const MapMarkers& m) { latest = m; ++updates; }, srf_engine::QOS_LATCHED);
  CHECK((client.call_service<MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", sample()).data));
  CHECK(wait_until([&] { return latest.markers.size() == 2 && latest.zones.size() == 4; }));
  MapMarkers update;  // 같은 이름이면 갱신
  MapMarker moved = sample().markers[0];
  moved.pose.position.x = 8.0;
  update.markers.push_back(moved);
  client.call_service<MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", update);
  CHECK(wait_until([&] { return latest.markers.size() == 2 && latest.markers[0].pose.position.x == 8.0; }));
  CHECK((client.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{"walkway, arm_reach"}).data));
  CHECK(wait_until([&] { return latest.zones.size() == 2; }));
  MapMarkers temporary;  // 수명 0.5초
  MapMarker blip;
  blip.name = "blip";
  blip.lifetime = 0.5;
  blip.persistent = false;
  temporary.markers.push_back(blip);
  server.upsert(temporary);
  CHECK(srf_engine::nodes::find_marker(server.markers(), "blip") != nullptr);
  CHECK(wait_until([&] { return srf_engine::nodes::find_marker(server.markers(), "blip") == nullptr; }, 3.0));
}

SRF_TEST(map_marker_codec_round_trip) {
  const auto* type = srf_engine::net::find_topic_type("srf_msgs/MapMarkers");
  CHECK(type != nullptr);
  if (type == nullptr) return;
  auto original = sample();
  original.markers[0].owner = "detector";
  original.zones[0].owner = "robot";
  srf_engine::net::RpcWriter writer;
  type->encode(writer, &original);
  const auto decoded = type->decode(writer.data.data(), writer.data.size());
  CHECK(decoded != nullptr);
  const auto& back = *static_cast<const MapMarkers*>(decoded.get());
  CHECK_EQ(2u, back.markers.size());
  CHECK_EQ(4u, back.zones.size());
  CHECK(!back.markers[1].persistent);
  CHECK_EQ(std::string("detector"), back.markers[0].owner);
  CHECK_EQ(std::string("robot"), back.zones[0].owner);
  CHECK(back.markers[1].owner.empty());
  CHECK_EQ(std::string("sphere"), back.zones[3].shape);
  CHECK_NEAR(0.35, back.zones[3].size.x, 1e-12);
  std::string json;
  type->to_json(json, &original);
  CHECK(json.find("\"capacity\":\"5\"") != std::string::npos);
  CHECK(json.find("\"shape\":\"box\"") != std::string::npos);
}

SRF_TEST(map_marker_remote_peer_upsert_and_topic) {
  // 다른 프로세스(웹 Viz 게이트웨이처럼)가 피어로 붙어 마커를 넣고, 토픽으로 받는다.
  srf_engine::Context::Options server_options;
  server_options.network.name = "robot";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  server_options.network.announce = false;
  srf_engine::Context robot(server_options);
  srf_engine::nodes::MapMarker server(robot, "map_marker");
  srf_engine::Context::Options client_options;
  client_options.network.name = "viz";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(robot.peer_network()->port())};
  srf_engine::Context viz(client_options);
  srf_engine::Node client(viz, "client");
  MapMarkers latest;
  client.subscribe<MapMarkers>("map_markers", [&](const MapMarkers& m) { latest = m; }, srf_engine::QOS_LATCHED);
  CHECK(wait_until([&] { return !viz.peer_network()->peer_endpoints().empty(); }, 5.0));
  bool ok = false;
  for (int attempt = 0; attempt < 50 && !ok; ++attempt) {  // 원격 서비스 목록이 알려질 때까지
    try {
      ok = client.call_service<MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", sample()).data;
    } catch (const std::exception&) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  CHECK(ok);
  CHECK(wait_until([&] { return latest.markers.size() == 2 && latest.zones.size() == 4; }, 5.0));
  viz.shutdown();
  robot.shutdown();
}

SRF_TEST(map_marker_autosaves_into_current_map_file) {
  const fs::path directory = temp_dir("autosave");
  const std::string file = (directory / "facility" / "markers.yaml").string();
  srf_engine::Context context;
  srf_engine::nodes::MapMarker server(context, "map_marker");
  srf_engine::Node client(context, "client");
  CHECK((client.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/load", srf_engine::msgs::String{file}).data));
  server.upsert(sample());  // 지도(파일)를 불러온 뒤 넣으면 바로 그 파일에 쓴다
  CHECK(fs::exists(file));
  CHECK_EQ(1u, srf_engine::nodes::load_markers(file).markers.size());  // 일시 마커는 빠진다
  server.remove({"walkway"});
  CHECK_EQ(3u, srf_engine::nodes::load_markers(file).zones.size());
  MapMarkers blip;  // 일시 마커만 넣으면 파일을 다시 쓰지 않는다
  MapMarker temporary;
  temporary.name = "detected";
  temporary.persistent = false;
  blip.markers.push_back(temporary);
  const auto before = fs::last_write_time(file);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  server.upsert(blip);
  CHECK(fs::last_write_time(file) == before);
  fs::remove_all(directory);
}
