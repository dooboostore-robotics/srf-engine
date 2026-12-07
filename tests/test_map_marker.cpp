// 지도 마커·구역 (map_marker): 3D 구역 판정, 파일, 노드 서비스·수명, 지도와 묶기, costmap 필터, 코덱.
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <fstream>
#include <mutex>
#include <vector>
#include <string>
#include <thread>

#include "srf/context.hpp"
#include "srf/util/json.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/msgs/nav2_srv.hpp"
#include "srf/net/topic_codec.hpp"
#include "srf/node.hpp"
#include "srf/nodes/map/map_catalog.hpp"
#include "srf/nodes/map/map_io.hpp"
#include "srf/nodes/cartographer.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/map/map_saver.hpp"
#include "srf/nodes/map/map_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"

#include "test_framework.hpp"

namespace {

namespace fs = std::filesystem;
using srf::msgs::MapMarker;
using srf::msgs::MapMarkers;
using srf::msgs::MapZone;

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
  bin.pose.orientation = srf::tfmath::from_yaw(1.2);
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
  shelf.pose.orientation = srf::tfmath::from_yaw(0.785398);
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
  using srf::nodes::zone_contains;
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
  CHECK(srf::nodes::zone_footprint(shelf).size() >= 4);
  const MapZone& reach = m.zones[3];
  CHECK(zone_contains(reach, 2.2, 2.0, 0.3));
  CHECK(!zone_contains(reach, 2.2, 2.0, 0.6));
  CHECK_NEAR(0.1, srf::nodes::speed_limit_at(m, 4, 4).value_or(-1), 1e-9);
  CHECK(!srf::nodes::speed_limit_at(m, 1, 1).has_value());
  CHECK(srf::nodes::find_marker(m, "bin_can") != nullptr);
  CHECK_EQ(std::string("5"), srf::nodes::marker_property(m.markers[0].properties, "capacity").value_or(""));
  CHECK_EQ(1u, srf::nodes::zones_at(m, 5, 7.5, "keepout").size());
}

SRF_TEST(map_marker_yaml_round_trip) {
  auto original = sample();
  original.markers[0].owner = "detector";
  const std::string text = srf::nodes::markers_to_yaml(original);
  const auto back = srf::nodes::markers_from_yaml(text);
  CHECK_EQ(1u, back.markers.size());  // 일시 마커는 저장하지 않는다
  CHECK_EQ(4u, back.zones.size());
  CHECK_EQ(std::string("bin_can"), back.markers[0].name);
  CHECK_EQ(std::string("detector"), back.markers[0].owner);  // owner 는 properties 가 아니라 마커 속성이다
  CHECK(srf::nodes::marker_property(back.markers[0].properties, "owner") == std::nullopt);
  CHECK_NEAR(0.1, back.markers[0].pose.position.z, 1e-9);
  CHECK_NEAR(1.2, srf::tfmath::yaw_of(back.markers[0].pose.orientation), 1e-6);
  CHECK_EQ(std::string("빨간 바구니, 안쪽"), srf::nodes::marker_property(back.markers[0].properties, "note").value_or(""));
  CHECK_EQ(std::string("box"), back.zones[2].shape);
  CHECK_NEAR(0.4, back.zones[2].size.z, 1e-9);
  CHECK_EQ(std::string("sphere"), back.zones[3].shape);
  CHECK_EQ(std::string("0.1"), srf::nodes::marker_property(back.zones[1].properties, "speed_limit").value_or(""));
  // 사람이 손으로 쓴 형식 (yaw, 주석)
  const auto hand = srf::nodes::markers_from_yaml(
      "# 직접 쓴 마커\nmarkers:\n  - name: home\n    kind: home\n    owner: tester\n    position: [0.5, 1.0]\n    yaw: 1.57  # 북쪽\n"
      "zones:\n  - name: cell\n    kind: info\n    polygon: [[0,0], [2,0], [2,2]]\n    owner: robot\n");
  CHECK_EQ(1u, hand.markers.size());
  CHECK_EQ(std::string("tester"), hand.markers[0].owner);
  CHECK_EQ(std::string("robot"), hand.zones[0].owner);
  CHECK_NEAR(1.57, srf::tfmath::yaw_of(hand.markers[0].pose.orientation), 1e-6);
  CHECK_EQ(3u, hand.zones[0].polygon.size());
  // 길 (path): 점 순서를 그대로 저장·읽고, 넓이가 없다
  srf::msgs::MapMarkers route;
  srf::msgs::MapZone path;
  path.name = "bin_30_route";
  path.kind = "route";
  path.shape = "path";
  path.polygon = {{0, 0, 0}, {1, 0, 0}, {1, 2, 0}};
  route.zones.push_back(path);
  const auto route_back = srf::nodes::markers_from_yaml(srf::nodes::markers_to_yaml(route));
  CHECK_EQ(std::string("path"), route_back.zones[0].shape);
  CHECK_EQ(3u, route_back.zones[0].polygon.size());
  CHECK_NEAR(2.0, route_back.zones[0].polygon[2].y, 1e-9);
  CHECK(!srf::nodes::zone_contains(route_back.zones[0], 0.9, 0.5));
  CHECK(srf::nodes::zone_footprint(route_back.zones[0]).empty());
  bool threw = false;
  try {
    (void)srf::nodes::markers_from_yaml("markers:\n  - name: x\n    wrong_key: 1\n");
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);  // 모르는 키는 조용히 넘기지 않는다
}

SRF_TEST(map_marker_node_upsert_remove_lifetime) {
  srf::Context context;
  // latest/updates는 구독 콜백보다 오래 살아야 한다. client보다 먼저 선언한다.
  MapMarkers latest;
  int updates = 0;
  srf::nodes::MapMarker server(context, "map_marker");
  srf::Node client(context, "client");
  [[maybe_unused]] auto subscription =
      client.subscribe<MapMarkers>("map_markers", [&](const MapMarkers& m) { latest = m; ++updates; }, srf::QOS_LATCHED);
  CHECK((client.call_service<MapMarkers, srf::msgs::Bool>("map_marker/upsert", sample()).data));
  CHECK(wait_until([&] { return latest.markers.size() == 2 && latest.zones.size() == 4; }));
  MapMarkers update;  // 같은 이름이면 갱신
  MapMarker moved = sample().markers[0];
  moved.pose.position.x = 8.0;
  update.markers.push_back(moved);
  client.call_service<MapMarkers, srf::msgs::Bool>("map_marker/upsert", update);
  CHECK(wait_until([&] { return latest.markers.size() == 2 && latest.markers[0].pose.position.x == 8.0; }));
  CHECK((client.call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{"walkway, arm_reach"}).data));
  CHECK(wait_until([&] { return latest.zones.size() == 2; }));
  MapMarkers temporary;  // 수명 0.5초
  MapMarker blip;
  blip.name = "blip";
  blip.lifetime = 0.5;
  blip.persistent = false;
  temporary.markers.push_back(blip);
  server.upsert(temporary);
  CHECK(srf::nodes::find_marker(server.markers(), "blip") != nullptr);
  CHECK(wait_until([&] { return srf::nodes::find_marker(server.markers(), "blip") == nullptr; }, 3.0));
}

SRF_TEST(map_marker_follows_map_catalog) {
  const fs::path directory = temp_dir("catalog");
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 20;
  grid.info.height = 10;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(200, 0);
  srf::nodes::save_map(grid, (directory / "first" / "map").string());

  srf::Context context;
  srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
  srf::nodes::MapSaver saver(context, "map_saver", {{"maps_directory", directory.string()}});
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::nodes::Cartographer cartographer(context, "cartographer_node", {{"mode", std::string("idle")}});
  srf::nodes::MapCatalog catalog(context, "map_catalog",
                                 {{"maps_directory", directory.string()}, {"list_period", 10.0}});
  srf::Node client(context, "client");
  // 1) 지도를 불러온 뒤 마커를 찍고 그 지도로 저장하면 지도 폴더에 markers.yaml이 생긴다
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"first"});
  markers.upsert(sample());
  srf::msgs::nav2::SaveMapRequest save;
  save.map_url = "first";
  save.map_topic = "map";
  CHECK((client.call_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
            "map_catalog/save_map", save).result));
  CHECK(fs::exists(directory / "first" / "markers.yaml"));
  // 2) 내리면 비워지고, 다시 불러오면 그 지도의 마커가 돌아온다 (저장 안 하는 일시 마커는 빠진다)
  client.call_service<srf::msgs::Empty, srf::msgs::Empty>("map_catalog/unload_map", srf::msgs::Empty{});
  CHECK_EQ(0u, markers.markers().markers.size());
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"first"});
  CHECK_EQ(1u, markers.markers().markers.size());
  CHECK_EQ(4u, markers.markers().zones.size());
  // 3) SLAM(mapping)으로 바꾸면 옛 지도 마커가 비워지고, SLAM 중 찍은 마커는 옛 파일을 건드리지 않는다
  const auto before = fs::last_write_time(directory / "first" / "markers.yaml");
  const auto before_size = fs::file_size(directory / "first" / "markers.yaml");
  client.call_service<srf::msgs::String, srf::msgs::Bool>("map_catalog/set_slam_mode", srf::msgs::String{"mapping"});
  CHECK_EQ(0u, markers.markers().markers.size());
  MapMarkers seen;
  MapMarker found;
  found.name = "can_1";
  found.kind = "observed";
  found.pose.orientation.w = 1.0;
  seen.markers.push_back(found);
  markers.upsert(seen);
  CHECK_EQ(1u, markers.markers().markers.size());
  CHECK((fs::last_write_time(directory / "first" / "markers.yaml") == before));
  CHECK_EQ(before_size, fs::file_size(directory / "first" / "markers.yaml"));
  // 4) 새 지도를 저장하면 그때 그 폴더에 SLAM 중 마커가 저장된다
  srf::msgs::OccupancyGrid built = grid;
  client.publish("map", built, srf::QOS_LATCHED);
  srf::msgs::nav2::SaveMapRequest save_new;
  save_new.map_url = "explored";
  save_new.map_topic = "map";
  CHECK((client.call_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
            "map_catalog/save_map", save_new).result));
  CHECK(fs::exists(directory / "explored" / "markers.yaml"));
  CHECK_EQ(1u, srf::nodes::load_markers((directory / "explored" / "markers.yaml").string()).markers.size());
  fs::remove_all(directory);
}

SRF_TEST(map_marker_costmap_keepout_and_speed_filter) {
  srf::Context context;
  std::atomic<double> limit{-1.0};  // 콜백 스레드와 wait_until 이 같이 읽는다
  srf::Node source(context, "source");
  srf::msgs::OccupancyGrid grid;  // 5 x 5 m 빈 지도
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, 0);
  source.publish("map", grid, srf::QOS_LATCHED);
  MapMarkers markers;
  markers.zones.push_back(square("wall_zone", "keepout", 1.0, 1.0, 2.0, 1.5));
  markers.zones.push_back(square("cell_a", "cell", 0.5, 2.0, 2.5, 4.0));  // 오른쪽 테두리 x=2.5, y 2.8~3.2 만 gate
  markers.zones.push_back(square("gate_ab", "gate", 2.3, 2.8, 2.7, 3.2));
  MapZone slow = square("slow", "speed", 3.0, 3.0, 4.5, 4.5);
  slow.properties = {{"speed_limit", "0.12"}};
  markers.zones.push_back(slow);
  source.publish("map_markers", markers, srf::QOS_LATCHED);
  // 로봇이 느린 구역 안 (map → base_footprint)
  srf::msgs::TFMessage tf;
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {3.5, 3.5, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  source.publish("tf_static", tf, srf::QOS_LATCHED);
  [[maybe_unused]] auto speed_subscription = source.subscribe<srf::msgs::nav2::SpeedLimit>(
      "speed_limit", [&](const srf::msgs::nav2::SpeedLimit& m) { limit.store(m.speed_limit); }, srf::QOS_LATCHED);

  srf::nodes::nav2::Costmap2DROS costmap(
      context, "global_costmap",
      {{"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "speed_filter"}},
       {"update_frequency", 20.0}});
  CHECK(wait_until([&] {
    const auto c = costmap.costmap();
    return c && c->cost_at(1.5, 1.25) == srf::nodes::nav2::LETHAL_OBSTACLE;
  }));
  const auto c = costmap.costmap();
  CHECK(c->cost_at(0.5, 0.5) != srf::nodes::nav2::LETHAL_OBSTACLE);  // 구역 밖은 그대로
  CHECK(c->cost_at(2.5, 2.4) == srf::nodes::nav2::LETHAL_OBSTACLE);  // cell 테두리 = 벽
  CHECK(c->cost_at(2.5, 3.0) != srf::nodes::nav2::LETHAL_OBSTACLE);  // gate 와 겹친 곳은 열림
  CHECK(c->cost_at(1.5, 3.0) != srf::nodes::nav2::LETHAL_OBSTACLE);  // cell 안은 그대로
  CHECK(wait_until([&] { return std::abs(limit.load() - 0.12) < 1e-9; }));
}

SRF_TEST(costmap_set_publish_service_stops_and_resumes_publishing) {
  srf::Context context;
  std::atomic<int> width{-1};  // 마지막으로 받은 costmap 격자의 가로 칸 (빈 격자면 0)
  srf::Node source(context, "source");
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, 0);
  source.publish("map", grid, srf::QOS_LATCHED);
  [[maybe_unused]] auto subscription = source.subscribe<srf::msgs::OccupancyGrid>(
      "global_costmap/costmap", [&](const srf::msgs::OccupancyGrid& m) { width.store(static_cast<int>(m.info.width)); }, srf::QOS_LATCHED);
  srf::nodes::nav2::Costmap2DROS costmap(context, "global_costmap",
                                         {{"plugins", std::vector<std::string>{"static_layer"}}, {"update_frequency", 20.0}});
  CHECK(wait_until([&] { return width.load() == 100; }));
  // 끄면: 빈 격자를 한 번 내고, 그 뒤로는 계산이 계속 돌아도 내지 않는다 (계획이 쓰는 costmap() 은 그대로)
  const auto off = source.call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("global_costmap/set_publish", {false});
  CHECK(off.success);
  CHECK(wait_until([&] { return width.load() == 0; }));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(0, width.load());
  CHECK(costmap.costmap() != nullptr);
  const auto on = source.call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("global_costmap/set_publish", {true});
  CHECK(on.success);
  CHECK(wait_until([&] { return width.load() == 100; }));
}

SRF_TEST(map_marker_codec_round_trip) {
  const auto* type = srf::net::find_topic_type("srf_msgs/MapMarkers");
  CHECK(type != nullptr);
  if (type == nullptr) return;
  auto original = sample();
  original.markers[0].owner = "detector";
  original.zones[0].owner = "robot";
  srf::net::RpcWriter writer;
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
  srf::Context::Options server_options;
  server_options.network.name = "robot";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  server_options.network.announce = false;
  srf::Context robot(server_options);
  srf::nodes::MapMarker server(robot, "map_marker");
  srf::Context::Options client_options;
  client_options.network.name = "viz";
  client_options.network.servers = {"127.0.0.1:" + std::to_string(robot.peer_network()->port())};
  srf::Context viz(client_options);
  srf::Node client(viz, "client");
  MapMarkers latest;
  client.subscribe<MapMarkers>("map_markers", [&](const MapMarkers& m) { latest = m; }, srf::QOS_LATCHED);
  CHECK(wait_until([&] { return !viz.peer_network()->peer_endpoints().empty(); }, 5.0));
  bool ok = false;
  for (int attempt = 0; attempt < 50 && !ok; ++attempt) {  // 원격 서비스 목록이 알려질 때까지
    try {
      ok = client.call_service<MapMarkers, srf::msgs::Bool>("map_marker/upsert", sample()).data;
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
  srf::Context context;
  srf::nodes::MapMarker server(context, "map_marker");
  srf::Node client(context, "client");
  CHECK((client.call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/load", srf::msgs::String{file}).data));
  server.upsert(sample());  // 지도(파일)를 불러온 뒤 넣으면 바로 그 파일에 쓴다
  CHECK(fs::exists(file));
  CHECK_EQ(1u, srf::nodes::load_markers(file).markers.size());  // 일시 마커는 빠진다
  server.remove({"walkway"});
  CHECK_EQ(3u, srf::nodes::load_markers(file).zones.size());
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

SRF_TEST(map_catalog_announces_start_marker_as_initialpose) {
  const fs::path directory = temp_dir("start");
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 20;
  grid.info.height = 10;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(200, 0);
  srf::nodes::save_map(grid, (directory / "room" / "map").string());
  MapMarkers saved;
  MapMarker start;
  start.name = "start";
  start.kind = "home";
  start.pose.position = {1.25, -0.5, 0.0};
  start.pose.orientation.w = 1.0;
  start.properties = {{"role", "start"}};
  saved.markers.push_back(start);
  srf::nodes::save_markers(saved, (directory / "room" / "markers.yaml").string());

  srf::Context context;
  srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::nodes::MapCatalog catalog(context, "map_catalog", {{"maps_directory", directory.string()}, {"list_period", 10.0}});
  srf::Node client(context, "client");
  std::mutex mutex;
  std::vector<srf::msgs::PoseWithCovarianceStamped> poses;
  auto sub = client.subscribe<srf::msgs::PoseWithCovarianceStamped>("initialpose", [&](const auto& m) {
    std::lock_guard<std::mutex> lock(mutex);
    poses.push_back(m);
  });
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"room"});
  std::this_thread::sleep_for(std::chrono::milliseconds(1300));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(poses.size() >= 2);  // 몇 번 다시 보낸다
  if (!poses.empty()) {
    CHECK_NEAR(1.25, poses.back().pose.pose.position.x, 1e-9);
    CHECK_NEAR(-0.5, poses.back().pose.pose.position.y, 1e-9);
    CHECK_EQ(std::string("map"), poses.back().header.frame_id);
  }
  fs::remove_all(directory);
}

// 지금 불러와 있는 지도를 다시 불러오면 (탐사로 만들어 저장한 지도를 바로 localization 으로) 지도에 적힌 출발 마커가 아니라
// 추적해 둔 로봇의 마지막 자세로 시작한다 — 같은 좌표계라서 그 자세가 맞고, 출발 마커는 옛 지도에서 복사된 좌표일 수 있다
SRF_TEST(map_catalog_reloading_the_current_map_starts_from_the_tracked_pose) {
  const fs::path directory = temp_dir("reload");
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 20;
  grid.info.height = 10;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(200, 0);
  srf::nodes::save_map(grid, (directory / "room" / "map").string());
  MapMarkers saved;
  MapMarker start;
  start.name = "start";
  start.kind = "home";
  start.pose.position = {1.25, -0.5, 0.0};  // 옛 지도에서 복사된 좌표라고 하자
  start.pose.orientation.w = 1.0;
  start.properties = {{"role", "start"}};
  saved.markers.push_back(start);
  srf::nodes::save_markers(saved, (directory / "room" / "markers.yaml").string());
  srf::Context context;
  srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::nodes::MapCatalog catalog(context, "map_catalog",
                                 {{"maps_directory", directory.string()}, {"list_period", 10.0}, {"state_file", (directory / "map.json").string()},  // 상태 파일이 있어야 로봇 자세(TF)를 추적한다
                                  {"pose_settle", 0.0}, {"pose_save_period", 0.1}});
  srf::Node client(context, "client");
  std::mutex mutex;
  std::vector<srf::msgs::PoseWithCovarianceStamped> poses;
  auto sub = client.subscribe<srf::msgs::PoseWithCovarianceStamped>("initialpose", [&](const auto& m) {
    std::lock_guard<std::mutex> lock(mutex);
    poses.push_back(m);
  });
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"room"});
  CHECK_EQ(std::string("room"), catalog.loaded_name());
  std::this_thread::sleep_for(std::chrono::milliseconds(3200));  // 출발 마커 알림(0.5 s 마다 6번)이 끝나도록
  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(!poses.empty());
    if (!poses.empty()) CHECK_NEAR(1.25, poses.back().pose.pose.position.x, 1e-9);  // 처음 불러올 때는 출발 마커
    poses.clear();
  }
  srf::msgs::TFMessage tf;  // 로봇이 움직였다 (map → base_footprint)
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {0.7, 0.3, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  client.publish("tf_static", tf, srf::QOS_LATCHED);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"room"});  // 같은 지도를 다시
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(!poses.empty());
  if (!poses.empty()) {
    CHECK_NEAR(0.7, poses.back().pose.pose.position.x, 1e-9);  // 추적한 마지막 자세 (출발 마커 1.25 가 아니다)
    CHECK_NEAR(0.3, poses.back().pose.pose.position.y, 1e-9);
    CHECK_NEAR(0.01, poses.back().pose.covariance[0], 1e-9);   // 복원 자세는 σ 10 cm
  }
}

// 탐사(mapping) 중에는 지도 이름이 없어 자세가 추적되지 않는다: 저장하는 순간의 자세를 적고, 그 지도를 바로 불러오면 그 자세로 시작한다
SRF_TEST(map_catalog_saved_map_reloads_from_the_pose_at_save_time) {
  const fs::path directory = temp_dir("savedpose");
  fs::create_directories(directory);
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 20;
  grid.info.height = 10;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(200, 0);
  srf::Context context;
  srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
  srf::nodes::MapSaver saver(context, "map_saver", {{"maps_directory", directory.string()}});
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::nodes::MapCatalog catalog(context, "map_catalog",
                                 {{"maps_directory", directory.string()}, {"list_period", 10.0}, {"state_file", (directory / "map.json").string()},
                                  {"pose_settle", 0.0}, {"pose_save_period", 0.1}});
  srf::Node client(context, "client");
  client.publish("map", grid, srf::QOS_LATCHED);
  srf::msgs::TFMessage tf;  // 탐사 끝: 로봇이 (1.1, 1.2) 에 있다. 이 지도는 아직 이름이 없다
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {1.1, 1.2, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  client.publish("tf_static", tf, srf::QOS_LATCHED);
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  srf::msgs::nav2::SaveMapRequest save;
  save.map_url = "explored";
  save.map_topic = "map";
  CHECK((client.call_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>("map_catalog/save_map", save).result));
  std::mutex mutex;
  std::vector<srf::msgs::PoseWithCovarianceStamped> poses;
  auto sub = client.subscribe<srf::msgs::PoseWithCovarianceStamped>("initialpose", [&](const auto& m) {
    std::lock_guard<std::mutex> lock(mutex);
    poses.push_back(m);
  });
  client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
      "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"explored"});
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(!poses.empty());
  if (!poses.empty()) {
    CHECK_NEAR(1.1, poses.back().pose.pose.position.x, 1e-9);  // 저장 때의 자세 (출발 마커도 아니고 0,0 도 아니다)
    CHECK_NEAR(1.2, poses.back().pose.pose.position.y, 1e-9);
  }
}

// 영속: 지도·위치를 map.json 에 바로 적고, 다시 켜면 그 지도·위치로 시작한다
SRF_TEST(map_catalog_persists_last_map_and_pose) {
  const fs::path directory = temp_dir("state");
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 20;
  grid.info.height = 10;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(200, 0);
  srf::nodes::save_map(grid, (directory / "room" / "map").string());
  MapMarkers saved;
  MapMarker start;
  start.name = "start";
  start.kind = "home";
  start.pose.position = {1.25, -0.5, 0.0};
  start.pose.orientation.w = 1.0;
  start.properties = {{"role", "start"}};
  saved.markers.push_back(start);
  srf::nodes::save_markers(saved, (directory / "room" / "markers.yaml").string());
  const std::string state = (directory / "map.json").string();
  const auto read_state = [&] {
    std::ifstream file(state);
    std::stringstream text;
    text << file.rdbuf();
    return srf::Json::parse(text.str()).value_or(srf::Json());
  };
  const auto initialpose = [](double x, double y) {
    srf::msgs::PoseWithCovarianceStamped p;
    p.header = srf::msgs::Header{0.0, "map"};
    p.pose.pose.position = {x, y, 0.0};
    p.pose.pose.orientation.w = 1.0;
    return p;
  };
  {
    srf::Context context;
    srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
    srf::nodes::MapMarker markers(context, "map_marker");
    srf::nodes::MapCatalog catalog(context, "map_catalog",
                                   {{"maps_directory", directory.string()}, {"list_period", 10.0}, {"state_file", state},
                                    {"pose_settle", 0.0}, {"pose_save_period", 0.1}});
    srf::Node client(context, "client");
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));  // 지도 상태가 없다 → 아무것도 안 불러온다
    CHECK(catalog.loaded_name().empty());
    client.call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
        "map_catalog/load_map", srf::msgs::nav2::LoadMapRequest{"room"});
    CHECK_EQ(std::string("room"), read_state()["map"].as_string());  // 불러오자마자 저장
    std::this_thread::sleep_for(std::chrono::milliseconds(3200));  // 출발 마커 알림이 끝나도록
    client.publish("initialpose", initialpose(2.0, 0.4));  // 사람이 위치를 고쳐 줌 → 바로 저장
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    auto s1 = read_state();
    CHECK_NEAR(2.0, s1["pose"]["x"].as_double(), 1e-9);
    CHECK_EQ(std::string("initialpose"), s1["pose_source"].as_string());
    // 움직이면 (TF map→base_footprint) 따라 저장
    srf::msgs::TFMessage tf;
    srf::msgs::TransformStamped t;
    t.header = srf::msgs::Header{0.0, "map"};
    t.child_frame_id = "base_footprint";
    t.transform.translation = {2.6, 0.1, 0.0};
    t.transform.rotation.w = 1.0;
    tf.transforms.push_back(t);
    client.publish("tf_static", tf, srf::QOS_LATCHED);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    auto s2 = read_state();
    CHECK_NEAR(2.6, s2["pose"]["x"].as_double(), 1e-9);
    CHECK_EQ(std::string("tracked"), s2["pose_source"].as_string());
  }
  // 다시 켬: 마지막 지도 + 마지막 위치 (σ 10 cm)
  {
    srf::Context context;
    srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
    srf::nodes::MapMarker markers(context, "map_marker");
    srf::Node client(context, "client");
    std::mutex mutex;
    std::vector<srf::msgs::PoseWithCovarianceStamped> poses;
    auto sub = client.subscribe<srf::msgs::PoseWithCovarianceStamped>("initialpose", [&](const auto& m) {
      std::lock_guard<std::mutex> lock(mutex);
      poses.push_back(m);
    });
    srf::nodes::MapCatalog catalog(context, "map_catalog",
                                   {{"maps_directory", directory.string()}, {"list_period", 10.0}, {"state_file", state}});
    std::this_thread::sleep_for(std::chrono::milliseconds(2200));
    CHECK_EQ(std::string("room"), catalog.loaded_name());
    std::lock_guard<std::mutex> lock(mutex);
    CHECK(!poses.empty());
    if (!poses.empty()) {
      CHECK_NEAR(2.6, poses.back().pose.pose.position.x, 1e-9);
      CHECK_NEAR(0.01, poses.back().pose.covariance[0], 1e-9);
    }
  }
  // restore=map: 지도만 이어 받고 위치는 출발 마커 (시뮬레이터처럼 켤 때마다 출발점에 놓이는 로봇)
  {
    srf::Context context;
    srf::nodes::MapServer server(context, "map_server", {{"maps_directory", directory.string()}});
    srf::nodes::MapMarker markers(context, "map_marker");
    srf::Node client(context, "client");
    std::mutex mutex;
    std::vector<srf::msgs::PoseWithCovarianceStamped> poses;
    auto sub = client.subscribe<srf::msgs::PoseWithCovarianceStamped>("initialpose", [&](const auto& m) {
      std::lock_guard<std::mutex> lock(mutex);
      poses.push_back(m);
    });
    srf::nodes::MapCatalog catalog(context, "map_catalog",
                                   {{"maps_directory", directory.string()}, {"list_period", 10.0}, {"state_file", state},
                                    {"restore", std::string("map")}});
    std::this_thread::sleep_for(std::chrono::milliseconds(2200));
    CHECK_EQ(std::string("room"), catalog.loaded_name());
    {
      std::lock_guard<std::mutex> lock(mutex);
      CHECK(!poses.empty() && std::abs(poses.back().pose.pose.position.x - 1.25) < 1e-9);
    }
    client.call_service<srf::msgs::Empty, srf::msgs::Empty>("map_catalog/unload_map", srf::msgs::Empty{});
    CHECK(read_state()["map"].as_string().empty());  // 내리면 지도 없음으로
  }
  fs::remove_all(directory);
}
