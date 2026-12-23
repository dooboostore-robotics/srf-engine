// read_cloud · make_cloud: what make_cloud packs, read_cloud gets back (points and colors), and a cloud without x · y · z is refused
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/keyframe_cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "test_framework.hpp"

using namespace srf_engine;

SRF_TEST(cloud_io_roundtrip) {
  const std::vector<std::array<float, 3>> points{{0.1F, -0.2F, 1.5F}, {1.0F, 2.0F, 3.0F}};
  const std::vector<std::array<std::uint8_t, 3>> colors{{255, 0, 10}, {1, 2, 3}};
  const auto cloud = make_cloud(points, colors, "map", 4.5);
  CHECK(cloud.header.frame_id == "map");
  CHECK(cloud.width == 2 && cloud.data.size() == 32);
  std::vector<std::array<float, 3>> p;
  std::vector<std::array<std::uint8_t, 3>> c;
  CHECK(read_cloud(cloud, p, c));
  CHECK(p == points);
  CHECK(c == colors);
  auto broken = cloud;
  broken.fields.erase(broken.fields.begin());  // no x
  CHECK(!read_cloud(broken, p, c));
}

SRF_TEST(cloud_io_writes_ply) {
  const auto path = (std::filesystem::temp_directory_path() / "srf_cloud_io.ply").string();
  CHECK(write_ply(path, make_cloud({{0.1F, -0.2F, 1.5F}, {1.0F, 2.0F, 3.0F}}, {{255, 0, 10}, {1, 2, 3}}, "map", 0.0)));
  std::ifstream in(path, std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto data = text.find("end_header\n");
  CHECK(text.find("element vertex 2\n") != std::string::npos);
  CHECK(data != std::string::npos && text.size() - (data + 11) == 2 * 15);  // 점마다 float 3 + uchar 3
  // read_ply gets back what write_ply wrote, and refuses a file cut short
  std::vector<std::array<float, 3>> p;
  std::vector<std::array<std::uint8_t, 3>> c;
  CHECK(read_ply(path, p, c));
  CHECK((p == std::vector<std::array<float, 3>>{{0.1F, -0.2F, 1.5F}, {1.0F, 2.0F, 3.0F}}));
  CHECK((c == std::vector<std::array<std::uint8_t, 3>>{{255, 0, 10}, {1, 2, 3}}));
  std::filesystem::resize_file(path, text.size() - 5);
  CHECK(!read_ply(path, p, c));
  CHECK(!read_ply(path + ".none", p, c));
  std::filesystem::remove(path);
}

SRF_TEST(cloud_io_viewpoints) {  // vp_x · vp_y · vp_z (PCL PointWithViewpoint): add_viewpoints 가 붙인 것을 read_viewpoints 가 돌려준다, 점 · 색은 그대로
  auto cloud = make_cloud({{0.1F, -0.2F, 1.5F}, {1.0F, 2.0F, 3.0F}}, {{255, 0, 10}, {1, 2, 3}}, "base_link", 1.0);
  std::vector<std::array<float, 3>> vp;
  CHECK(!read_viewpoints(cloud, vp));  // 없으면 false
  const std::vector<std::array<float, 3>> sensors{{0.1F, 0.0F, 0.3F}, {-0.1F, 0.0F, 0.3F}};
  add_viewpoints(cloud, sensors);
  CHECK(cloud.point_step == 28 && cloud.row_step == 56 && cloud.data.size() == 56);
  CHECK(read_viewpoints(cloud, vp));
  CHECK(vp == sensors);
  std::vector<std::array<float, 3>> p;
  std::vector<std::array<std::uint8_t, 3>> c;
  CHECK(read_cloud(cloud, p, c));
  CHECK(p[1] == (std::array<float, 3>{1.0F, 2.0F, 3.0F}) && c[0] == (std::array<std::uint8_t, 3>{255, 0, 10}));
  CHECK_THROWS_AS(add_viewpoints(cloud, {{0.0F, 0.0F, 0.0F}}), std::invalid_argument);
}

SRF_TEST(cloud_io_ply_holds_faces_next_to_the_points) {
  const auto path = (std::filesystem::temp_directory_path() / "srf_cloud_io_faces.ply").string();
  const std::vector<std::array<float, 3>> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0.5F}, {2, 2, 2}};
  const std::vector<std::array<std::uint8_t, 3>> colors{{1, 2, 3}, {4, 5, 6}, {7, 8, 9}, {10, 11, 12}, {13, 14, 15}};
  const std::vector<std::array<std::uint32_t, 3>> triangles{{0, 1, 2}, {1, 3, 2}, {1, 4, 3}};
  const auto cloud = make_cloud(points, colors, "map", 0.0);
  std::vector<std::array<float, 3>> p;
  std::vector<std::array<std::uint8_t, 3>> c;
  PlyMesh mesh;
  CHECK(write_ply(path, cloud, {triangles, 0}));
  CHECK(read_ply(path, p, c, &mesh));
  CHECK(p == points && c == colors && mesh.triangles == triangles && mesh.filled == 0);
  CHECK(ply_has_faces(path) && !ply_has_faces(path + ".none"));
  CHECK(read_ply(path, p, c));  // 점만 읽는 쪽 (map_server)
  CHECK(p == points && c == colors);
  std::filesystem::resize_file(path, std::filesystem::file_size(path) - 1);
  CHECK(!read_ply(path, p, c));
  CHECK(write_ply(path, cloud, {{{0, 1, 5}}, 0}));
  CHECK(!read_ply(path, p, c, &mesh));  // 없는 점을 가리키는 면
  CHECK(write_ply(path, cloud, {triangles, 1}));  // 마지막 면은 채운 것: 그 면만 쓰는 꼭짓점 (4) 은 점으로 치지 않는다
  CHECK(read_ply(path, p, c, &mesh));
  CHECK(p == points && mesh.triangles == triangles && mesh.filled == 1 && mesh.fill.empty());
  CHECK((read_ply_faces(path) == PlyFaces{3, true, ""}));  // 무엇으로 채웠는지 안 적은 옛 파일
  CHECK(read_ply(path, p, c));
  CHECK((p.size() == 4 && c.size() == 4 && p == std::vector<std::array<float, 3>>(points.begin(), points.begin() + 4)));
  CHECK(write_ply(path, cloud, {triangles, 0, "0.3"}));  // 채우라고 했는데 채울 구멍이 없었다
  CHECK((read_ply_faces(path) == PlyFaces{3, false, "0.3"}));
  CHECK(read_ply(path, p, c, &mesh) && mesh.fill == "0.3");
  CHECK(write_ply(path, cloud, {triangles, 1}, 4));  // 점은 하나, 나머지는 면의 꼭짓점
  CHECK(read_ply(path, p, c));
  CHECK(p.size() == 1 && c.size() == 1 && p[0] == points[0]);
  CHECK(read_ply(path, p, c, &mesh));
  CHECK(p == points && mesh.triangles == triangles && mesh.filled == 1);
  CHECK(write_ply(path, cloud));
  CHECK(read_ply(path, p, c, &mesh));
  CHECK(mesh.triangles.empty() && !ply_has_faces(path));
  std::filesystem::remove(path);
}

namespace {
// 카메라가 본 벽 (z = 1.5 + 0.2 x, 카메라 좌표) — 점 간격 5 mm, 색은 자리를 따라 바뀐다
void camera_view(std::vector<std::array<float, 3>>& points, std::vector<std::array<std::uint8_t, 3>>& colors) {
  for (int j = -100; j < 100; ++j)
    for (int i = -150; i < 150; ++i) {
      const float x = 0.005F * static_cast<float>(i), y = 0.005F * static_cast<float>(j);
      points.push_back({x, y, 1.5F + 0.2F * x});
      colors.push_back({static_cast<std::uint8_t>(i + 150), static_cast<std::uint8_t>(j + 100), 7});
    }
}
}  // namespace

SRF_TEST(keyframe_clouds_come_back_from_the_file) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  camera_view(points, colors);
  auto cloud = make_cloud(points, colors, "camera", 12.5);
  auto split = split_keyframe_cloud(cloud);
  CHECK(split_keyframe_cloud(cloud, 0.0, 0.0, [](double, double, double) { return true; }).empty());
  CHECK_EQ(std::size_t{1}, split.size());
  CHECK(split[0].angle_step > 0.0F);
  CHECK(split[0].points.size() > points.size() / 4 && split[0].points.size() < points.size() * 2 / 3);  // 칸 = 점 간격의 1.5 배 → 1 / 2.25
  split[0].map_from_sensor = {{1.0, -2.0, 1.3}, math::from_rpy(0.1, 0.2, 2.0)};
  // 솎지 않는 것: 둘레를 다 보는 라이다. 거리 상한도
  std::vector<std::array<float, 3>> ring;
  for (int k = 0; k < 360; ++k) ring.push_back({static_cast<float>(5.0 * std::cos(k / 57.3)), static_cast<float>(5.0 * std::sin(k / 57.3)), 0.1F * static_cast<float>(k % 5)});
  ring.push_back({50.0F, 0.0F, 0.0F});
  auto lidar = split_keyframe_cloud(make_cloud(ring, std::vector<std::array<std::uint8_t, 3>>(ring.size(), {0, 0, 0}), "lidar", 12.6), 0.0, 20.0);
  CHECK_EQ(std::size_t{1}, lidar.size());
  CHECK_EQ(0.0F, lidar[0].angle_step);
  CHECK_EQ(std::size_t{360}, lidar[0].points.size());
  split.push_back(lidar[0]);

  std::vector<PackedKeyframeCloud> packed;
  for (const auto& s : split) packed.push_back(pack_keyframe_cloud(s));
  CHECK(packed[0].body->size() < split[0].points.size() * 9);
  const auto path = (std::filesystem::temp_directory_path() / "srf_keyframe_clouds.bin").string();
  CHECK(write_keyframe_clouds(path, packed));
  std::vector<KeyframeCloud> back;
  CHECK(read_keyframe_clouds(path, [&](KeyframeCloud&& c, std::size_t total) { back.push_back(std::move(c)); return total == 2; }));
  CHECK(!read_keyframe_clouds(path, [](KeyframeCloud&&, std::size_t) { return false; }));
  CHECK_EQ(split.size(), back.size());
  for (std::size_t n = 0; n < back.size(); ++n) {
    CHECK(back[n].stamp == split[n].stamp && back[n].angle_step == split[n].angle_step && back[n].colors == split[n].colors);
    CHECK(back[n].map_from_sensor.translation.x == split[n].map_from_sensor.translation.x && back[n].map_from_sensor.rotation.w == split[n].map_from_sensor.rotation.w);
    CHECK_EQ(split[n].points.size(), back[n].points.size());
    float worst = 0.0F;
    for (std::size_t i = 0; i < back[n].points.size(); ++i)
      for (std::size_t k = 0; k < 3; ++k) worst = std::max(worst, std::abs(back[n].points[i][k] - split[n].points[i][k]));
    CHECK(worst < 0.0005F);
  }

  // 남이 준 바이트: 잘린 것 · 한 바이트 바뀐 것 (어디든) · 다른 판은 거절하고 죽지 않는다
  std::ifstream in(path, std::ios::binary);
  const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto refused = [](const std::string& text) {
    KeyframeCloudReader reader;
    try {
      for (std::size_t at = 0; at < text.size(); at += 1000) {
        reader.feed(reinterpret_cast<const std::uint8_t*>(text.data()) + at, std::min<std::size_t>(1000, text.size() - at));
        while (reader.next()) {
        }
      }
    } catch (const std::runtime_error&) {
      return true;
    }
    return !reader.done();
  };
  CHECK(!refused(bytes));
  CHECK(refused(bytes.substr(0, bytes.size() - 1)));
  CHECK(refused(bytes.substr(0, 10)));
  for (std::size_t at = 0; at < bytes.size(); at += at < 100 ? 1 : 997) {
    auto wrong = bytes;
    wrong[at] = static_cast<char>(wrong[at] ^ 0x41);
    CHECK(refused(wrong));
  }
  std::filesystem::remove(path);
  CHECK(!write_keyframe_clouds("/no/such/folder/x.bin", packed));
}

SRF_TEST(keyframe_clouds_split_a_merged_cloud_by_sensor) {  // 카메라 둘을 base_link (x 앞) 로 합친 구름 (vp_*): 센서마다 하나, 그 카메라가 보는 쪽이 z
  std::vector<std::array<float, 3>> view, points, viewpoints;
  std::vector<std::array<std::uint8_t, 3>> view_colors, colors;
  camera_view(view, view_colors);
  for (const float side : {1.0F, -1.0F})
    for (std::size_t n = 0; n < view.size(); ++n) {
      points.push_back({side * (0.1F + view[n][2]), -side * view[n][0], 0.5F - view[n][1]});
      colors.push_back(view_colors[n]), viewpoints.push_back({side * 0.1F, 0.0F, 0.5F});
    }
  auto cloud = make_cloud(points, colors, "base_link", 1.0);
  add_viewpoints(cloud, viewpoints);
  const auto split = split_keyframe_cloud(cloud);
  CHECK_EQ(std::size_t{2}, split.size());
  for (const auto& s : split) {
    CHECK(s.angle_step > 0.0F && s.points.size() > view.size() / 4);
    CHECK_NEAR(0.1, std::abs(s.map_from_sensor.translation.x), 1e-6);
    double worst = 0.0;  // 되돌리면 벽 위
    for (const auto& p : s.points) {
      const auto q = math::apply(s.map_from_sensor, msgs::Vector3{p[0], p[1], p[2]});
      const double side = s.map_from_sensor.translation.x > 0 ? 1.0 : -1.0;
      worst = std::max(worst, std::abs(side * q.x - 0.1 - (1.5 + 0.2 * (-side * q.y))));
    }
    CHECK(worst < 1e-3);
  }
}
