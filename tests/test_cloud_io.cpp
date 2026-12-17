// read_cloud · make_cloud: what make_cloud packs, read_cloud gets back (points and colors), and a cloud without x · y · z is refused
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "srf_engine/cloud_io.hpp"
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
