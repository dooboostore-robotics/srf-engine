// nvblox_msgs/Mesh: 블록으로 나누기, 와이어를 오가도 모양이 그대로인가 (좌표 16 비트 · 법선과 색 8 비트), 깨진 본문을 거절하는가
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/msgs/nvblox_msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "test_framework.hpp"

namespace {
using srf_engine::msgs::nvblox_msgs::make_mesh;
using srf_engine::msgs::nvblox_msgs::Mesh;

struct Grid {  // 2 cm 격자의 물결 면
  std::vector<std::array<float, 3>> vertices, normals;
  std::vector<std::array<std::uint8_t, 3>> colors;
  std::vector<std::array<std::uint32_t, 3>> triangles;
  explicit Grid(std::uint32_t side) {
    for (std::uint32_t y = 0; y < side; ++y)
      for (std::uint32_t x = 0; x < side; ++x) {
        vertices.push_back({0.02F * static_cast<float>(x) - 1.0F, 0.02F * static_cast<float>(y) - 3.0F, 0.05F * std::sin(0.3F * static_cast<float>(x + y))});
        normals.push_back({0.6F, -0.0F, 0.8F}), colors.push_back({static_cast<std::uint8_t>(x), static_cast<std::uint8_t>(y), 200});
      }
    for (std::uint32_t y = 0; y + 1 < side; ++y)
      for (std::uint32_t x = 0; x + 1 < side; ++x) {
        const auto i = y * side + x;
        triangles.push_back({i, i + 1, i + side + 1}), triangles.push_back({i, i + side + 1, i + side});
      }
  }
};
const srf_engine::net::TopicType& codec() { return *srf_engine::net::find_topic_type(std::type_index(typeid(Mesh))); }
std::vector<std::uint8_t> bytes_of(const Mesh& mesh) {
  srf_engine::net::RpcWriter writer;
  codec().encode(writer, &mesh);
  return writer.data;
}
std::shared_ptr<const Mesh> back(const std::vector<std::uint8_t>& bytes) { return std::static_pointer_cast<const Mesh>(codec().decode(bytes.data(), bytes.size())); }
float apart(const srf_engine::msgs::Point32& a, const srf_engine::msgs::Point32& b) { return std::max({std::abs(a.x - b.x), std::abs(a.y - b.y), std::abs(a.z - b.z)}); }
}  // namespace

SRF_TEST(nvblox_loaded_mesh_tells_the_size_of_every_filled_hole) {
  // 본 삼각형 하나, 채운 조각 셋: 모서리를 나눈 두 삼각형 (대각선 0.5 m) · 그것과 꼭짓점 하나로만 닿은 작은 것 (0.05 m) · 12 m 짜리
  const std::vector<std::array<float, 3>> v{{1, 1, 0}, {1.3F, 1, 0}, {1.3F, 1.4F, 0}, {1, 1.4F, 0}, {0.96F, 1, 0}, {0.96F, 0.97F, 0}, {5, 5, 0}, {17, 5, 0}, {11, 6, 0}};
  const std::vector<std::array<std::uint32_t, 3>> triangles{{0, 1, 2}, {0, 1, 2}, {0, 2, 3}, {0, 4, 5}, {6, 7, 8}};
  const Mesh mesh = make_mesh(v, {}, std::vector<std::array<std::uint8_t, 3>>(v.size()), triangles, 4, 100.0F, "map", 7.0, true);
  const auto kind = [&](std::size_t t, std::size_t k) { return static_cast<int>(std::lround(mesh.blocks[0].colors[static_cast<std::size_t>(mesh.blocks[0].triangles[3 * t + k])].a * 255.0F)); };
  const auto size = [](double d) { return static_cast<int>(2.0 + std::ceil(100.0 * std::log10(d / 0.01) / 3.0 - 1e-3)); };
  CHECK_EQ(std::size_t{1}, mesh.blocks.size());
  for (std::size_t k = 0; k < 3; ++k) {
    CHECK_EQ(230, kind(0, k));
    CHECK(kind(1, k) == size(0.5) && kind(2, k) == size(0.5));
    CHECK_EQ(size(0.05), kind(3, k));  // 꼭짓점 0 을 같이 써도 제 지름
    CHECK_EQ(102, kind(4, k));
  }
}

SRF_TEST(nvblox_mesh_splits_into_blocks_that_hold_every_triangle) {
  const Grid grid(60);
  const Mesh mesh = make_mesh(grid.vertices, grid.normals, grid.colors, grid.triangles, 100, 0.24F, "map", 7.0);
  CHECK(mesh.clear);
  CHECK_EQ(mesh.block_indices.size(), mesh.blocks.size());
  CHECK(mesh.blocks.size() > 20);
  std::size_t triangles = 0, filled = 0;
  for (std::size_t b = 0; b < mesh.blocks.size(); ++b) {
    const auto& block = mesh.blocks[b];
    CHECK_EQ(block.vertices.size(), block.colors.size());
    CHECK_EQ(block.vertices.size(), block.normals.size());
    triangles += block.triangles.size() / 3;
    for (const auto i : block.triangles) CHECK(i >= 0 && static_cast<std::size_t>(i) < block.vertices.size());
    for (const auto& v : block.vertices) CHECK(std::abs(v.x - (static_cast<float>(mesh.block_indices[b].x) + 0.5F) * 0.24F) < 0.12F + 0.03F);
    for (std::size_t i = 0; i < block.triangles.size(); i += 3) {  // 채운 면은 꼭짓점 셋이 다 0.5, 본 면은 다 1
      const auto a = [&](std::size_t k) { return block.colors[static_cast<std::size_t>(block.triangles[i + k])].a; };
      CHECK(a(0) == a(1) && a(1) == a(2) && (a(0) == 1.0F || a(0) == 0.5F));
      filled += a(0) == 0.5F;
    }
  }
  CHECK_EQ(grid.triangles.size(), triangles);
  CHECK_EQ(std::size_t{100}, filled);
  CHECK_NEAR(0.9, make_mesh(grid.vertices, {}, grid.colors, grid.triangles, 0, 0.24F, "map", 7.0, true).blocks[0].colors[0].a, 1e-6);
  for (const int wrong : {0, 1, 2}) {
    bool thrown = false;
    try {
      auto t = grid.triangles;
      if (wrong == 0) t[3][1] = static_cast<std::uint32_t>(grid.vertices.size());
      (void)make_mesh(grid.vertices, grid.normals, grid.colors, t, wrong == 1 ? t.size() + 1 : 0, wrong == 2 ? 0.0F : 0.24F, "map", 0.0);
    } catch (const std::invalid_argument&) {
      thrown = true;
    }
    CHECK(thrown);
  }
}

SRF_TEST(nvblox_mesh_survives_the_wire) {
  for (const std::uint32_t side : {60U, 300U}) {  // 300: 한 블록에 꼭짓점이 65536 을 넘는다 (번호 4 바이트)
    const Grid grid(side);
    Mesh mesh = make_mesh(grid.vertices, grid.normals, grid.colors, grid.triangles, 0, side == 60 ? 0.24F : 100.0F, "map", 7.0);
    mesh.clear = side == 60, mesh.seq = 41;
    mesh.blocks.push_back({}), mesh.block_indices.push_back({-5, 6, -7});  // 지우는 블록
    mesh.blocks.push_back(mesh.blocks[0]), mesh.block_indices.push_back({1, 2, 3});
    mesh.blocks.back().normals.clear(), mesh.blocks.back().colors.clear();
    const auto bytes = bytes_of(mesh);
    const auto got = back(bytes);
    CHECK(got != nullptr);
    if (!got) continue;
    CHECK_EQ(std::string("map"), got->header.frame_id);
    CHECK_EQ(41U, got->seq);
    CHECK_EQ(mesh.clear, got->clear);
    CHECK_EQ(mesh.blocks.size(), got->blocks.size());
    float worst = 0.0F, normal = 0.0F, color = 0.0F;
    for (std::size_t b = 0; b < mesh.blocks.size() && b < got->blocks.size(); ++b) {
      const auto &from = mesh.blocks[b], &to = got->blocks[b];
      CHECK(mesh.block_indices[b].x == got->block_indices[b].x && mesh.block_indices[b].y == got->block_indices[b].y && mesh.block_indices[b].z == got->block_indices[b].z);
      CHECK(from.triangles == to.triangles);
      CHECK_EQ(from.vertices.size(), to.vertices.size());
      CHECK_EQ(from.normals.size(), to.normals.size());
      CHECK_EQ(from.colors.size(), to.colors.size());
      for (std::size_t i = 0; i < from.vertices.size() && i < to.vertices.size(); ++i) worst = std::max(worst, apart(from.vertices[i], to.vertices[i]));
      for (std::size_t i = 0; i < from.normals.size() && i < to.normals.size(); ++i) normal = std::max(normal, apart(from.normals[i], to.normals[i]));
      for (std::size_t i = 0; i < from.colors.size() && i < to.colors.size(); ++i) color = std::max({color, std::abs(from.colors[i].r - to.colors[i].r), std::abs(from.colors[i].g - to.colors[i].g), std::abs(from.colors[i].a - to.colors[i].a)});
    }
    CHECK(worst < (side == 60 ? 1e-5F : 2e-4F));
    CHECK(normal < 0.005F);
    CHECK(color < 1e-5F);
  }
}

SRF_TEST(nvblox_mesh_rejects_a_broken_body) {
  const Grid grid(20);
  const auto bytes = bytes_of(make_mesh(grid.vertices, grid.normals, grid.colors, grid.triangles, 0, 0.24F, "map", 7.0));
  CHECK(back(bytes) != nullptr);
  for (const std::size_t size : {std::size_t{0}, std::size_t{10}, std::size_t{60}, bytes.size() / 2, bytes.size() - 1}) CHECK(back({bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(size)}) == nullptr);
  auto longer = bytes;
  longer.push_back(0);
  CHECK(back(longer) == nullptr);
  constexpr std::size_t kHead = 8 + 2 + 3 + 4 + 4 + 1 + 1;  // header ("map") · seq · block_size · clear · 번호 바이트
  auto many = bytes;
  for (std::size_t k = 0; k < 4; ++k) many[kHead + k] = 0xFF;  // 블록 수
  CHECK(back(many) == nullptr);
  auto huge = bytes;
  for (std::size_t k = 0; k < 4; ++k) huge[kHead + 4 + 12 + k] = 0xFF;  // 첫 블록의 꼭짓점 수
  CHECK(back(huge) == nullptr);
  auto index = bytes;
  index[index.size() - 1] = 0x7F;  // 마지막 번호의 높은 바이트: 없는 꼭짓점
  CHECK(back(index) == nullptr);
  std::string text;
  codec().to_json(text, back(bytes).get());
  CHECK(text.find("\"triangles\":722") != std::string::npos);
  CHECK(text.size() < 300);  // 바이트를 글로 풀지 않는다
}
