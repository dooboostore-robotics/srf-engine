#include "srf_engine/msgs/nvblox_msgs.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace srf_engine::msgs::nvblox_msgs {

namespace {
// 채운 삼각형마다 그것이 든 조각의 지름 (담는 공 — fill_holes 가 고리를 재는 법과 같다) → 색의 a × 255
std::vector<std::uint8_t> hole_sizes(const std::vector<std::array<float, 3>>& vertices, const std::vector<std::array<std::uint32_t, 3>>& triangles, std::size_t filled) {
  const std::size_t first = triangles.size() - filled;
  std::vector<std::pair<std::uint64_t, std::uint32_t>> edges;  // 모서리 (작은 번호 · 큰 번호), 채운 삼각형
  edges.reserve(filled * 3);
  std::vector<std::uint32_t> parent(filled);
  for (std::uint32_t t = 0; t < filled; ++t) {
    parent[t] = t;
    const auto& v = triangles[first + t];
    for (std::size_t k = 0; k < 3; ++k) edges.emplace_back(std::uint64_t{std::min(v[k], v[(k + 1) % 3])} << 32 | std::max(v[k], v[(k + 1) % 3]), t);
  }
  std::sort(edges.begin(), edges.end());
  const auto root = [&parent](std::uint32_t t) {
    while (parent[t] != t) t = parent[t] = parent[parent[t]];
    return t;
  };
  for (std::size_t i = 1; i < edges.size(); ++i)
    if (edges[i].first == edges[i - 1].first) parent[root(edges[i].second)] = root(edges[i - 1].second);
  struct Piece {
    std::array<float, 3> low{1e30F, 1e30F, 1e30F}, high{-1e30F, -1e30F, -1e30F};
    double radius = 0.0;
  };
  std::vector<Piece> pieces(filled);
  for (std::uint32_t t = 0; t < filled; ++t)
    for (auto& piece = pieces[root(t)]; const auto i : triangles[first + t])
      for (std::size_t k = 0; k < 3; ++k) piece.low[k] = std::min(piece.low[k], vertices[i][k]), piece.high[k] = std::max(piece.high[k], vertices[i][k]);
  for (std::uint32_t t = 0; t < filled; ++t)
    for (auto& piece = pieces[root(t)]; const auto i : triangles[first + t]) {
      const auto off = [&](std::size_t k) { return vertices[i][k] - 0.5 * (double{piece.low[k]} + piece.high[k]); };
      piece.radius = std::max(piece.radius, std::hypot(off(0), off(1), off(2)));
    }
  std::vector<std::uint8_t> out(filled);
  for (std::uint32_t t = 0; t < filled; ++t)  // 1 cm – 10 m 를 100 단계로 (한 단계 7 %, 올림)
    out[t] = static_cast<std::uint8_t>(std::clamp(2.0 + std::ceil(100.0 * std::log10(std::max(2.0 * pieces[root(t)].radius, 0.01) / 0.01) / 3.0 - 1e-6), 2.0, 102.0));
  return out;
}
}  // namespace

Mesh make_mesh(const std::vector<std::array<float, 3>>& vertices, const std::vector<std::array<float, 3>>& normals, const std::vector<std::array<std::uint8_t, 3>>& colors,
               const std::vector<std::array<std::uint32_t, 3>>& triangles, std::size_t filled, float block_size_m, const std::string& frame_id, double stamp, bool loaded) {
  const auto fits = [&](std::size_t n) { return n == 0 || n == vertices.size(); };
  if (!(block_size_m > 0.0F) || !fits(normals.size()) || !fits(colors.size()) || filled > triangles.size()) throw std::invalid_argument("make_mesh: 배열의 길이나 블록 크기가 맞지 않는다");
  std::map<std::array<std::int32_t, 3>, std::vector<std::uint32_t>> parts;  // 블록 → 삼각형 (번호 차례라 같은 메시는 같은 바이트가 된다)
  for (std::uint32_t t = 0; t < triangles.size(); ++t) {
    std::array<std::int32_t, 3> key{};
    for (const auto i : triangles[t])
      if (i >= vertices.size()) throw std::invalid_argument("make_mesh: 없는 꼭짓점을 가리키는 삼각형");
    for (std::size_t k = 0; k < 3; ++k)
      key[k] = static_cast<std::int32_t>(std::floor((vertices[triangles[t][0]][k] + vertices[triangles[t][1]][k] + vertices[triangles[t][2]][k]) / (3.0F * block_size_m)));
    parts[key].push_back(t);
  }
  Mesh mesh;
  mesh.header = {stamp, frame_id};
  mesh.block_size_m = block_size_m;
  mesh.clear = true;
  mesh.block_indices.reserve(parts.size()), mesh.blocks.reserve(parts.size());
  const auto sizes = loaded ? hole_sizes(vertices, triangles, filled) : std::vector<std::uint8_t>{};
  std::unordered_map<std::uint64_t, std::int32_t> local;  // 꼭짓점 번호 × 256 + 면의 종류 (0 = 본 면)
  for (const auto& [key, part] : parts) {
    MeshBlock block;
    local.clear();
    block.triangles.reserve(part.size() * 3);
    for (const auto t : part) {
      const bool made = t >= triangles.size() - filled;
      const std::uint8_t kind = !made ? 0 : loaded ? sizes[t - (triangles.size() - filled)] : 1;
      const float alpha = loaded ? (made ? static_cast<float>(kind) / 255.0F : 0.9F) : (made ? 0.5F : 1.0F);
      for (const auto i : triangles[t]) {
        const auto [at, fresh] = local.emplace(std::uint64_t{i} * 256 + kind, static_cast<std::int32_t>(block.vertices.size()));
        if (fresh) {
          block.vertices.push_back({vertices[i][0], vertices[i][1], vertices[i][2]});
          if (!normals.empty()) block.normals.push_back({normals[i][0], normals[i][1], normals[i][2]});
          if (!colors.empty()) block.colors.push_back({static_cast<float>(colors[i][0]) / 255.0F, static_cast<float>(colors[i][1]) / 255.0F, static_cast<float>(colors[i][2]) / 255.0F, alpha});
        }
        block.triangles.push_back(at->second);
      }
    }
    mesh.block_indices.push_back({key[0], key[1], key[2]});
    mesh.blocks.push_back(std::move(block));
  }
  return mesh;
}

std::vector<Mesh> split_mesh(Mesh whole, std::size_t max_bytes) {
  std::vector<Mesh> parts(1);
  std::size_t bytes = 0;
  for (std::size_t b = 0; b < whole.blocks.size(); ++b) {
    const std::size_t size = 45 + 13 * whole.blocks[b].vertices.size() + 2 * whole.blocks[b].triangles.size();  // topic_codec 이 줄여 쓰는 크기
    if (bytes > 0 && bytes + size > max_bytes) parts.emplace_back(), bytes = 0;
    bytes += size;
    parts.back().block_indices.push_back(whole.block_indices[b]), parts.back().blocks.push_back(std::move(whole.blocks[b]));
  }
  for (auto& part : parts) part.header = whole.header, part.block_size_m = whole.block_size_m;
  parts.front().clear = whole.clear;
  return parts;
}

}  // namespace srf_engine::msgs::nvblox_msgs
