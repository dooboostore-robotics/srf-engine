#include "srf_engine/cloud_io.hpp"
#include "srf_engine/util/i18n.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace srf_engine {

bool read_cloud(const msgs::PointCloud2& cloud, std::vector<std::array<float, 3>>& points,
                std::vector<std::array<std::uint8_t, 3>>& colors) {
  const auto field = [&](const char* name) -> const msgs::PointField* {
    for (const auto& f : cloud.fields)
      if (f.name == name && f.datatype == msgs::PointField::FLOAT32) return &f;
    return nullptr;
  };
  const auto* fx = field("x");
  const auto* fy = field("y");
  const auto* fz = field("z");
  const auto* frgb = field("rgb");
  const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (fx == nullptr || fy == nullptr || fz == nullptr || cloud.is_bigendian || cloud.point_step == 0 ||
      cloud.data.size() < count * cloud.point_step)
    return false;
  points.resize(count);
  colors.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    const std::uint8_t* p = cloud.data.data() + i * cloud.point_step;
    std::memcpy(&points[i][0], p + fx->offset, 4);
    std::memcpy(&points[i][1], p + fy->offset, 4);
    std::memcpy(&points[i][2], p + fz->offset, 4);
    std::uint32_t rgb = 0xb4b4b4;
    if (frgb != nullptr) std::memcpy(&rgb, p + frgb->offset, 4);
    colors[i] = {static_cast<std::uint8_t>((rgb >> 16) & 255), static_cast<std::uint8_t>((rgb >> 8) & 255), static_cast<std::uint8_t>(rgb & 255)};
  }
  return true;
}

msgs::PointCloud2 make_cloud(const std::vector<std::array<float, 3>>& points, const std::vector<std::array<std::uint8_t, 3>>& colors,
                                         const std::string& frame_id, double stamp) {
  using msgs::PointField;
  msgs::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  cloud.fields = {{"x", 0, PointField::FLOAT32, 1}, {"y", 4, PointField::FLOAT32, 1}, {"z", 8, PointField::FLOAT32, 1},
                  {"rgb", 12, PointField::FLOAT32, 1}};
  cloud.data.resize(points.size() * 16);
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::uint8_t* p = cloud.data.data() + i * 16;
    std::memcpy(p, points[i].data(), 12);
    const auto& c = i < colors.size() ? colors[i] : std::array<std::uint8_t, 3>{180, 180, 180};
    const std::uint32_t rgb = (std::uint32_t{c[0]} << 16) | (std::uint32_t{c[1]} << 8) | c[2];
    std::memcpy(p + 12, &rgb, 4);
  }
  return cloud;
}

bool read_viewpoints(const msgs::PointCloud2& cloud, std::vector<std::array<float, 3>>& viewpoints) {
  const msgs::PointField* f[3] = {nullptr, nullptr, nullptr};
  for (const auto& field : cloud.fields)
    for (int k = 0; k < 3; ++k)
      if (field.name == (k == 0 ? "vp_x" : k == 1 ? "vp_y" : "vp_z") && field.datatype == msgs::PointField::FLOAT32) f[k] = &field;
  const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (f[0] == nullptr || f[1] == nullptr || f[2] == nullptr || cloud.is_bigendian || cloud.point_step == 0 || cloud.data.size() < count * cloud.point_step)
    return false;
  viewpoints.resize(count);
  for (std::size_t i = 0; i < count; ++i)
    for (int k = 0; k < 3; ++k) std::memcpy(&viewpoints[i][static_cast<std::size_t>(k)], cloud.data.data() + i * cloud.point_step + f[k]->offset, 4);
  return true;
}

void add_viewpoints(msgs::PointCloud2& cloud, const std::vector<std::array<float, 3>>& viewpoints) {
  const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (viewpoints.size() != count || cloud.data.size() < count * cloud.point_step) throw i18n::ErrorOf<std::invalid_argument>("add_viewpoints: the numbers of points and viewpoints differ");
  const std::uint32_t old_step = cloud.point_step, step = old_step + 12;
  std::vector<std::uint8_t> data(count * step);
  for (std::size_t i = 0; i < count; ++i) {
    std::memcpy(data.data() + i * step, cloud.data.data() + i * old_step, old_step);
    std::memcpy(data.data() + i * step + old_step, viewpoints[i].data(), 12);
  }
  for (std::uint32_t k = 0; k < 3; ++k)
    cloud.fields.push_back({k == 0 ? "vp_x" : k == 1 ? "vp_y" : "vp_z", old_step + 4 * k, msgs::PointField::FLOAT32, 1});
  cloud.point_step = step;
  cloud.row_step = step * cloud.width;
  cloud.data = std::move(data);
}

namespace {
constexpr std::string_view kFillComment = "comment srf_fill_holes ";
}

bool write_ply(const std::string& path, const msgs::PointCloud2& cloud, const PlyMesh& mesh, std::size_t mesh_vertices) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!read_cloud(cloud, points, colors)) return false;
  const bool marked = mesh.filled > 0;
  const std::size_t seen = mesh.triangles.size() - std::min(mesh.filled, mesh.triangles.size());
  std::vector<char> guessed(points.size(), 0);  // 채운 면만 쓰는 꼭짓점
  for (std::size_t i = mesh.triangles.size(); i-- > 0;)
    for (const auto at : mesh.triangles[i])
      if (at < points.size()) guessed[at] = i >= seen;
  const std::string temp = path + ".tmp";
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    out << "ply\nformat binary_little_endian 1.0\n";
    if (mesh_vertices > 0) out << "comment srf_points " << points.size() - std::min(mesh_vertices, points.size()) << "\n";
    if (!mesh.triangles.empty() && !mesh.fill.empty()) out << kFillComment << mesh.fill << "\n";
    out << "element vertex " << points.size() << "\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
        << (marked ? "property uchar filled\n" : "");
    if (!mesh.triangles.empty()) out << "element face " << mesh.triangles.size() << "\nproperty list uchar int vertex_indices\n" << (marked ? "property uchar filled\n" : "");
    out << "end_header\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
      out.write(reinterpret_cast<const char*>(points[i].data()), 12);
      out.write(reinterpret_cast<const char*>(colors[i].data()), 3);
      if (marked) out.put(guessed[i]);
    }
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
      out.put(3);
      out.write(reinterpret_cast<const char*>(mesh.triangles[i].data()), 12);
      if (marked) out.put(i >= seen ? 1 : 0);
    }
    out.flush();
    if (out && (out.close(), std::rename(temp.c_str(), path.c_str()) == 0)) return true;
  }
  std::remove(temp.c_str());  // 디스크가 모자라다: 반쯤 적힌 것을 남기지 않는다 (앞 파일은 그대로)
  return false;
}

bool read_ply(const std::string& path, std::vector<std::array<float, 3>>& points, std::vector<std::array<std::uint8_t, 3>>& colors, PlyMesh* mesh) {
  points.clear(), colors.clear();
  if (mesh) *mesh = {};
  std::ifstream in(path, std::ios::binary);
  std::string line, properties;
  std::size_t count = 0, faces = 0, cloud_points = std::numeric_limits<std::size_t>::max();
  bool binary = false, ended = false;
  if (!std::getline(in, line) || line != "ply") return false;
  while (std::getline(in, line)) {
    if (line == "end_header") {
      ended = true;
      break;
    }
    if (line == "format binary_little_endian 1.0") binary = true;
    if (line.rfind("comment srf_points ", 0) == 0) cloud_points = std::strtoull(line.c_str() + 19, nullptr, 10);
    if (mesh && line.starts_with(kFillComment)) mesh->fill = line.substr(kFillComment.size());
    if (line.rfind("element vertex ", 0) == 0) count = std::strtoull(line.c_str() + 15, nullptr, 10);
    if (line.rfind("element face ", 0) == 0) faces = std::strtoull(line.c_str() + 13, nullptr, 10), properties += "face:";
    if (line.rfind("property ", 0) == 0) properties += line.substr(9) + ";";
  }
  const std::string vertex = "float x;float y;float z;uchar red;uchar green;uchar blue;", mark = "uchar filled;", face = "face:list uchar int vertex_indices;";
  const bool marked = properties == vertex + mark + face + mark;
  if (!ended || !binary || (!marked && properties != vertex && properties != vertex + face)) return false;
  const std::size_t vertex_bytes = marked ? 16 : 15, face_bytes = marked ? 14 : 13;
  const auto begin = in.tellg();
  in.seekg(0, std::ios::end);
  const auto size = static_cast<std::size_t>(in.tellg() - begin);
  if (begin < 0 || size / vertex_bytes < count || (size - vertex_bytes * count) / face_bytes < faces) return false;  // 머리말의 수를 믿기 전에 (파일이 잘렸거나 틀렸다)
  in.seekg(begin);
  points.resize(count), colors.resize(count);
  std::size_t kept = 0;
  for (std::size_t i = 0; i < count; ++i) {
    in.read(reinterpret_cast<char*>(points[kept].data()), 12);
    in.read(reinterpret_cast<char*>(colors[kept].data()), 3);
    const bool guessed = marked && in.get() != 0;
    if (mesh || (i < cloud_points && !guessed)) ++kept;
  }
  points.resize(kept), colors.resize(kept);
  if (!mesh) return static_cast<bool>(in);
  std::vector<std::array<std::uint32_t, 3>> filled;
  for (std::size_t i = 0; i < faces; ++i) {
    std::array<std::uint32_t, 3> triangle{};
    if (in.get() != 3) return false;
    in.read(reinterpret_cast<char*>(triangle.data()), 12);
    const bool guessed = marked && in.get() != 0;
    if (!in || triangle[0] >= count || triangle[1] >= count || triangle[2] >= count) return false;
    (guessed ? filled : mesh->triangles).push_back(triangle);
  }
  mesh->filled = filled.size();
  mesh->triangles.insert(mesh->triangles.end(), filled.begin(), filled.end());
  return static_cast<bool>(in);
}

PlyFaces read_ply_faces(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::string line;
  PlyFaces out;
  for (int n = 0; n < 30 && std::getline(in, line) && line != "end_header"; ++n) {
    if (line.starts_with(kFillComment)) out.fill = line.substr(kFillComment.size());
    if (line == "property uchar filled") out.filled = true;
    if (line.starts_with("element face ")) out.count = std::strtoull(line.c_str() + 13, nullptr, 10);
  }
  return out.count > 0 ? out : PlyFaces{};
}

bool ply_has_faces(const std::string& path) { return read_ply_faces(path).count > 0; }

}  // namespace srf_engine
