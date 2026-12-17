#include "srf_engine/cloud_io.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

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

bool write_ply(const std::string& path, const msgs::PointCloud2& cloud) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!read_cloud(cloud, points, colors)) return false;
  const std::string temp = path + ".tmp";
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    out << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size()
        << "\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
      out.write(reinterpret_cast<const char*>(points[i].data()), 12);
      out.write(reinterpret_cast<const char*>(colors[i].data()), 3);
    }
    if (!out) return false;
  }
  return std::rename(temp.c_str(), path.c_str()) == 0;
}

bool read_ply(const std::string& path, std::vector<std::array<float, 3>>& points, std::vector<std::array<std::uint8_t, 3>>& colors) {
  points.clear(), colors.clear();
  std::ifstream in(path, std::ios::binary);
  std::string line, properties;
  std::size_t count = 0;
  bool binary = false, ended = false;
  if (!std::getline(in, line) || line != "ply") return false;
  while (std::getline(in, line)) {
    if (line == "end_header") {
      ended = true;
      break;
    }
    if (line == "format binary_little_endian 1.0") binary = true;
    if (line.rfind("element vertex ", 0) == 0) count = std::strtoull(line.c_str() + 15, nullptr, 10);
    if (line.rfind("property ", 0) == 0) properties += line.substr(9) + ";";
  }
  if (!ended || !binary || properties != "float x;float y;float z;uchar red;uchar green;uchar blue;") return false;
  const auto begin = in.tellg();
  in.seekg(0, std::ios::end);
  if (begin < 0 || static_cast<std::size_t>(in.tellg() - begin) / 15 < count) return false;  // 머리말의 점 수를 믿기 전에 (파일이 잘렸거나 틀렸다)
  in.seekg(begin);
  points.resize(count), colors.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    in.read(reinterpret_cast<char*>(points[i].data()), 12);
    in.read(reinterpret_cast<char*>(colors[i].data()), 3);
  }
  return static_cast<bool>(in);
}

}  // namespace srf_engine
