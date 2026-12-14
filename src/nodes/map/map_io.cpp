#include "srf_engine/nodes/map/map_io.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/tf/math.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_engine::nodes {

namespace {

constexpr double kFreeThresh = 0.196;
constexpr double kOccupiedThresh = 0.65;
constexpr int kWallPixel = 0;
constexpr int kFreePixel = 254;
constexpr int kUnknownPixel = 205;

// map.yaml 값 읽기 (srf_engine::yaml 트리)
double number(const Json& values, const std::string& key, double fallback) {
  if (!values.contains(key)) {
    return fallback;
  }
  if (!values[key].is_number()) {
    throw MapIoError("yaml 값이 숫자가 아니다: " + key + "=" + values[key].dump());
  }
  return values[key].as_double();
}

std::vector<double> number_list(const Json& values, const std::string& key) {
  if (!values.contains(key) || !values[key].is_array()) {
    throw MapIoError("yaml 리스트가 아니다: " + key);
  }
  std::vector<double> items;
  for (const auto& item : values[key].as_array()) {
    if (!item.is_number()) {
      throw MapIoError("yaml 리스트 값이 숫자가 아니다: " + key);
    }
    items.push_back(item.as_double());
  }
  return items;
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw MapIoError("파일을 읽을 수 없다: " + path.string());
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

struct Pgm {
  int width = 0;
  int height = 0;
  std::string pixels;
};

Pgm read_pgm(const std::filesystem::path& path) {
  const std::string data = read_file(path);
  std::vector<std::string> tokens;
  std::size_t index = 0;
  while (tokens.size() < 4) {
    while (index < data.size() && std::isspace(static_cast<unsigned char>(data[index])) != 0) {
      ++index;
    }
    if (index >= data.size()) {
      throw MapIoError("PGM 헤더가 모자란다: " + path.string());
    }
    if (data[index] == '#') {
      index = data.find('\n', index);
      if (index == std::string::npos) {
        throw MapIoError("PGM 주석이 끝나지 않는다: " + path.string());
      }
      ++index;
      continue;
    }
    const std::size_t start = index;
    while (index < data.size() && std::isspace(static_cast<unsigned char>(data[index])) == 0) {
      ++index;
    }
    tokens.push_back(data.substr(start, index - start));
  }
  if (tokens[0] != "P5" || tokens[3] != "255") {
    throw MapIoError("8비트 P5 PGM만 읽는다: " + path.string());
  }
  Pgm pgm;
  try {
    pgm.width = std::stoi(tokens[1]);
    pgm.height = std::stoi(tokens[2]);
  } catch (...) {
    throw MapIoError("PGM 크기가 숫자가 아니다: " + path.string());
  }
  const std::size_t pixels_start = index + 1;  // 최댓값 뒤 공백 한 칸
  if (pgm.width <= 0 || pgm.height <= 0 ||
      data.size() < pixels_start + static_cast<std::size_t>(pgm.width) * static_cast<std::size_t>(pgm.height)) {
    throw MapIoError("PGM 픽셀 수가 모자란다: " + path.string());
  }
  pgm.pixels = data.substr(pixels_start, static_cast<std::size_t>(pgm.width) * static_cast<std::size_t>(pgm.height));
  return pgm;
}

}  // namespace

msgs::OccupancyGrid load_map(const std::string& yaml_path, const std::string& frame_id, double stamp) {
  const std::filesystem::path yaml_file(yaml_path);
  Json values;
  try {
    values = srf_engine::yaml::parse(read_file(yaml_file));
  } catch (const srf_engine::yaml::Error& error) {
    throw MapIoError(std::string(error.what()) + ": " + yaml_path);
  }
  if (!values.is_object() || !values.contains("image") || !values["image"].is_string()) {
    throw MapIoError("yaml에 image가 없다: " + yaml_path);
  }
  const std::string image = values["image"].as_string();
  const std::string mode = values.contains("mode") ? values["mode"].as_string() : "trinary";
  if (mode != "trinary") {
    throw MapIoError("mode는 trinary만 지원한다: " + mode);
  }
  const double resolution = number(values, "resolution", 0.0);
  if (!(resolution > 0.0)) {
    throw MapIoError("resolution이 0 이하다: " + yaml_path);
  }
  const std::vector<double> origin = number_list(values, "origin");
  if (origin.size() != 3) {
    throw MapIoError("origin은 [x, y, yaw]여야 한다: " + yaml_path);
  }
  const int negate = static_cast<int>(number(values, "negate", 0.0));
  const double free_thresh = number(values, "free_thresh", kFreeThresh);
  const double occupied_thresh = number(values, "occupied_thresh", kOccupiedThresh);
  const Pgm pgm = read_pgm(yaml_file.parent_path() / image);

  msgs::OccupancyGrid grid;
  grid.header.stamp = stamp;
  grid.header.frame_id = frame_id;
  grid.info.map_load_time = stamp;
  grid.info.resolution = resolution;
  grid.info.width = static_cast<std::uint32_t>(pgm.width);
  grid.info.height = static_cast<std::uint32_t>(pgm.height);
  grid.info.origin.position = {origin[0], origin[1], 0.0};
  grid.info.origin.orientation = tfmath::from_yaw(origin[2]);
  grid.data.resize(static_cast<std::size_t>(pgm.width) * static_cast<std::size_t>(pgm.height), static_cast<std::int8_t>(-1));
  for (int y = 0; y < pgm.height; ++y) {
    for (int x = 0; x < pgm.width; ++x) {
      const int pixel = static_cast<unsigned char>(pgm.pixels[static_cast<std::size_t>((pgm.height - 1 - y) * pgm.width + x)]);
      const double occupied = negate != 0 ? static_cast<double>(pixel) / 255.0 : (255.0 - static_cast<double>(pixel)) / 255.0;
      grid.data[static_cast<std::size_t>(y) * pgm.width + x] =
          occupied > occupied_thresh ? static_cast<std::int8_t>(100)
                                     : (occupied < free_thresh ? static_cast<std::int8_t>(0) : static_cast<std::int8_t>(-1));
    }
  }
  return grid;
}

std::string save_map(const msgs::OccupancyGrid& grid, const std::string& path_without_extension, double free_thresh,
                     double occupied_thresh) {
  const auto& info = grid.info;
  if (info.width == 0 || info.height == 0 ||
      grid.data.size() != static_cast<std::size_t>(info.width) * static_cast<std::size_t>(info.height)) {
    throw MapIoError("지도 크기와 칸 수가 맞지 않는다");
  }
  const std::filesystem::path base(path_without_extension);
  if (!base.parent_path().empty()) {
    std::filesystem::create_directories(base.parent_path());
  }
  const std::filesystem::path image = base.string() + ".pgm";
  {
    std::ofstream stream(image, std::ios::binary);
    if (!stream) {
      throw MapIoError("PGM을 쓸 수 없다: " + image.string());
    }
    stream << "P5\n# CREATOR: srf map_saver " << std::fixed << std::setprecision(3) << info.resolution
           << " m/pix\n" << info.width << " " << info.height << "\n255\n";
    for (int y = static_cast<int>(info.height) - 1; y >= 0; --y) {
      for (std::uint32_t x = 0; x < info.width; ++x) {
        const int value = grid.data[static_cast<std::size_t>(y) * info.width + x];
        const int pixel = value < 0 ? kUnknownPixel
                                    : (value >= occupied_thresh * 100.0 ? kWallPixel
                                                                       : (value <= free_thresh * 100.0 ? kFreePixel : kUnknownPixel));
        stream.put(static_cast<char>(pixel));
      }
    }
  }
  const std::filesystem::path yaml = base.string() + ".yaml";
  {
    std::ofstream stream(yaml);
    if (!stream) {
      throw MapIoError("yaml을 쓸 수 없다: " + yaml.string());
    }
    stream << "image: " << image.filename().string() << "\n"
           << "mode: trinary\n"
           << "resolution: " << std::setprecision(17) << info.resolution << "\n"
           << "origin: [" << info.origin.position.x << ", " << info.origin.position.y << ", "
           << tfmath::yaw_of(info.origin.orientation) << "]\n"
           << "negate: 0\n"
           << "occupied_thresh: " << occupied_thresh << "\n"
           << "free_thresh: " << free_thresh << "\n";
  }
  return yaml.string();
}

}  // namespace srf_engine::nodes
