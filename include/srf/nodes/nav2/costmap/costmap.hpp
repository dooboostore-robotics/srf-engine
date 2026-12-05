#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"

namespace srf::nodes::nav2 {

// nav2_costmap_2d의 Costmap2D 흉내: 칸마다 0~255 비용.
inline constexpr std::uint8_t FREE_SPACE = 0;
inline constexpr std::uint8_t INSCRIBED_INFLATED_OBSTACLE = 253;
inline constexpr std::uint8_t LETHAL_OBSTACLE = 254;
inline constexpr std::uint8_t NO_INFORMATION = 255;
inline constexpr int LETHAL_THRESHOLD = 65;  // OccupancyGrid 65% 이상 = 벽

// 비용 -> OccupancyGrid 값 (nav2의 cost_translation_table과 같은 규칙).
std::int8_t translate_cost(std::uint8_t cost);

// (x, y)부터 (x1, y1) 앞까지 지나는 칸 (Bresenham, 끝 칸은 빼고).
void line_cell(int x, int y, int x1, int y1, std::vector<std::pair<int, int>>& out);

// nav2_costmap_2d::makeFootprintFromString 흉내: "[[x, y], [x, y], ...]" (점 3개 이상). 형식이 틀리면 nullopt.
std::optional<std::vector<msgs::Point>> make_footprint_from_string(const std::string& text);
// nav2_costmap_2d::calculateMinAndMaxDistances 흉내: 원점에서 다각형까지 (가장 가까운 변 = inscribed, 가장 먼 꼭짓점 = circumscribed).
std::pair<double, double> calculate_min_and_max_distances(const std::vector<msgs::Point>& footprint);

class Costmap {
 public:
  Costmap() = default;
  Costmap(double resolution, int width, int height, double origin_x = 0.0, double origin_y = 0.0);

  [[nodiscard]] bool valid() const { return width > 0 && height > 0 && costs.size() == static_cast<std::size_t>(width) * height; }
  [[nodiscard]] std::optional<std::pair<int, int>> world_to_map(double x, double y) const;
  [[nodiscard]] std::pair<double, double> map_to_world(int i, int j) const;
  [[nodiscard]] std::uint8_t cost(int i, int j) const { return costs[static_cast<std::size_t>(j) * width + i]; }
  [[nodiscard]] std::uint8_t cost_at(double x, double y) const;
  // nav2 FootprintCollisionChecker::footprintCostAtPose 흉내: (x, y, yaw) 자세의 footprint 테두리 칸 중 가장 높은 비용.
  //   꼭짓점이 지도 밖이면 LETHAL. footprint 가 비면 (robot_radius 원) 중심 칸 비용.
  [[nodiscard]] std::uint8_t footprint_cost(double x, double y, double yaw) const;
  void set_cost(int i, int j, std::uint8_t value) { costs[static_cast<std::size_t>(j) * width + i] = value; }

  [[nodiscard]] static Costmap from_occupancy_grid(const msgs::OccupancyGrid& grid, bool track_unknown_space = true);
  void inflate(double inscribed_radius, double inflation_radius, double cost_scaling_factor);
  [[nodiscard]] msgs::OccupancyGrid to_message(const msgs::Header& header) const;

  double resolution = 0.05;
  int width = 0;
  int height = 0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<std::uint8_t> costs;
  std::vector<msgs::Point> footprint;  // 로봇 몸 다각형 (robot_base_frame). 비면 robot_radius 원 — Costmap2DROS 가 채운다
};

}  // namespace srf::nodes::nav2
