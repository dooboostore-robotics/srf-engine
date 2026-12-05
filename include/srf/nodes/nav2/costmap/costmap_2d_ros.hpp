#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <atomic>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/parameter.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/time/timer.hpp"
#include "srf/topic.hpp"

#include "srf/nodes/nav2/costmap/costmap.hpp"

namespace srf::nodes::nav2 {

// nav2_costmap_2d::Costmap2DROS 흉내.
//   플러그인 레이어(static/obstacle/inflation)를 겹쳐 costmap을 만들고 "<name>/costmap"(OccupancyGrid, latch)으로 낸다.
//   지도 마커(map_marker, srf_msgs/MapMarkers)를 쓰는 필터 (Nav2 costmap filter 대응, 마스크 이미지 대신 구역):
//     keepout_filter — kind "keepout" 구역을 막힌 칸으로 (팽창 전에)
//     speed_filter   — 로봇이 kind "speed" 구역 안이면 properties.speed_limit(m/s)을 "speed_limit"으로 낸다
//   구역이 다른 프레임이면 TF로 바꾼다. 3D 구역(box·sphere)은 바닥 투영으로 본다.
//   global_costmap은 map 기준 지도 크기, local_costmap은 odom 기준 로봇을 따라다니는 rolling window.
//   planner/controller는 이 노드의 costmap()을 읽는다 (별도 노드로 분리).
//   footprint: Nav2 와 같은 로봇 몸 다각형 "[[x, y], ...]" (robot_base_frame). 주면 robot_radius 대신 쓴다 —
//     inscribed(가장 가까운 변) 반경으로 팽창하고, costmap()->footprint 로 controller 가 자세마다 몸 충돌을 본다.
//     비거나 "[]" 면 예전처럼 robot_radius 원.
class Costmap2DROS final : public Node {
 public:
  ~Costmap2DROS() override;
  explicit Costmap2DROS(Context& context, std::string name = "global_costmap",
                        std::map<std::string, ParamValue> parameters = {});

  [[nodiscard]] std::shared_ptr<const Costmap> costmap() const;
  [[nodiscard]] std::optional<msgs::Pose2D> get_robot_pose() const;
  [[nodiscard]] Buffer& buffer() { return buffer_; }
  [[nodiscard]] std::string global_frame() const { return global_frame_.value(); }
  [[nodiscard]] std::string robot_base_frame() const { return robot_base_frame_.value(); }
  // nav2 getRobotFootprint / getInscribedRadius / getCircumscribedRadius. footprint 가 없으면 빈 목록, 두 반경 = robot_radius.
  [[nodiscard]] std::vector<msgs::Point> get_robot_footprint() const;
  [[nodiscard]] double get_inscribed_radius() const;
  [[nodiscard]] double get_circumscribed_radius() const;

 private:
  void on_map(const msgs::OccupancyGrid& map);
  void on_scan(const std::string& source, const msgs::LaserScan& scan);
  void apply_keepout(Costmap& costmap, const msgs::MapMarkers& markers);
  void update_speed_limit(const msgs::MapMarkers& markers);
  void rebuild();
  void publish_costmap();
  [[nodiscard]] bool has_layer(const std::string& layer) const;
  [[nodiscard]] double costmap_resolution() const;

  Parameter<std::string> global_frame_;
  Parameter<std::string> robot_base_frame_;
  Parameter<std::vector<std::string>> plugins_;
  Parameter<double> robot_radius_;
  Parameter<std::string> footprint_;
  Parameter<double> inflation_radius_;
  Parameter<double> cost_scaling_factor_;
  Parameter<bool> track_unknown_space_;
  Parameter<std::string> map_topic_;
  Parameter<bool> rolling_window_;
  Parameter<double> width_;
  Parameter<double> height_;
  Parameter<double> resolution_;
  Parameter<double> update_frequency_;
  Parameter<double> scan_period_;
  Parameter<std::vector<std::string>> observation_sources_;
  Parameter<double> obstacle_max_range_;
  Parameter<double> raytrace_max_range_;
  Parameter<std::string> markers_topic_;
  Parameter<std::string> speed_limit_topic_;

  Buffer buffer_;
  std::unique_ptr<TransformListener> listener_;
  mutable std::mutex mutex_;
  std::atomic<bool> publish_enabled_{true};  // <name>/set_publish 서비스로 켜고 끈다. 계산은 계속하고 발행만 멈춘다
  std::optional<msgs::OccupancyGrid> map_;
  std::shared_ptr<Costmap> costmap_;
  std::set<std::pair<int, int>> obstacles_;
  double last_scan_time_ = -1e18;
  std::vector<Subscription<msgs::LaserScan>> scan_subscriptions_;
  Subscription<msgs::OccupancyGrid> map_subscription_;
  Subscription<msgs::MapMarkers> markers_subscription_;
  std::optional<msgs::MapMarkers> markers_;
  double last_speed_limit_ = -1.0;
  Timer update_timer_;
  Timer speed_timer_;
};

}  // namespace srf::nodes::nav2
