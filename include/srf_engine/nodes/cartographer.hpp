#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "srf_engine/cartographer/probability_grid.hpp"
#include "srf_engine/cartographer/scan_matcher.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/tf/tf.hpp"
#include "srf_engine/tf/tf_ros.hpp"

namespace srf_engine::nodes {

// cartographer_ros 흉내 (2D): 라이다 스캔을 격자 지도에 맞춰(스캔 매칭) 로봇 위치를 바로잡고,
// map -> odom TF를 낸다. odom -> base는 EKF가 내고 이 노드는 그 위에 map -> odom 하나만 얹는다.
//
// mode: idle / mapping / localization. mapping은 새 지도를 만들며 map 토픽(latch)으로 내고,
// localization은 map_server가 낸 지도에 맞춰 위치만 고친다. /initialpose(2D Pose Estimate)를 받는다.
class Cartographer final : public Node {
 public:
  explicit Cartographer(Context& context, std::string name = "cartographer_node",
                        std::map<std::string, ParamValue> parameters = {});
  ~Cartographer() override;

  Cartographer(const Cartographer&) = delete;
  Cartographer& operator=(const Cartographer&) = delete;

  [[nodiscard]] std::string mode() const;
  [[nodiscard]] int scans() const;
  [[nodiscard]] int rejected() const;
  [[nodiscard]] bool localized() const;
  [[nodiscard]] std::size_t map_cells() const;
  [[nodiscard]] cartographer::Pose2 map_to_odom() const;
  [[nodiscard]] std::string slam_status() const;
  // 마지막 스캔이 콜백에 도착한 시각과 스캔 시각의 차 (시뮬레이션 초). 고배속에서
  // 엔진이 못 따라가면 커진다 → 시뮬레이터 속도 governor가 이 값을 보고 속도를 낮춘다.
  [[nodiscard]] double scan_lag() const {
    const double last = last_scan_arrival_.load(std::memory_order_relaxed);
    const double age = last > 0.0 ? now() - last : 0.0;
    const double lag = scan_lag_.load(std::memory_order_relaxed);
    return age > lag ? age : lag;
  }

 private:
  void on_scan(const msgs::LaserScan& scan);
  void on_map(const msgs::OccupancyGrid& map);
  void on_initial_pose(const msgs::PoseWithCovarianceStamped& message);
  void publish_map();
  void publish_tf();
  void set_mode(const std::string& mode);
  [[nodiscard]] bool moved(const cartographer::Pose2& pose) const;  // mutex를 잡은 채로 부른다

  // 파라미터
  Parameter<std::string> map_frame_;
  Parameter<std::string> odom_frame_;
  Parameter<std::string> tracking_frame_;
  Parameter<std::string> scan_topic_;
  Parameter<double> resolution_;
  Parameter<double> map_publish_period_sec_;
  Parameter<double> tf_publish_period_sec_;
  Parameter<double> linear_search_window_;
  Parameter<double> angular_search_window_;
  Parameter<double> min_score_;
  Parameter<double> motion_filter_max_distance_;
  Parameter<double> motion_filter_max_angle_;
  Parameter<double> tf_smoothing_;
  Parameter<std::int64_t> num_matching_points_;
  Parameter<std::int64_t> match_every_;
  Parameter<std::string> mode_;

  // 상태
  mutable std::mutex mutex_;
  std::string mode_str_;  // ""로 시작해 첫 set_mode에서 slam_status를 반드시 발행한다
  std::unique_ptr<cartographer::ProbabilityGrid> grid_;
  std::optional<msgs::OccupancyGrid> external_map_;
  cartographer::Pose2 map_to_odom_{0.0, 0.0, 0.0};
  cartographer::Pose2 last_inserted_{0.0, 0.0, 0.0};
  cartographer::Pose2 last_match_odom_{0.0, 0.0, 0.0};
  cartographer::Pose2 tf_published_{0.0, 0.0, 0.0};
  bool has_last_inserted_ = false;
  bool has_last_match_ = false;
  bool localized_ = false;
  Parameter<double> translation_delta_cost_weight_;  // 예상 위치에서 벗어난 만큼 점수 깎기 (0 = 없음)
  Parameter<double> rotation_delta_cost_weight_;
  bool relocalize_ = false;
  // 다시 맞출 때 탐색 범위 (initialpose 공분산 3σ, 공분산이 없으면 평소 범위 × kRelocalizeScale)
  double relocalize_linear_ = 0.0;
  double relocalize_angular_ = 0.0;
  bool tf_published_valid_ = false;
  bool dirty_ = false;
  std::int64_t scan_index_ = 0;
  int scans_ = 0;
  int rejected_ = 0;
  mutable std::atomic<double> scan_lag_{0.0};
  mutable std::atomic<double> last_scan_arrival_{0.0};
  double own_map_stamp_ = -1.0;
  std::uint32_t own_map_width_ = 0;
  std::uint32_t own_map_height_ = 0;

  Buffer buffer_;
  std::unique_ptr<TransformListener> listener_;
  TransformBroadcaster broadcaster_;
};

}  // namespace srf_engine::nodes
