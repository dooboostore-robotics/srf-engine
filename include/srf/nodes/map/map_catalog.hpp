#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/msgs/nav2_srv.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf::nodes {

// srf map_catalog: 지도 목록/선택 UI를 담당하고, 실제 로드/저장은
// map_server(nav2)와 map_saver(nav2) 서비스에 맡긴다.
// - <name>/load_map (LoadMap): 지도 이름을 불러오고 localization 모드로.
// - <name>/save_map (SaveMap): maps_directory/<이름>/map.yaml + map.pgm 저장. 빈 이름이면 날짜/시각.
// - <name>/delete_map (DeleteMap): maps_directory/<이름> 폴더를 지운다.
// - <name>/get_map_image (String{name,offset,length} -> String{ok,total,yaml(offset 0 일 때),pgm(base64 조각)}): 지도 편집기용. map.pgm 을 그대로 준다.
//   서비스 문자열은 64KB 까지라 (u16 길이) 조각으로 주고받는다.
// - <name>/put_map_image (String{name,from?,offset,total,pgm(base64 조각)} -> String{ok,message}): 편집한 map.pgm 을 저장한다.
//   이미 있는 지도면 map.pgm.bak 으로 백업하고 덮어쓰고, 새 이름이면 from 지도의 map.yaml·markers.yaml 을 복사해 만든다.
//   지금 불러온 지도를 고쳤으면 바로 다시 불러온다 (자세는 이어서).
// - <name>/unload_map (Empty): 지도만 내리고 폴더는 남긴다.
// - <name>/set_slam_mode (String -> Bool): mapping/localization/idle 전환.
//   Cartographer의 mode 파라미터를 표준 set_parameters 서비스로 바꾼다.
// - map_list (String, latch): maps_directory 아래 지도 이름들 (한 줄에 하나)
// - map_name (String, latch): 지금 불러온 지도 이름. 없으면 빈 문자열
// - map_status (String, latch): 마지막 결과
// - 지도 마커(map_marker 노드)와 묶는다: 불러오면 <지도 폴더>/markers.yaml을 load, 저장하면 save,
//   내리거나 지우면 clear. 파라미터 map_marker(기본 "map_marker", 빈 문자열이면 묶지 않음).
// 영속 (state_file, 예: maps/map.json — 다시 켜면 마지막 지도·위치로 시작한다):
//   {"map": 지금 지도 이름, "pose": {"x","y","yaw","frame"}, "pose_source": initialpose|tracked|restored, "updated": 시각}
//   바로 저장: 지도 load·save·unload·delete·mapping 전환, initialpose, 움직일 때 (pose_save_period 마다 보고
//   pose_save_distance·pose_save_angle 넘게 바뀌었으면). 임시 파일 → 이름 바꾸기 (쓰다 꺼져도 앞 파일이 남는다).
//   켤 때 (restore): startup_map(강제) > 파일의 map > default_map 을 불러오고,
//     restore=map_and_pose 면 파일의 위치를 initialpose 로 (σ 10 cm · 5°, 꺼진 동안 밀렸을 수 있다),
//     restore=map 이면 지도의 출발 마커로 (시뮬레이터: 켤 때마다 로봇이 출발점에 다시 놓인다), off 면 안 불러온다.
class MapCatalog final : public Node {
 public:
  explicit MapCatalog(Context& context, std::string name = "map_catalog",
                      std::map<std::string, ParamValue> parameters = {});
  ~MapCatalog() override;

  MapCatalog(const MapCatalog&) = delete;
  MapCatalog& operator=(const MapCatalog&) = delete;

  [[nodiscard]] std::string loaded_name() const;
  [[nodiscard]] std::vector<std::string> names() const;
  [[nodiscard]] std::string status() const;

 private:
  void refresh();
  msgs::nav2::LoadMapResponse on_load(const msgs::nav2::LoadMapRequest& request);
  msgs::nav2::SaveMapResponse on_save(const msgs::nav2::SaveMapRequest& request);
  msgs::nav2::DeleteMapResponse on_delete(const msgs::nav2::DeleteMapRequest& request);
  msgs::Empty on_unload(const msgs::Empty& request);
  msgs::String on_get_image(const msgs::String& request);
  msgs::String on_put_image(const msgs::String& request);
  std::mutex image_mutex_;
  std::string image_name_, image_bytes_;  // put_map_image 가 조각을 모으는 중인 것
  msgs::Bool on_set_slam_mode(const msgs::String& request);
  void publish_status(const std::string& text);
  void publish_map_name();
  void publish_list();
  bool set_slam_mode(const std::string& mode);
  void sync_markers(const std::string& action, const std::string& name);
  [[nodiscard]] std::filesystem::path directory() const;
  [[nodiscard]] std::filesystem::path map_path(const std::string& name) const;
  [[nodiscard]] static bool safe_name(const std::string& name);

  Parameter<std::string> maps_directory_;
  Parameter<std::string> map_frame_;
  Parameter<double> list_period_;
  Parameter<std::string> map_server_;
  Parameter<std::string> map_saver_;
  Parameter<std::string> map_list_topic_;
  Parameter<std::string> map_name_topic_;
  Parameter<std::string> map_status_topic_;
  Parameter<std::string> cartographer_node_;
  Parameter<std::string> map_marker_;
  // 지도를 불러오면 이 role 의 마커(properties.role) 자리를 initialpose 로 알린다 ("" = 끈다). 출발 위치를 지도와 같이 기억한다.
  Parameter<std::string> start_marker_role_;
  Timer initial_pose_timer_;
  std::atomic<int> initial_pose_sends_{0};
  std::atomic<int> initial_pose_generation_{0};  // announce_start 호출 번호 (옛 타이머를 멈춘다)
  bool marker_warned_ = false;
  void announce_start(const std::string& name, const std::optional<msgs::Pose>& restored = std::nullopt);
  // 영속
  msgs::nav2::LoadMapResponse load_map(const std::string& name, const std::optional<msgs::Pose>& restored);
  void restore();
  void track_pose();
  [[nodiscard]] std::optional<msgs::Pose> current_pose() const;  // map → 로봇 베이스 TF (없으면 nullopt)
  void set_state_map(const std::string& name);
  void set_state_pose(const msgs::Pose& pose, const std::string& source);
  void save_state();
  Parameter<std::string> state_file_;
  Parameter<std::string> restore_;
  Parameter<std::string> startup_map_;
  Parameter<std::string> default_map_;
  Parameter<std::string> robot_base_frame_;
  Parameter<double> pose_save_period_;
  Parameter<double> pose_save_distance_;
  Parameter<double> pose_save_angle_;
  Parameter<double> pose_settle_;  // load·initialpose 뒤 이만큼은 TF 위치를 적지 않는다 (위치 추정이 자리 잡는 동안)
  Timer restore_timer_;
  std::atomic<bool> restore_started_{false};
  Timer track_timer_;
  std::mutex state_mutex_;
  std::string state_map_;
  std::optional<msgs::Pose> state_pose_;
  std::string state_pose_source_;
  double settle_until_ = 0.0;  // load·initialpose 직후 TF 가 자리 잡을 때까지 위치를 적지 않는다
  std::unique_ptr<Buffer> tf_buffer_;
  std::unique_ptr<TransformListener> tf_listener_;
  Subscription<msgs::PoseWithCovarianceStamped> initial_pose_subscription_;

  mutable std::mutex mutex_;
  std::string loaded_name_;
  std::vector<std::string> names_;
  std::string status_ = "no map loaded";
};

}  // namespace srf::nodes
