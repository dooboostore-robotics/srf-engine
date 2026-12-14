#pragma once

// map_marker: 지도 위 마커(이름 붙은 3D 자세)와 구역(다각형 + 높이 범위)을 맡는다.
//   ROS 2에서는 RViz Marker(표시)·Nav2 costmap filter(keepout/speed 마스크)·collision_monitor 다각형·
//   waypoint YAML로 흩어진 것을 한 노드·한 메시지(srf_msgs/MapMarkers)로 모은다.
//
//   topic   <topic_name>  (MapMarkers, latch)   지금 마커·구역 전부. 바뀔 때마다 다시 낸다.
//   service <name>/upsert (MapMarkers → Bool)   이름이 같으면 갱신, 없으면 추가 (실행 중 아무 노드나 넣는다)
//   service <name>/remove (String → Bool)       이름들 (쉼표·줄바꿈) — 마커와 구역 모두에서
//   service <name>/set    (MapMarkers → Bool)   전부 바꾼다
//   service <name>/clear  (Empty → Empty)       전부 지운다 (지도를 내릴 때)
//   service <name>/load   (String → Bool)       파일에서 읽는다 (없는 파일이면 빈 목록 — 새 지도)
//   service <name>/save   (String → Bool)       파일에 쓴다 (빈 문자열이면 마지막으로 읽은/쓴 파일). persistent만
//
//   지도와 묶기: map_catalog가 지도를 불러오면 <지도 폴더>/markers.yaml을 load, 저장하면 save, 내리면 clear를 부른다.
//   lifetime > 0인 것은 그 시간이 지나면 사라진다 (검출 결과 같은 일시 마커).
//
//   파라미터: file (시작할 때 읽을 markers.yaml, 선택), topic_name ("map_markers"), frame_id ("map"),
//            autosave (true: persistent인 것을 넣고·고치고·지우면 지금 파일(불러온 지도의 markers.yaml)에 바로 쓴다)
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace srf_engine::nodes {

// ---- 도우미 (마커를 쓰는 쪽: costmap, controller, 작업 로직) ----

// properties에서 키 찾기
std::optional<std::string> marker_property(const std::vector<msgs::KeyValue>& properties, const std::string& key);
std::optional<double> marker_property_number(const std::vector<msgs::KeyValue>& properties, const std::string& key);
// 점이 구역 안인가 (구역과 같은 프레임). z를 주지 않으면 바닥 투영(2D)으로 본다 — costmap 같은 2D 사용처.
bool zone_contains(const msgs::MapZone& zone, double x, double y, std::optional<double> z = std::nullopt);
// 구역의 바닥 투영 다각형 (polygon은 그대로, box는 네 모서리, sphere는 원을 근사). costmap 칠하기에 쓴다.
std::vector<msgs::Point> zone_footprint(const msgs::MapZone& zone);
std::vector<const msgs::MapZone*> zones_at(const msgs::MapMarkers& markers, double x, double y,
                                           const std::string& kind = {});
const msgs::MapMarker* find_marker(const msgs::MapMarkers& markers, const std::string& name);
const msgs::MapZone* find_zone(const msgs::MapMarkers& markers, const std::string& name);
// (x, y)를 덮는 "speed" 구역들의 speed_limit 중 가장 작은 값. 없으면 nullopt.
std::optional<double> speed_limit_at(const msgs::MapMarkers& markers, double x, double y);

// markers.yaml 읽기·쓰기. 읽기 실패는 std::runtime_error. 쓰기는 persistent만.
msgs::MapMarkers load_markers(const std::string& path);
void save_markers(const msgs::MapMarkers& markers, const std::string& path);
std::string markers_to_yaml(const msgs::MapMarkers& markers);
msgs::MapMarkers markers_from_yaml(const std::string& text);

class MapMarker final : public Node {
 public:
  ~MapMarker() override;
  explicit MapMarker(Context& context, std::string name = "map_marker",
                        std::map<std::string, ParamValue> parameters = {});

  [[nodiscard]] msgs::MapMarkers markers() const;
  // 같은 프로세스 안에서 바로 넣고 빼기 (서비스와 같은 동작)
  void upsert(const msgs::MapMarkers& markers);
  bool remove(const std::vector<std::string>& names);

 private:
  void publish();
  void expire();
  void autosave();

  Parameter<std::string> file_;
  Parameter<std::string> topic_name_;
  Parameter<std::string> frame_id_;
  Parameter<bool> autosave_;

  mutable std::mutex mutex_;
  std::mutex save_mutex_;  // 자동 저장을 한 번에 하나씩 (동시에 쓰면 .tmp 가 섞이고 오래된 스냅샷이 새것을 덮는다)
  msgs::MapMarkers markers_;
  std::map<std::string, double> expires_;  // 이름 → 사라지는 시각 (lifetime > 0)
  std::string current_file_;
};

}  // namespace srf_engine::nodes
