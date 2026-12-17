#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <typeinfo>
#include <vector>

// srf 메시지: ROS 메시지와 같은 이름과 필드를 쓰는 값 타입이다.
// 공유는 std::shared_ptr<const T>로 해서 구독자마다 복사하지 않는다.
namespace srf_engine::msgs {

using Time = double;
using Duration = double;

struct Header {
  Time stamp = 0.0;
  std::string frame_id;
};

struct Vector3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Point {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Quaternion {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

struct Pose {
  Point position;
  Quaternion orientation;
};

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

struct Twist {
  Vector3 linear;
  Vector3 angular;
};

struct Transform {
  Vector3 translation;
  Quaternion rotation;
};

struct TransformStamped {
  Header header;
  std::string child_frame_id;
  Transform transform;
};

struct PointStamped {
  Header header;
  Point point;
};

struct PoseStamped {
  Header header;
  Pose pose;
};

struct PoseWithCovariance {
  Pose pose;
  std::array<double, 36> covariance{};
};

struct TwistWithCovariance {
  Twist twist;
  std::array<double, 36> covariance{};
};

struct PoseWithCovarianceStamped {
  Header header;
  PoseWithCovariance pose;
};

struct TwistStamped {
  Header header;
  Twist twist;
};

struct Odometry {
  Header header;
  std::string child_frame_id;
  PoseWithCovariance pose;
  TwistWithCovariance twist;
};

struct LaserScan {
  Header header;
  double angle_min = 0.0;
  double angle_max = 0.0;
  double angle_increment = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  // ranges[i]는 angle_min + i * angle_increment 방향의 거리(m). 범위 밖은 inf.
  std::vector<float> ranges;
  std::vector<float> intensities;
};

// 카메라 프레임. encoding은 픽셀 포맷이다.
//   "jpeg": data가 JPEG 파일 바이트 (step=0)
//   "rgb8", "bgr8": 픽셀당 3바이트, step = width * 3
//   "16UC1": depth, 픽셀당 2바이트 little-endian(밀리미터), step = width * 2
struct Image {
  Header header;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::string encoding;
  std::uint32_t step = 0;
  std::vector<std::uint8_t> data;
};

// sensor_msgs/PointField: 점 하나 안에서 필드 하나의 자리.
struct PointField {
  static constexpr std::uint8_t INT8 = 1, UINT8 = 2, INT16 = 3, UINT16 = 4, INT32 = 5, UINT32 = 6, FLOAT32 = 7, FLOAT64 = 8;
  std::string name;
  std::uint32_t offset = 0;  // 점 시작에서 바이트
  std::uint8_t datatype = 0;
  std::uint32_t count = 1;
};

// sensor_msgs/PointCloud2: 점 width x height 개를 point_step 바이트씩 data 에 이어 둔다 (정리 안 된 클라우드는 height=1).
//   RealSense 컬러 클라우드는 ROS 와 같이 x,y,z (FLOAT32, m) + rgb (FLOAT32 자리에 0x00RRGGBB 비트), point_step 16.
struct PointCloud2 {
  Header header;
  std::uint32_t height = 1;
  std::uint32_t width = 0;
  std::vector<PointField> fields;
  bool is_bigendian = false;
  std::uint32_t point_step = 0;
  std::uint32_t row_step = 0;
  std::vector<std::uint8_t> data;
  bool is_dense = false;  // true = 잘못된 점 (NaN) 이 없다
};

struct JointState {
  Header header;
  std::vector<std::string> name;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
};

struct Imu {
  Header header;
  Quaternion orientation;
  std::array<double, 9> orientation_covariance{};
  Vector3 angular_velocity;
  std::array<double, 9> angular_velocity_covariance{};
  Vector3 linear_acceleration;
  std::array<double, 9> linear_acceleration_covariance{};
};

struct TFMessage {
  std::vector<TransformStamped> transforms;
};

struct MapMetaData {
  Time map_load_time = 0.0;
  double resolution = 0.05;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  Pose origin;
};

struct OccupancyGrid {
  Header header;
  MapMetaData info;
  // 칸마다 점유 확률(0~100, 모르면 -1)을 행 우선으로. 인덱스 = y * width + x.
  std::vector<std::int8_t> data;
};

struct Path {
  Header header;
  std::vector<PoseStamped> poses;
};

struct String {
  std::string data;
};

struct Bool {
  bool data = false;
};

struct Empty {};

struct KeyValue {
  std::string key;
  std::string value;
};

// 지도 마커·구역 (srf 전용, map_marker 노드가 맡는다). ROS 2에서는 RViz Marker(표시)·Nav2 costmap filter(마스크)·
// collision_monitor(다각형)·waypoint(YAML)로 흩어진 것을 한 메시지로 모은다.
//   marker: 이름 붙은 3D 자세 + 크기 (작업 위치, 바구니 앞, 검출된 물품 …)
//   zone:   3D 영역. shape "polygon" = 다각형 기둥 (min_z == max_z == 0이면 높이 제한 없는 2D 영역),
//           "box" = 중심 자세(방향 포함) + size(x,y,z), "sphere" = 중심 + size.x(반지름)
//   properties: 사용자가 아무 정보나 담는 키-값 (예: speed_limit=0.15, category=can, capacity=5)
//   kind는 자유 문자열. 엔진이 아는 것: zone "keepout"(못 들어감), "speed"(properties.speed_limit m/s)
//   lifetime > 0이면 그 시간 뒤 사라진다 (검출 결과처럼). persistent == false면 파일에 저장하지 않는다.
struct MapMarker {
  std::string name;  // 고유 이름 (같은 이름으로 다시 넣으면 갱신)
  std::string kind;
  std::string frame_id = "map";
  std::string owner;  // 이 마커를 책임지는 노드 (비면 사람이 만든 것). 노드는 자기 owner 것만 검증·삭제한다
  Pose pose;
  Vector3 scale;     // 크기 (표시·부피용, 0이면 점)
  std::vector<KeyValue> properties;
  double lifetime = 0.0;
  bool persistent = true;
};

struct MapZone {
  std::string name;
  std::string kind;
  std::string frame_id = "map";
  std::string owner;              // 책임지는 노드 (비면 사람이 만든 것)
  std::string shape = "polygon";  // "polygon" | "box" | "sphere" | "path"
  std::vector<Point> polygon;     // polygon: 바닥 다각형 3점 이상 (x, y) · path: 순서대로 잇는 길 2점 이상 (닫지 않는다, 넓이 없음)
  double min_z = 0.0;             // polygon: 높이 범위
  double max_z = 0.0;
  Pose pose;                      // box·sphere: 중심 자세
  Vector3 size;                   // box: 변 길이, sphere: x = 반지름
  std::vector<KeyValue> properties;
  double lifetime = 0.0;
  bool persistent = true;
};

struct MapMarkers {
  Header header;
  std::vector<MapMarker> markers;
  std::vector<MapZone> zones;
};


struct DiagnosticStatus {
  // 0 OK, 1 WARN, 2 ERROR, 3 STALE
  std::int8_t level = 0;
  std::string name;
  std::string message;
  std::string hardware_id;
  std::vector<KeyValue> values;
};

struct DiagnosticArray {
  Header header;
  std::vector<DiagnosticStatus> status;
};

struct Log {
  // 파이썬 logging과 같은 숫자: DEBUG=10, INFO=20, WARN=30, ERROR=40, FATAL=50
  Time stamp = 0.0;
  std::int8_t level = 20;
  std::string name;
  std::string msg;
  std::string file;
  std::string function;
  std::uint32_t line = 0;
};

// std_srvs
struct SetBoolRequest {
  bool data = false;
};
struct SetBoolResponse {
  bool success = false;
  std::string message;
};
struct TriggerRequest {};
struct TriggerResponse {
  bool success = false;
  std::string message;
};

// tf2_msgs / nav_msgs / sensor_msgs 와 같은 이름을 패널과 로그에 보여 주기 위한 타입 이름.
template <class T>
constexpr std::string_view message_type_name() {
  return typeid(T).name();
}

// 사용자 메시지 타입 이름 정하기 (전역 범위에서): SRF_MESSAGE_NAME(my_robot::BatteryState, "my_robot/BatteryState")
// 네트워크·bag이 타입을 이 이름으로 구분한다 (typeid 이름은 컴파일러마다 다르다).
#define SRF_MESSAGE_NAME(Type, Name)                                 \
  namespace srf_engine::msgs {                                              \
  template <>                                                        \
  constexpr std::string_view message_type_name<Type>() {             \
    return Name;                                                     \
  }                                                                  \
  }

#define SRF_MSG_NAME(Type, Name)                                   \
  template <>                                                        \
  constexpr std::string_view message_type_name<Type>() {             \
    return Name;                                                     \
  }

SRF_MSG_NAME(Header, "std_msgs/Header")
SRF_MSG_NAME(String, "std_msgs/String")
SRF_MSG_NAME(Bool, "std_msgs/Bool")
SRF_MSG_NAME(Empty, "std_msgs/Empty")
SRF_MSG_NAME(Log, "rcl_interfaces/Log")
SRF_MSG_NAME(Vector3, "geometry_msgs/Vector3")
SRF_MSG_NAME(Point, "geometry_msgs/Point")
SRF_MSG_NAME(PointStamped, "geometry_msgs/PointStamped")
SRF_MSG_NAME(Quaternion, "geometry_msgs/Quaternion")
SRF_MSG_NAME(Pose, "geometry_msgs/Pose")
SRF_MSG_NAME(Pose2D, "geometry_msgs/Pose2D")
SRF_MSG_NAME(PoseStamped, "geometry_msgs/PoseStamped")
SRF_MSG_NAME(PoseWithCovariance, "geometry_msgs/PoseWithCovariance")
SRF_MSG_NAME(PoseWithCovarianceStamped, "geometry_msgs/PoseWithCovarianceStamped")
SRF_MSG_NAME(Twist, "geometry_msgs/Twist")
SRF_MSG_NAME(TwistStamped, "geometry_msgs/TwistStamped")
SRF_MSG_NAME(TwistWithCovariance, "geometry_msgs/TwistWithCovariance")
SRF_MSG_NAME(Transform, "geometry_msgs/Transform")
SRF_MSG_NAME(TransformStamped, "geometry_msgs/TransformStamped")
SRF_MSG_NAME(Odometry, "nav_msgs/Odometry")
SRF_MSG_NAME(Path, "nav_msgs/Path")
SRF_MSG_NAME(MapMarkers, "srf_msgs/MapMarkers")
SRF_MSG_NAME(OccupancyGrid, "nav_msgs/OccupancyGrid")
SRF_MSG_NAME(LaserScan, "sensor_msgs/LaserScan")
SRF_MSG_NAME(JointState, "sensor_msgs/JointState")
SRF_MSG_NAME(Imu, "sensor_msgs/Imu")
SRF_MSG_NAME(Image, "sensor_msgs/Image")
SRF_MSG_NAME(PointField, "sensor_msgs/PointField")
SRF_MSG_NAME(PointCloud2, "sensor_msgs/PointCloud2")
SRF_MSG_NAME(MapMetaData, "nav_msgs/MapMetaData")
SRF_MSG_NAME(TFMessage, "tf2_msgs/TFMessage")
SRF_MSG_NAME(DiagnosticArray, "diagnostic_msgs/DiagnosticArray")
SRF_MSG_NAME(DiagnosticStatus, "diagnostic_msgs/DiagnosticStatus")
SRF_MSG_NAME(KeyValue, "diagnostic_msgs/KeyValue")
SRF_MSG_NAME(SetBoolRequest, "std_srvs/SetBool_Request")
SRF_MSG_NAME(SetBoolResponse, "std_srvs/SetBool_Response")
SRF_MSG_NAME(TriggerRequest, "std_srvs/Trigger_Request")
SRF_MSG_NAME(TriggerResponse, "std_srvs/Trigger_Response")

#undef SRF_MSG_NAME

}  // namespace srf_engine::msgs

namespace srf_engine {

// 여러 라이브러리가 같이 쓰는 토픽 이름 (robot_state_publisher · 오도메트리 · 뷰어 · 시뮬레이터).
inline constexpr const char* JOINT_STATES_TOPIC_NAME = "joint_states";
inline constexpr const char* ROBOT_DESCRIPTION_TOPIC_NAME = "robot_description";
// points: 지금 본 점 (PointCloud2, 센서 좌표 — 자기 몸은 뺀 것. 카메라의 scan 인 셈) · map_surface: 쌓아 만든 3D 지도 표면 (PointCloud2, map 좌표)
inline constexpr const char* POINTS_TOPIC_NAME = "points";
inline constexpr const char* MAP_SURFACE_TOPIC_NAME = "map_surface";
// map_surface_loaded: 불러온 지도의 3D 표면 (PointCloud2, map 좌표, latch) — map_server 가 load 때 surface.ply 를 읽어 내고 unload 때 빈 것을 낸다.
//   3D 지도를 쌓는 쪽 (point-cloud-reconstruction) 이 받아 바탕으로 깔고 map_surface 에 합쳐 낸다 (map_surface 는 내는 곳이 하나)
inline constexpr const char* MAP_SURFACE_LOADED_TOPIC_NAME = "map_surface_loaded";
inline constexpr const char* DIAGNOSTICS_TOPIC_NAME = "diagnostics";
inline constexpr const char* DIAGNOSTICS_AGG_TOPIC_NAME = "diagnostics_agg";
inline constexpr const char* DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME = "diagnostics_toplevel_state";

}  // namespace srf_engine
