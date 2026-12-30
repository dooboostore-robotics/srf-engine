[English](messages.md) · 한국어

# 메시지

이 라이브러리가 정의하는 메시지 타입이다. [`msgs.hpp`](../include/srf_engine/msgs.hpp)와 [`msgs/`](../include/srf_engine/msgs/)에 있다. ROS 2 메시지와 이름과 필드가 같은 평범한 C++ 구조체다. 다른 점은 아래에 적었다. 단위는 m, rad, s이고, 시각(`Time`)은 초 단위 `double`이다.

패밀리의 모든 라이브러리가 이 타입을 쓴다. 한 라이브러리만 쓰는 타입은 그 라이브러리에 있다([srf-nav](https://github.com/dooboostore-robotics/srf-nav), [srf-map](https://github.com/dooboostore-robotics/srf-map), [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)). 메시지가 App 사이를 바이트 단위로 어떻게 건너가는지는 [앱 사이 통신](peer-network_KO.md)에 있다.

srf만의 타입이거나 원본보다 더 담은 타입:

```mermaid
classDiagram
  class MapMarkers {
    Header header
  }
  class MapMarker {
    string name
    string kind
    string frame_id
    string owner
    Pose pose
    Vector3 scale
    double lifetime
    bool persistent
  }
  class MapZone {
    string name
    string kind
    string shape
    Point[] polygon
    double min_z
    double max_z
    Pose pose
    Vector3 size
  }
  class KeyValue {
    string key
    string value
  }
  class Mesh {
    Header header
    float block_size_m
    Index3D[] block_indices
    bool clear
    uint32 seq
  }
  class MeshBlock {
    Point32[] vertices
    Point32[] normals
    ColorRGBA[] colors
    int32[] triangles
  }
  MapMarkers *-- MapMarker : markers
  MapMarkers *-- MapZone : zones
  MapMarker *-- KeyValue : properties
  MapZone *-- KeyValue : properties
  Mesh *-- MeshBlock : blocks
```

## 네트워크를 건너는 타입

토픽 타입에는 번호(`Kind`, [`net/net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp))가 있다. 녹화와 웹 뷰어도 이 번호를 쓰므로 절대 바뀌지 않는다.

| Kind | 타입 | Kind | 타입 | Kind | 타입 |
|---:|---|---:|---|---:|---|
| 1 | `Twist` | 9 | `Path` | 18 | `ParameterEvent` |
| 2 | `String` | 10 | `DiagnosticArray` | 19 | `MapMarkers` |
| 3 | `TFMessage` | 11 | `Log` | 20 | `DiagnosticStatus` |
| 4 | `LaserScan` | 12 | `PoseStamped` | 21 | `PointCloud2` |
| 5 | `Imu` | 13 | `PoseWithCovarianceStamped` | 22 | `NavSatFix` |
| 6 | `Odometry` | 14 | `Empty` | 23 | `CameraInfo` |
| 7 | `JointState` | 15 | `Bool` | 24 | `srf_msgs::Mesh` |
| 27 | `Joy` | 28 | `JoyFeedback` | 29 | `BatteryState` |
| 30 | `srf_msgs::Audio` | | | | |
| 8 | `OccupancyGrid` | 17 | `Image` | 64–255 | 내가 만든 타입 ([방법](README_KO.md#타입-이름-message_type_name)) |

16은 서비스와 액션 프레임의 표시다. 그 밖의 타입은 한 프로세스 안에서만 토픽으로 쓸 수 있다. 네트워크를 건너는 서비스와 액션은 [파라미터 서비스](#rcl_interfaces), `SetBool`, `Trigger`, [controller manager 서비스](#controller_manager_msgs), `follow_joint_trajectory`다. `String`, `Bool`, `Empty`, `MapMarkers`, `Mesh`는 서비스의 요청이나 응답으로도 쓸 수 있다.

## ROS 2와 같은 것

필드는 ROS 2와 같다. 다만 시각은 초 단위 `double`이고, `float32` 값 몇 개는 `double`이며(`LaserScan`의 각도와 한도, 지도의 `resolution`), 마지막 칸에 적은 것이 다르다.

| 패키지 | 타입 | 알아 둘 것 |
|---|---|---|
| std_msgs | `Header`, `String`, `Bool`, `Empty`, `ColorRGBA` | 색은 0–1 |
| geometry_msgs | `Vector3`, `Point`, `Point32`, `Quaternion`, `Pose`, `Pose2D`, `Twist`, `Transform`, `PoseWithCovariance`, `TwistWithCovariance`, 그리고 시각이 붙은 `PointStamped`, `PoseStamped`, `PoseWithCovarianceStamped`, `TwistStamped`, `TransformStamped` | covariance는 6 × 6, 행부터 차례로 |
| nav_msgs | `Odometry`, `Path`, `MapMetaData`, `OccupancyGrid` | 격자 칸은 0–100, −1 = 모름. 번호 = `y * width + x` |
| tf2_msgs | `TFMessage` | |
| diagnostic_msgs | `DiagnosticArray`, `DiagnosticStatus`, `KeyValue` | `level` 0 OK · 1 WARN · 2 ERROR · 3 STALE |
| std_srvs | `SetBoolRequest` · `SetBoolResponse`, `TriggerRequest` · `TriggerResponse` | |
| sensor_msgs | `LaserScan`, `JointState`, `Imu`, `Image`, `PointField`, `PointCloud2`, `NavSatStatus`, `NavSatFix`, `RegionOfInterest`, `CameraInfo`, `Joy`, `JoyFeedback`, `BatteryState` | 아래 참고 |

### sensor_msgs

| 타입 | 필드 | 단위 | 뜻 |
|---|---|---|---|
| `LaserScan` | `ranges` | m | `angle_min + i * angle_increment` 방향의 거리. 범위 밖 = inf. ROS 2의 `time_increment`와 `scan_time`은 없다 |
| `Image` | `encoding` | | `jpeg` (`data`가 JPEG 파일, `step` 0) · `rgb8`, `bgr8` (`step` = 3 × width) · `16UC1` (mm 단위 깊이, little endian, `step` = 2 × width). ROS 2의 `is_bigendian`은 없다 |
| `PointCloud2` | `fields`, `data` | m | `point_step` 바이트짜리 점이 `width` × `height`개. 격자 모양이 아니면 `height` 1. 색이 있는 것은 ROS의 RealSense처럼 `x` `y` `z` `rgb`를 갖는다 |
| `NavSatFix` | `latitude`, `longitude` | deg | WGS 84, 북쪽과 동쪽이 + |
| | `altitude` | m | 해발이 아니라 WGS 84 타원체 위의 높이. 모르면 NaN |
| | `position_covariance` | m² | 동, 북, 위 |
| `CameraInfo` | `k`, `p` | px | `k[0]` == 0이면 보정 안 됨. `header`는 이미지의 것과 같다 |
| `Joy` | `axes`, `buttons` | | 축은 −1–1, 왼쪽과 앞이 +. 단추는 1 = 눌림. 번호의 뜻은 내는 쪽이 정한다 |
| `BatteryState` | `percentage` | | 0–1. 이것을 비롯해 재지 못한 값은 NaN |

## srf_msgs

지도 위에 놓이는 것들이다. ROS 2에서는 RViz marker, costmap filter mask, collision monitor polygon, waypoint 파일로 흩어져 있다. 맡은 노드는 [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md)다.

| `MapMarker` 필드 | 타입 | 기본값 | 뜻 |
|---|---|---|---|
| `name` | `string` | | 하나뿐인 이름. 같은 이름을 다시 주면 바뀐다 |
| `kind` | `string` | | 자유롭게 쓰는 글 |
| `frame_id` | `string` | `map` | |
| `owner` | `string` | 빔 | 돌보는 노드. 비었으면 사람이 만든 것 |
| `pose` | `Pose` | | |
| `scale` | `Vector3` | 0 | 크기 [m]. 0 = 점 |
| `properties` | `KeyValue[]` | | 무엇이든 (`category=can`) |
| `lifetime` | `double` | 0 | 이만큼 [s] 지나면 사라진다. 0 = 계속 있다 |
| `persistent` | `bool` | `true` | `false` = 파일에 저장하지 않는다 |

`MapZone`에도 `name`, `kind`, `frame_id`, `owner`, `properties`, `lifetime`, `persistent`가 있고, 여기에 영역이 더 있다:

| `shape` | 쓰는 필드 |
|---|---|
| `polygon` (기본) | `polygon`: 꼭짓점 3개 이상 · `min_z`, `max_z` [m]. 둘 다 0이면 높이를 따지지 않는다 |
| `box` | `pose`: 가운데와 방향 · `size`: 변의 길이 [m] |
| `sphere` | `pose`: 가운데 · `size.x`: 반지름 [m] |
| `path` | `polygon`: 차례대로 점 2개 이상. 넓이가 없는 열린 선 |

뜻이 정해진 zone 종류: `keepout`과 `speed` (속성 `speed_limit` [m/s]).

`Audio` ([`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp)) 는 소리 한 토막이다. 필드 이름은 `audio_common_msgs` 의 것이고, 토막 하나만 있어도 읽을 수 있다.

| `Audio` 필드 | 타입 | 뜻 |
|---|---|---|
| `header.stamp` | | 첫 표본을 잰 시각 |
| `channels` | `uint8` | 채널이 번갈아 들어 있다 |
| `sample_rate` | `uint32` | Hz |
| `sample_format` | `string` | `S16LE`: 부호 있는 16비트, little endian, 압축 없음 |
| `data` | `uint8[]` | |

`Mesh` 와 `EsdfAndGradients` 는 [`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp) (namespace `msgs::srf_msgs`) 에 있다: 색 있는 면을 블록으로, 바뀐 블록만.

| `Mesh` 필드 | 타입 | 뜻 |
|---|---|---|
| `block_size_m` | `float` | 블록 한 변 [m] |
| `block_indices` | `Index3D[]` | 블록 번호 × `block_size_m` = 가장 낮은 모서리 |
| `blocks` | `MeshBlock[]` | 같은 차례. 블록이 오면 같은 번호의 옛 블록을 바꾼다. 꼭짓점이 없으면 지운다 |
| `clear` | `bool` | 지금까지 받은 것을 먼저 모두 버린다 |
| `seq` | `uint32` | 메시지마다 + 1. 번호가 비면 노드의 `get_mesh`로 전체를 다시 받는다. 0 = 쓰지 않음 |

| `MeshBlock` 필드 | 뜻 |
|---|---|
| `vertices` | 블록 기준이 아니라 `header.frame_id` 기준 [m] |
| `normals` | 비어 있을 수 있다 |
| `colors` | 0–1. `a`는 표면이 어디서 왔는지를 말한다: 1.0 봤다 · 0.5 채웠다 · 0.9 불러왔다 · 0.4 채운 것을 불러왔다 |
| `triangles` | 이 블록의 꼭짓점 번호, 세 개씩, 앞에서 보아 시계 반대 방향 |

`EsdfAndGradientsRequest` → `EsdfAndGradientsResponse` (`srf_msgs/srv/EsdfAndGradients`): 상자 안의 모든 칸에서 가장 가까운 표면까지의 거리 [m]이고, 물체 안쪽은 음수다. 요청에는 `update_esdf`, `visualize_esdf`, `use_aabb`, `frame_id`, `aabb_min_m`, `aabb_size_m`이 있고, 응답에는 `origin_m`, `voxel_size_m`, `esdf_and_gradients`(`Float32MultiArray`, x · y · z, z가 가장 빨리 바뀐다), `success`가 있다. **한 프로세스 안에서만** 된다: 네트워크용 codec이 없다.

## rcl_interfaces

[`msgs/rcl_interfaces.hpp`](../include/srf_engine/msgs/rcl_interfaces.hpp): [파라미터 서비스](README_KO.md#파라미터-서비스) 다섯 개. `Log`(토픽 `rosout`, 수준 10 · 20 · 30 · 40 · 50)는 `msgs.hpp`에 있다.

| 타입 | 필드 | ROS 2와 다른 점 |
|---|---|---|
| `ParameterValue` | `type`과, 타입마다 필드 하나: bool, integer, double, string과 저마다의 배열 | byte 배열(5)이 없다 |
| `ParameterDescriptor` | `name`, `type`, `description`, `additional_info`, `read_only` | `additional_info`는 거기서 `additional_constraints`다. 범위와 `dynamic_typing`이 없다 |
| `SetParametersResponse` | `results[]`: `successful`, `reason` | `set_parameters_atomically`에도 쓴다: 파라미터마다 결과 하나 |
| `ListParametersResponse` | `result[]`: 이름들 | prefix가 없다 |

`ParameterEvent`([`parameter/parameter_event.hpp`](../include/srf_engine/parameter/parameter_event.hpp), 토픽 `parameter_events`)는 바뀐 것 하나를 담는다: `node`, `name`, `declared`(`true` = 선언됨, `false` = 바뀜), `old_value`, `new_value`. ROS 2는 새로 생긴 것, 바뀐 것, 지워진 것의 목록을 보낸다.

## control_msgs

[`msgs/control_msgs.hpp`](../include/srf_engine/msgs/control_msgs.hpp), namespace `msgs::control`: 액션 `follow_joint_trajectory`.

| 부분 | 필드 |
|---|---|
| `FollowJointTrajectoryGoal` | `trajectory` (`JointTrajectory`), `path_tolerance[]`, `goal_tolerance[]`, `goal_time_tolerance` [s] |
| `FollowJointTrajectoryFeedback` | `header`, `joint_names`, `desired`, `actual`, `error` |
| `FollowJointTrajectoryResult` | `error_code`, `error_string` |
| `JointTrajectoryPoint` | `positions` [rad], `velocities`, `accelerations`, `effort`, `time_from_start` [s] |

`error_code`: 0 성공 · −1 잘못된 goal · −2 잘못된 관절 · −3 header 시각이 오래됨 · −4 경로 허용치 · −5 goal 허용치는 ROS 2와 같고, −6 잘못된 궤적은 우리가 더한 것이다. 자유도가 여럿인 관절용 필드는 없다. `JointTrajectoryControllerState`의 필드는 feedback과 같다(ROS 2에서는 이제 `reference`, `feedback`, `error`, `output`이라고 부른다).

## controller_manager_msgs

[`msgs/controller_manager_msgs.hpp`](../include/srf_engine/msgs/controller_manager_msgs.hpp): ROS 2 서비스를 줄인 것이다. [srf-control](https://github.com/dooboostore-robotics/srf-control)의 `ControllerManagerNode`가 답한다.

| 서비스 | 요청 | 응답 |
|---|---|---|
| `ListControllers` | | `name[]`, `type[]`, `state[]`가 나란히 (ROS 2: `ControllerState`의 목록) |
| `ListControllerTypes` | | `types[]`, `base_classes[]` |
| `LoadController`, `ConfigureController` | `name` | `ok`, `message` |
| `SwitchController` | `start_controllers[]`, `stop_controllers[]`, `strictness` (0 되는 만큼 · 1 엄격). `start_asap`과 `timeout` [s]은 아직 쓰지 않는다. ROS 2: `activate_controllers`, `deactivate_controllers`, `strictness` 1 · 2 | `ok`, `message` |

## 액션

액션은 서비스 둘과 토픽 하나다, [`action/action_types.hpp`](../include/srf_engine/action/action_types.hpp). goal, feedback, result는 내가 만든 타입이다.

| 타입 | 필드 | 쓰는 곳 |
|---|---|---|
| `SendGoalRequest` → `SendGoalResponse` | `goal_id`, `goal` → `accepted`, `server` (받아 준 App의 id) | 서비스 `ACTION/send_goal` |
| `CancelGoalRequest` → `CancelGoalResponse` | `goal_id` (비우면 그 server의 모든 goal) → `canceled` | 서비스 `ACTION/cancel_goal` |
| `ActionEvent` | `goal_id`, `has_feedback`, `feedback`, `has_result`, `result`, `status` | 토픽 `ACTION/_action/event` |

ROS 2에서는 result를 서비스(`get_result`)로 받고, feedback과 status는 토픽 둘로 온다.
