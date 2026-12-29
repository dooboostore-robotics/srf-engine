[English](README.md) · 한국어

# 내장 노드

SRF 엔진(`srf_engine`)에 딸려 오는 노드들이다. 저마다 `srf_engine::Node`를 상속한 C++ 클래스이고, `std::make_unique<…>(context, "name", {{param, value}, …})`로 만들어 `srf_engine::App`에 넘긴다. 노드, 토픽, 파라미터 같은 기초는 [엔진 안내서](../README_KO.md)를 먼저 읽는다.

## 한눈에 — 흔한 연결

```mermaid
flowchart LR
    subgraph localization["위치 추정"]
      JS[joint_states] --> DDO[diff_drive_odometry]
      DDO -- odom --> EKF[ekf]
      IMU[imu] --> EKF
      SCAN[scan] --> CARTO[cartographer]
      EKF -- "tf odom→base" --> CARTO
    end
    subgraph maps["지도"]
      MC[map_catalog] --> MS[map_server]
      MC --> SV[map_saver]
      MC --> MM[map_marker]
      MC -- mode --> CARTO
      MS -- map --> CARTO
    end
    subgraph drive["주행 명령"]
      NAV["navigator / nav2"] -- cmd_vel_nav --> MUX[twist_mux]
      TELEOP[teleop] -- cmd_vel_teleop --> MUX
      MUX --> VS[velocity_smoother] --> CM[collision_monitor] -- cmd_vel --> HW[하드웨어]
    end
    FE[frontier_explorer] -- navigate_to_pose --> NAV
    SCH[scheduler] -- "goal (액션)" --> TASK[작업 액션]
    RSP[robot_state_publisher] -- "tf / tf_static" --> CARTO
```

## 노드 표

### 위치 추정과 좌표계

| 노드 | 기본 이름 | 요약 |
|---|---|---|
| [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry_KO.md) (srf-localization) | `diff_drive_odometry` | `joint_states`의 바퀴 각도를 쌓아 `odom`과 `odom → base_footprint` TF를 낸다 |
| [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf_KO.md) (srf-localization) | `ekf_filter_node` | odometry와 IMU를 2D 확장 칼만 필터로 합쳐 `odometry/filtered`를 낸다 (robot_localization) |
| [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) (srf-cartographer) | `cartographer_node` | 2D SLAM: scan matching으로 `map → odom`, 지도 만들기 / 위치 추정 모드, initialpose의 covariance → 찾는 범위 |
| [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher_KO.md) (srf-tf) | `robot_state_publisher` | URDF에서 `robot_description`, `tf_static`, 관절의 `tf`를 낸다 |
| [tf_echo](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/tf_echo_KO.md) (srf-tf) | `tf_echo` | 두 좌표계 사이의 변환을 주기마다 로그로 남긴다 (tf2_echo) |
| [icp_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/README_KO.md) (srf-localization) | `icp_odometry` | 바퀴 없이 깊이 point cloud만으로 odometry를 만든다 (KISS-ICP) |
| [visual_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/README_KO.md) (srf-localization) | `visual_odometry` | 카메라 하나로 만드는 odometry, IMU는 있어도 없어도 된다 |
| [imu_merge](https://github.com/dooboostore-robotics/srf-imu/blob/main/docs/imu_merge_KO.md) (srf-imu) | `imu_merge` | IMU 여러 개를 한 좌표계의 `imu/data` 하나로 합친다 |
| [lidar_merge](https://github.com/dooboostore-robotics/srf-lidar/blob/main/docs/lidar_merge_KO.md) (srf-lidar) | `lidar_merge` | 2D 라이다 스캔 여러 개를 한 좌표계의 `merged/scan` 하나로 합친다 |

### 지도

| 노드 / 모듈 | 기본 이름 | 요약 |
|---|---|---|
| [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md) (srf-map) | `map_server` | yaml+PGM 지도를 `map` 토픽(latched)으로 낸다. `load_map`, `unload_map` 서비스 |
| [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver_KO.md) (srf-map) | `map_saver` | `save_map` 서비스로 `map` 토픽을 yaml+PGM으로 저장한다 |
| [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) (srf-map) | `map_catalog` | 지도를 이름으로 불러오고 저장하고 지운다. SLAM 모드 바꾸기, 시작 marker, 마지막 지도와 자세를 저장하고 되살리기 |
| [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md) (srf-map) | `map_marker` | 지도의 marker와 zone(keepout, speed, …)을 메시지 하나로. 더하기 / 고치기 / 지우기 서비스, `markers.yaml` |
| [map_io](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_io_KO.md) (srf-map) | (함수) | `load_map` / `save_map` — nav2 지도 파일 형식을 읽고 쓴다 |
| [point_cloud_merge](https://github.com/dooboostore-robotics/srf-point-cloud/blob/main/docs/point_cloud_merge_KO.md) (srf-point-cloud) | `point_cloud_merge` | 카메라 여러 대의 cloud를 좌표계와 시각을 맞춰 하나로 합친다 |
| [point_cloud_reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction/blob/main/README_KO.md) (srf-point-cloud-reconstruction) | `point_cloud_reconstruction` | cloud와 TF로 만드는 3D 지도(TSDF), 바닥 위 물체를 3D marker로 |
| [esdf](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction/blob/main/README_KO.md) (srf-point-cloud-reconstruction) | `esdf` | 팔 둘레에서 가장 가까운 표면까지의 거리, planner가 쓴다 |
| [gaussian_splatting](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction/blob/main/README_KO.md) (srf-point-cloud-reconstruction) | `gaussian_splatting` | 컬러 이미지로 만드는 가우시안 스플랫 |

### 주행과 안전

| 노드 | 기본 이름 | 요약 |
|---|---|---|
| [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator_KO.md) (srf-nav) | `navigator` | 가벼운 내비게이션: A*로 `goal_pose`까지 길을 만들고 따라가며 `cmd_vel_nav`를 낸다 |
| [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md) (srf-mux) | `twist_mux` | 살아 있고 우선순위가 가장 높은 속도 명령만 넘긴다. lock으로 막을 수 있다 |
| [joint_state_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/README_KO.md#joint_state_mux) (srf-mux) | `joint_state_mux` | 팔 관절 명령에 같은 일을 한다 |
| [leader_follower](https://github.com/dooboostore-robotics/srf-teleop/blob/main/docs/leader_follower_KO.md) (srf-teleop) | `leader_follower` | 손으로 움직이는 다른 로봇을 로봇이 따라 한다 (팔과 바퀴) |
| [diagnostic_aggregator](diagnostic_aggregator_KO.md) | `diagnostic_aggregator` | `diagnostics`(노드마다 상태 하나, 그리고 드라이버)를 `diagnostics_agg`와 `diagnostics_toplevel_state`로 모으고, 조용한 것은 STALE로 표시한다 (ROS diagnostic_aggregator) |
| [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother_KO.md) (srf-nav) | `velocity_smoother` | 속도와 가속도 한도 안에서 명령을 부드럽게 한다. 입력이 끊기면 0을 낸다 |
| [system_agent](https://github.com/dooboostore-robotics/srf-system-agent/blob/main/README_KO.md) (srf-system-agent) | `system_agent` | 컴퓨터의 CPU, RAM, 스왑, 온도, GPU와 이 프로세스의 CPU, RSS를 `diagnostics`(`Resources`)에 낸다 |
| [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor_KO.md) (srf-nav) | `collision_monitor` | 라이다와 로봇 둘레의 zone을 보고 마지막 단계에서 멈추거나 늦추거나 제한한다 |
| [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer_KO.md) (srf-nav) | `explore` | `explore` 액션: 아직 모르는 곳의 경계로 `navigate_to_pose` goal을 보내 지도를 저절로 채운다 |

### App 자신

| 노드 | 기본 이름 | 요약 |
|---|---|---|
| [app](app_KO.md) | `app` | 네트워크가 있는 모든 App에 있고 `App`이 스스로 만든다: `app/add_server`, `app/remove_server`, `app/move_server` …로 돌고 있는 동안 서버와 그 예비, 중계를 바꾼다. `network.security`를 끄면 `app/add_server`만 있다 |

### 작업

| 노드 | 기본 이름 | 요약 |
|---|---|---|
| [scheduler](https://github.com/dooboostore-robotics/srf-scheduler/blob/main/README_KO.md) (srf-scheduler) | `scheduler` | cron 시각에 String 액션으로 goal을 보낸다. job 목록과 실행 로그를 파일로 남긴다 |

### 더 큰 묶음 (문서 따로)

괄호 안의 이름은 그 노드가 있는 저장소다. CMake target은 그 이름을 밑줄로 바꿔 두 번 쓴 것이다: (srf-nav) → `srf_nav::srf_nav`. 나머지는 `srf_engine::srf_engine`에 있다.

| 묶음 | 내용 |
|---|---|
| [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README_KO.md) (srf-nav) | costmap, 전역 planner(Navfn, Theta*, Smac), 지역 controller(Pure Pursuit, DWB, MPPI, Rotation Shim), behavior server, behavior tree navigator |
| [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README_KO.md) (srf-manipulation) | 팔 움직임 계획: 기구학, Cartesian · 관절 공간 · RRTConnect · TrajOpt planner, 실행 |
| [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) (srf-control) | 하드웨어 제어: controller manager, joint state broadcaster, trajectory · forward · diff drive controller |

## 공통 규칙

- **이름**: 생성자의 두 번째 인자다. 서비스 이름은 보통 `<node_name>/…`이므로, 노드 이름을 바꾸면 서비스 이름도 바뀐다.
- **파라미터**: 세 번째 인자(`std::map<std::string, srf_engine::ParamValue>`)나 `Context::Options::parameters`로 준다(`Options`가 이긴다). 표에 읽기 전용이라고 적힌 파라미터는 노드가 생긴 뒤에는 고정이다. `set_parameters`가 까닭과 함께 거절한다.
- **모든 노드에 있는 것**: 파라미터 `log_level`(기본 `"INFO"`), `node_diagnostics_period`(기본 5초), 토픽마다 스위치 하나(`enable_scan`, `publish_tf`, [토픽 스위치](../README_KO.md#토픽-끄고-켜기)), 그리고 파라미터 서비스 다섯 개(`<node_name>/get_parameters` 등). [엔진 안내서: 파라미터](../README_KO.md#파라미터)
- **스레드**: 구독과 타이머의 콜백은 노드의 strand에서 한 번에 하나씩, 서비스 처리 함수는 부른 쪽의 스레드에서 돈다. [엔진 안내서: 실행 방식](../README_KO.md#executor와-strand-실행-방식)

## 소스 위치

- 헤더: [`include/srf_engine/nodes/`](../../include/srf_engine/nodes/)
- 구현: [`src/nodes/`](../../src/nodes/)
- 테스트: [`tests/`](../../tests/) (`test_nodes.cpp` …)
