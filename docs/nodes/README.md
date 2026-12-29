English · [한국어](README_KO.md)

# Built-in Nodes

These are the nodes shipped with the SRF engine (`srf_engine`). Each is a C++ class derived from `srf_engine::Node`; create it with `std::make_unique<…>(context, "name", {{param, value}, …})` and hand it to `srf_engine::App`. For basics such as nodes, topics, and parameters, read the [engine guide](../README.md) first.

## Overview — typical wiring

```mermaid
flowchart LR
    subgraph localization["Localization"]
      JS[joint_states] --> DDO[diff_drive_odometry]
      DDO -- odom --> EKF[ekf]
      IMU[imu] --> EKF
      SCAN[scan] --> CARTO[cartographer]
      EKF -- "tf odom→base" --> CARTO
    end
    subgraph maps["Maps"]
      MC[map_catalog] --> MS[map_server]
      MC --> SV[map_saver]
      MC --> MM[map_marker]
      MC -- mode --> CARTO
      MS -- map --> CARTO
    end
    subgraph drive["Drive commands"]
      NAV["navigator / nav2"] -- cmd_vel_nav --> MUX[twist_mux]
      TELEOP[teleop] -- cmd_vel_teleop --> MUX
      MUX --> VS[velocity_smoother] --> CM[collision_monitor] -- cmd_vel --> HW[hardware]
    end
    FE[frontier_explorer] -- navigate_to_pose --> NAV
    SCH[scheduler] -- "goal (action)" --> TASK[task action]
    RSP[robot_state_publisher] -- "tf / tf_static" --> CARTO
```

## Node table

### Localization and frames

| Node | Default name | Summary |
|---|---|---|
| [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) (srf-localization) | `diff_drive_odometry` | Integrates wheel angles from `joint_states` and publishes `odom` and the `odom → base_footprint` TF |
| [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf.md) (srf-localization) | `ekf_filter_node` | Fuses odometry and IMU with a 2D extended Kalman filter and publishes `odometry/filtered` (robot_localization) |
| [cartographer](https://github.com/dooboostore-robotics/srf-cartographer#readme) (srf-cartographer) | `cartographer_node` | 2D SLAM: `map → odom` from scan matching, mapping/localization modes, initialpose covariance → search window |
| [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher.md) (srf-tf) | `robot_state_publisher` | Publishes `robot_description`, `tf_static`, and joint `tf` from a URDF |
| [tf_echo](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/tf_echo.md) (srf-tf) | `tf_echo` | Periodically logs the transform between two frames (tf2_echo) |
| [icp_odometry](https://github.com/dooboostore-robotics/srf-localization#readme) (srf-localization) | `icp_odometry` | Odometry from depth point clouds alone, no wheels needed (KISS-ICP) |
| [visual_odometry](https://github.com/dooboostore-robotics/srf-localization#readme) (srf-localization) | `visual_odometry` | Odometry from one camera, with or without an IMU |
| [imu_merge](https://github.com/dooboostore-robotics/srf-imu/blob/main/docs/imu_merge.md) (srf-imu) | `imu_merge` | Several IMUs into one `imu/data` in one frame |
| [lidar_merge](https://github.com/dooboostore-robotics/srf-lidar/blob/main/docs/lidar_merge.md) (srf-lidar) | `lidar_merge` | Several 2D lidar scans into one `merged/scan` in one frame |

### Maps

| Node / module | Default name | Summary |
|---|---|---|
| [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md) (srf-map) | `map_server` | Serves a yaml+PGM map on the `map` topic (latched); `load_map` and `unload_map` services |
| [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver.md) (srf-map) | `map_saver` | Saves the `map` topic as yaml+PGM via the `save_map` service |
| [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) (srf-map) | `map_catalog` | Loads, saves, and deletes maps by name; switches SLAM mode; start marker; persists and restores the last map and pose |
| [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md) (srf-map) | `map_marker` | Map markers and zones (keepout, speed, …) in a single message; add/update/delete services; `markers.yaml` |
| [map_io](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_io.md) (srf-map) | (functions) | `load_map` / `save_map` — read and write the nav2 map file format |
| [point_cloud_merge](https://github.com/dooboostore-robotics/srf-point-cloud/blob/main/docs/point_cloud_merge.md) (srf-point-cloud) | `point_cloud_merge` | Clouds of several cameras into one, same frame and time |
| [point_cloud_reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction#readme) (srf-point-cloud-reconstruction) | `point_cloud_reconstruction` | 3D map (TSDF) from a cloud and TF, objects on the floor as 3D markers |
| [esdf](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction#readme) (srf-point-cloud-reconstruction) | `esdf` | Distance to the nearest surface around the arm, for planners |
| [gaussian_splatting](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction#readme) (srf-point-cloud-reconstruction) | `gaussian_splatting` | Gaussian splats from the color images |

### Driving and safety

| Node | Default name | Summary |
|---|---|---|
| [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator.md) (srf-nav) | `navigator` | Lightweight navigation: plans to `goal_pose` with A*, follows the path, and publishes `cmd_vel_nav` |
| [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux.md) (srf-mux) | `twist_mux` | Passes only the highest-priority live velocity command; locks can block |
| [joint_state_mux](https://github.com/dooboostore-robotics/srf-mux#joint_state_mux) (srf-mux) | `joint_state_mux` | The same for arm joint commands |
| [leader_follower](https://github.com/dooboostore-robotics/srf-teleop/blob/main/docs/leader_follower.md) (srf-teleop) | `leader_follower` | The robot follows another robot moved by hand (arm and wheels) |
| [diagnostic_aggregator](diagnostic_aggregator.md) | `diagnostic_aggregator` | Gathers `diagnostics` (one status per node, plus drivers) into `diagnostics_agg` and `diagnostics_toplevel_state`, marks silent ones STALE (ROS diagnostic_aggregator) |
| [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother.md) (srf-nav) | `velocity_smoother` | Smooths commands within velocity and acceleration limits; outputs zero when input stops |
| [system_agent](https://github.com/dooboostore-robotics/srf-system-agent#readme) (srf-system-agent) | `system_agent` | Publishes machine CPU, RAM, swap, temperature, GPU, and this process's CPU and RSS on `diagnostics` (`Resources`) |
| [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor.md) (srf-nav) | `collision_monitor` | Last-stage stop, slowdown, or limit based on lidar and zones around the robot |
| [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer.md) (srf-nav) | `explore` | `explore` action: sends `navigate_to_pose` goals to frontiers to fill in the map automatically |

### The App itself

| Node | Default name | Summary |
|---|---|---|
| [app](app.md) | `app` | In every App with a network, made by `App` itself: `app/add_server`, `app/remove_server`, `app/move_server` … change its servers, their fallbacks and the relay while it runs. With `network.security` off only `app/add_server` |

### Tasks

| Node | Default name | Summary |
|---|---|---|
| [scheduler](https://github.com/dooboostore-robotics/srf-scheduler#readme) (srf-scheduler) | `scheduler` | Sends goals to String actions at cron times; persists the job list and run log to files |

### Larger packages (separate docs)

A name in parentheses is the repository the node lives in. Its CMake target is that name twice, with underscores: (srf-nav) → `srf_nav::srf_nav`. The rest are in `srf_engine::srf_engine`.

| Package | Contents |
|---|---|
| [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) (srf-nav) | Costmap, global planners (Navfn, Theta*, Smac), local controllers (Pure Pursuit, DWB, MPPI, Rotation Shim), behavior server, behavior tree navigator |
| [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README.md) (srf-manipulation) | Arm motion planning: kinematics, Cartesian, joint-space, RRTConnect and TrajOpt planners, execution |
| [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) (srf-control) | Hardware control: controller manager, joint state broadcaster, trajectory, forward, and diff drive controllers |

## Common rules

- **Name**: the second constructor argument. Service names are usually `<node_name>/…`, so renaming a node renames its services too.
- **Parameters**: pass them as the third argument (`std::map<std::string, srf_engine::ParamValue>`) or via `Context::Options::parameters` (`Options` wins). Parameters marked read-only in the tables are fixed once the node exists; `set_parameters` refuses them with a reason.
- **Common to all nodes**: the parameters `log_level` (default `"INFO"`), `node_diagnostics_period` (default 5 s) and one switch per topic (`enable_scan`, `publish_tf`, [topic switches](../README.md#switching-topics-off-and-on)), and five parameter services (`<node_name>/get_parameters`, etc.). [Engine guide: parameters](../README.md#parameters)
- **Threads**: subscription and timer callbacks run one at a time on the node's strand; service handlers run on the caller's thread. [Engine guide: execution model](../README.md#executor-and-strand-execution-model)

## Source locations

- Headers: [`include/srf_engine/nodes/`](../../include/srf_engine/nodes/)
- Implementation: [`src/nodes/`](../../src/nodes/)
- Tests: [`tests/`](../../tests/) (`test_nodes.cpp` …)
