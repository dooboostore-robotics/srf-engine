# controller_server — path following (producing velocity)

> **Summary**: Receives a path via the `follow_path` action, computes velocity with a local controller plugin every `controller_frequency` tick, publishes `cmd_vel`, and decides whether the goal has been reached or the robot has stalled.

## When to use

- When a planned path must be **turned into actual wheel velocities and followed** (bt_navigator calls it).
- When you want to swap local controllers (Pure Pursuit, DWB, MPPI, Rotation Shim, or your own).

## Flow diagram

```mermaid
flowchart TD
  T["wait for tick (controller_frequency)<br/>up to 200 ms"] --> X{"canceled?"}
  X -- yes --> XS["cmd_vel 0 · NONE '취소'"]
  X -- no --> PR{"new goal arrived?"}
  PR -- yes --> PRS["NONE '새 경로로 바뀌었다'<br/>(no stop command)"]
  PR -- no --> C{"local costmap and<br/>robot TF available?"}
  C -- no --> W{"within startup_wait since start?"}
  W -- yes --> T
  W -- no --> F1["TF_ERROR"]
  C -- yes --> TP["transform path into costmap frame<br/>(recomputed only when TF changes)"]
  TP --> G{"distance to end ≤ xy_goal_tolerance<br/>and |yaw error| ≤ yaw_goal_tolerance?"}
  G -- yes --> OK["cmd_vel 0 · NONE (arrived)"]
  G -- no --> R{"xy inside, only yaw outside?"}
  R -- yes --> ROT["rotate in place<br/>w = clamp(gain·error, ±final_rotation_speed)"]
  R -- no --> PC{"progress_checker passes?"}
  PC -- no --> F2["FAILED_TO_MAKE_PROGRESS"]
  PC -- yes --> PL["plugin.compute_velocity_commands()"]
  PL -- "ControllerError" --> F3["plugin code<br/>(usually NO_VALID_CONTROL)"]
  PL --> NEAR["within 0.6 m of the end and moving forward:<br/>scale v, w by max(0.2, d/0.6)"]
  NEAR --> PUB["publish_command"]
  ROT --> PUB
  PUB --> T
```

Inside `publish_command`, in order:

```mermaid
flowchart LR
  A["(v, w)"] --> B["speed limit<br/>if speed_limit > 0<br/>absolute: |v| ≤ limit<br/>percentage: v × min(1, limit/100)"]
  B --> C["acceleration limit<br/>if max_*_accel > 0<br/>previous command ± accel·period"]
  C --> D["publish cmd_vel"]
  D --> E["local_plan (every 2 ticks)<br/>feedback (every 4 ticks)"]
```

## How it works

1. **Plugin setup**: for each id in `controller_plugins`, creates the plugin from `<id>.plugin`, passes it the server registry (`set_registry`, used by Rotation Shim to create its primary), then calls `configure(*this, id)`.
2. **Goal start**: if `controller_id` is empty, the **first** entry of `controller_plugins` is used. Empty path → `INVALID_PATH`; if the path frame cannot be transformed into the costmap frame → `TF_ERROR`.
3. **Cycle**: a server timer raises a tick every `1/controller_frequency`, and the execution loop waits for the tick and computes once.
4. **Robot pose and velocity**: pose comes from the local costmap's `get_robot_pose()` (costmap frame → `robot_base_frame` TF); velocity comes from the `twist` of the `odom` topic (linear x, angular z).
5. **Arrival check**: based on the distance and yaw difference between the robot and the last path point (the goal checker is built into the server).
6. **Final rotation**: if position is within tolerance but heading is off, the server rotates with its own P control without calling the plugin.
7. **Progress checker**: when the robot moves at least `required_movement_radius` or turns at least `required_angle` from the reference pose, a new reference is taken. If that doesn't happen within `movement_time_allowance` seconds of taking a reference, the goal fails.
8. **Speed limit**: follows the `speed_limit` topic (published by the costmap's `speed_filter`). Applies to linear velocity only.

## Interface

### Actions (server)

| Name | Type | Goal acceptance |
|---|---|---|
| `follow_path` | `nav2_msgs/FollowPath` | Always accepted. Accepting preempts the goal in progress |

| Goal field | Use |
|---|---|
| `path` | Path to follow (an empty `header.frame_id` is treated as the costmap frame) |
| `controller_id` | Plugin id (empty = first) |
| `goal_checker_id` | **Ignored** (there is only one goal checker) |

Feedback: `distance_to_goal` (straight-line distance to the end point), `speed` (linear velocity published).

Result error codes (`FollowPathResult`): `NONE`=0, `UNKNOWN`=100, `INVALID_CONTROLLER`=101, `TF_ERROR`=102, `INVALID_PATH`=103, `PATIENCE_EXCEEDED`=104 (unused), `FAILED_TO_MAKE_PROGRESS`=105, `NO_VALID_CONTROL`=106. On failure the server publishes `cmd_vel` 0 once. The `error_msg` for cancel is `"취소"` ("canceled") and for preemption by a new goal is `"새 경로로 바뀌었다"` ("switched to a new path").

### Topics

| Direction | Name (parameter) | Type | QoS | Description |
|---|---|---|---|---|
| In | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` | Current velocity |
| In | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | 0 = no limit |
| Out | `cmd_vel` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Velocity command |
| Out | `local_plan` (`local_plan_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` | Short predicted trajectory seen by the plugin |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `controller_plugins` | string[] | `["FollowPath"]` | Must not be empty | List of plugin ids |
| `<id>.plugin` | string | `"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"` | Must be in the registry | → [controllers.md](controllers.md) |
| `controller_frequency` | double | `20.0` | > 0 | Compute rate (Hz) |
| `odom_topic` | string | `"odom"` | | |
| `cmd_vel_topic` | string | `"cmd_vel"` | | `cmd_vel_nav` when using a mux |
| `local_plan_topic` | string | `"local_plan"` | | |
| `speed_limit_topic` | string | `"speed_limit"` | | |
| `final_rotation_gain` | double | `1.5` | > 0 | Final rotation P gain |
| `final_rotation_speed` | double | `0.8` | > 0 | Final rotation max angular velocity (rad/s) |
| `max_linear_accel` | double | `0.0` | ≥ 0 | 0 = no acceleration limit (m/s²) |
| `max_angular_accel` | double | `0.0` | ≥ 0 | 0 = no acceleration limit (rad/s²) |
| `general_goal_checker.xy_goal_tolerance` | double | `0.25` | > 0 | Arrival distance (m) |
| `general_goal_checker.yaw_goal_tolerance` | double | `0.25` | > 0 | Arrival angle (rad) |
| `progress_checker.required_movement_radius` | double | `0.5` | > 0 | Moving this far counts as "progress" (m) |
| `progress_checker.movement_time_allowance` | double | `10.0` | > 0 | How long to tolerate no progress (s) |
| `progress_checker.required_angle` | double | `0.5` | > 0 | Turning this far also counts as "progress" (rad) |
| `startup_wait` | double | `1.0` | ≥ 0 | How long to wait for costmap and TF after a goal starts (s) |

## Example

```cpp
#include "srf/nodes/nav2/controller_server.hpp"

auto controller = std::make_unique<srf::nodes::nav2::ControllerServer>(
    context, *local_costmap, "controller_server",
    std::map<std::string, srf::ParamValue>{
        {"controller_plugins", std::vector<std::string>{"FollowPath"}},
        {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
        {"FollowPath.desired_linear_vel", 0.20},
        {"FollowPath.lookahead_dist", 0.35},
        {"cmd_vel_topic", std::string("cmd_vel_nav")},
        {"controller_frequency", 50.0},
        {"general_goal_checker.xy_goal_tolerance", 0.20},
        {"general_goal_checker.yaw_goal_tolerance", 0.35}});
```

To follow a path to the end on the same thread without the action, call `controller->follow_path(goal)` (blocking).

## Compared with ROS 2 Nav2

- **Same**: actions and error codes, `controller_plugins` + `<id>.plugin`, the `progress_checker.*` and `general_goal_checker.*` names, and the SpeedLimit convention (0 = none, `percentage`).
- **Different**:
  - The goal checker and progress checker are not plugins; **one of each is fixed inside the server**.
  - When position is right but heading is off, **the server itself rotates in place** (in Nav2 the plugin handles it).
  - The rule that slows down within 0.6 m of the end is built into the server (fixed values).
  - The percentage speed limit scales **the computed linear velocity**, not "a percentage of max speed". Angular velocity is not limited.
  - Acceleration limits (`max_*_accel`) can be applied in the server (leave them at 0 when using velocity_smoother).

## Caveats and limitations

- When preempted by a new goal, it does not publish `cmd_vel` 0 (because the new goal will continue publishing velocity right away). If that new goal then fails immediately, the failure publishes the 0.
- If `odom` doesn't arrive, the plugin receives zero velocity (which can make DWB, which uses acceleration limits, or RPP's rotation behave oddly).
- The arrival check is based on the **last path point**. Without planner_server, which sets the path's end yaw to the goal yaw, the heading check may not behave as intended.

## Related docs

- [nav2 overview](README.md) · [controllers.md](controllers.md) · [costmap.md](costmap.md) · [bt_navigator.md](bt_navigator.md)
- [Node list](../README.md) — velocity_smoother · collision_monitor · twist_mux

## Source locations

- [`include/srf/nodes/nav2/controller_server.hpp`](../../../include/srf/nodes/nav2/controller_server.hpp)
- [`src/nodes/nav2/controller_server.cpp`](../../../src/nodes/nav2/controller_server.cpp)
