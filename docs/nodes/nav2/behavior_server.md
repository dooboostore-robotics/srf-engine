# behavior_server — recovery behaviors (spin, back up, wait)

> **Summary**: Provides three actions: `spin` (rotate in place), `backup` (drive backward), and `wait`. It publishes velocity directly on `cmd_vel` and uses `odom` to measure how far it has turned or traveled.

## When to use

- To **get unstuck** when bt_navigator fails to follow a path (called automatically).
- When you need a simple motion yourself, such as "half a turn in place" or "30 cm backward".

## Flow diagram

```mermaid
flowchart TD
  S["goal received"] --> L{"every 50 ms"}
  L --> C{"canceled?"}
  C -- yes --> Z1["cmd_vel 0 · '취소'"]
  C -- no --> T{"elapsed ≥ time_allowance?"}
  T -- yes --> Z2["cmd_vel 0 · TIMEOUT"]
  T -- no --> D{"target amount reached?<br/>(spin: accumulated rotation ≥ |target_yaw|<br/>backup: accumulated distance ≥ |backup_dist|)"}
  D -- yes --> Z3["cmd_vel 0 · NONE"]
  D -- no --> P["publish velocity<br/>spin: w = ±max_ang<br/>backup: v = −|backup_speed|"]
  P --> O["update accumulated amount from odom · feedback"]
  O --> L
```

## How it works

- **spin**: keeps publishing angular velocity `max_ang` in the direction of the sign of `target_yaw`. Each cycle it adds the (absolute) change in `odom` yaw and stops when the total reaches `|target_yaw|`.
- **backup**: publishes linear velocity `−|backup_speed|`. It adds up the distance moved in `odom` position and stops when it reaches `|backup_dist|`.
- **wait**: publishes only feedback (`time_left`) for `wait_duration` seconds, then publishes `cmd_vel` 0 once.
- In every case (success, timeout, cancel), it publishes `cmd_vel` 0 when it ends.

## Interface

### Actions (server)

| Name | Type | Goal (default) | Feedback | Error codes |
|---|---|---|---|---|
| `spin` | `nav2_msgs/Spin` | `target_yaw` (π), `time_allowance` (10 s) | `angular_distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=402 |
| `backup` | `nav2_msgs/BackUp` | `backup_dist` (0.3 m), `backup_speed` (0.1 m/s), `time_allowance` (10 s) | `distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=412 |
| `wait` | `nav2_msgs/Wait` | `wait_duration` (1 s) | `time_left` | `NONE`=0 |

Cancellation ends with action status `Canceled` and `error_msg="취소"` ("canceled").

### Topics

| Direction | Name (parameter) | Type | QoS |
|---|---|---|---|
| In | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` |
| Out | `cmd_vel_nav` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `cmd_vel_topic` | string | `"cmd_vel_nav"` | | Topic to publish velocity on |
| `odom_topic` | string | `"odom"` | | |
| `max_ang` | double | `1.0` | > 0 | spin angular velocity (rad/s) |
| `max_lin` | double | `0.1` | > 0 | Declared but **unused** (backup uses the goal's `backup_speed`) |

## Example

```cpp
#include "srf/nodes/nav2/behavior_server.hpp"

auto behavior = std::make_unique<srf::nodes::nav2::BehaviorServer>(
    context, "behavior_server",
    std::map<std::string, srf::ParamValue>{{"cmd_vel_topic", std::string("cmd_vel_nav")}});

// Spin half a turn directly
srf::ActionClient<srf::msgs::nav2::SpinGoal, srf::msgs::nav2::SpinFeedback, srf::msgs::nav2::SpinResult>
    spin(context, srf::msgs::nav2::SPIN_ACTION);
srf::msgs::nav2::SpinGoal goal;
goal.target_yaw = 3.14159;
goal.time_allowance = 8.0;
spin.send_goal(goal)->result(10.0);
```

## Compared with ROS 2 Nav2

- **Same**: action names, fields, and error code values.
- **Different**:
  - In Nav2 recovery behaviors are plugins (`behavior_plugins`); here the three are **fixed** (no drive_on_heading or assisted_teleop).
  - **No collision checking**. The `BackUpResult::COLLISION` code is defined but never used. In the real app, `collision_monitor` downstream does the blocking.
  - Progress is measured from the `odom` topic, not TF.

## Caveats and limitations

- If no `odom` has been received by the time the goal starts, the accumulated amount never grows and the goal **always ends in a timeout**.
- The three actions are separate action servers, so if goals arrive at the same time they can publish `cmd_vel` simultaneously. Normally only bt_navigator calls them, one at a time, so this is not a problem.

## Related docs

- [nav2 overview](README.md) · [bt_navigator.md](bt_navigator.md)
- [Node list](../README.md) — collision_monitor · twist_mux

## Source locations

- [`include/srf/nodes/nav2/behavior_server.hpp`](../../../include/srf/nodes/nav2/behavior_server.hpp)
- [`src/nodes/nav2/behavior_server.cpp`](../../../src/nodes/nav2/behavior_server.cpp)
