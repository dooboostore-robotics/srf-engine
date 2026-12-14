# move_group — MoveGroup node

> **Summary**: Builds an arm chain from `robot_description`, handles `move_action` goals as IK → trajectory planning → controller execution, and publishes status and preview topics for the viewer.

## When to use

- When you need a higher-level node (grasping, placing, etc.) that moves the arm **by coordinates or joint angles**. In the actual app, the pick_place node calls `move_action`.
- When you want to **scrub back and forth** through a planned trajectory on screen to check it.

## Flow diagram

```mermaid
stateDiagram-v2
  [*] --> Waiting: created
  Waiting --> Ready: robot_description received<br/>→ chain and plugins ready
  Ready --> Ready: joint_states received (update current joints)
  Ready --> Planning: move_action goal (not busy)
  Planning --> Ready: failure (INVALID_GOAL / PLANNING_FAILED)<br/>or plan_only done
  Planning --> Executing: controller accepts goal
  Executing --> Ready: controller SUCCESSFUL → NONE
  Executing --> Ready: controller failure → CONTROLLER_FAILED
  Executing --> Ready: cancel → CANCELLED
  Executing --> Ready: error in arm_status → publish arm_stop, cancel controller
```

## How it works

1. **Build the chain**: when `robot_description` (a URDF string) arrives, it finds the 4 `joint_names` between `base_link` and `tip_link`, builds an `ArmChain`, and overrides the joint limits with `lower_limits` and `upper_limits`. It then creates and initializes the three plugins. If the same URDF arrives again, it is ignored.
2. **Current joints**: values from `joint_states` are used as current only when all 4 `joint_names` are found (if any is missing, the state is "unknown"). If `gripper_left_joint` is present, the gripper value is remembered too.
3. **Arm errors**: reads the `err=a,b,c,d,e;` part of the `arm_status` string; if any value is greater than 0, the arm is "in error". If an error occurs during execution, it publishes `arm_stop` and cancels the controller goal. While in error, new goals are rejected with `INVALID_GOAL`.
4. **Choose the target** (goal field priority):
   1. `preset` is `home` or `stow` → fixed joint values
   2. `joint_goal` has 4 values → checked against joint limits
   3. Otherwise → IK using the position of `target_pose` and **only the pitch** of its orientation (rejected if `z < min_tcp_z`). Yaw is not used, since the arm's structure determines it from position.
5. **Plan**: passes current joints → target joints, whether `cartesian` is set, and the velocity and acceleration limits to the planner plugin.
6. **Execute**: converts the trajectory to a `JointTrajectory`. Joint names are `joint_names` + **`gripper_left_joint`**, and the gripper value at each point is the goal's `grip` (clamped to 0~0.03 m; if negative, the current gripper value). It sends this via the controller_manager plugin, checks status every 10 ms, and publishes feedback every 0.1 s.
7. **Viewer topics**: a 0.05 s timer publishes progress during execution, and a 1 s timer publishes status and previews. If there is no target yet, it uses the current TCP as the target marker and publishes `moveit_target_pose` (a handle to drag in the viewer).

### Preset joint values (rad)

| Name | joint1 | joint2 | joint3 | joint4 |
|---|---|---|---|---|
| `home` | 0.5 | −1.75 | 1.35 | 0.8 |
| `stow` | 0.0 | −1.75 | 1.344 | 0.9023 |

These are hard-coded values for OpenMANIPULATOR-X.

## Interface

### Actions (server)

`move_action` — `moveit_msgs/MoveGroup` (SRF's reduced version). **Goals are rejected while executing (busy).**

| Goal field | Type | Use |
|---|---|---|
| `target_pose` | PoseStamped | Tool tip position (in `base_link`) + pitch (no frame transform) |
| `joint_goal` | double[] | Joint target when it has 4 values |
| `preset` | string | `"home"` · `"stow"` (highest priority) |
| `cartesian` | bool (`true`) | Request a straight-line TCP plan |
| `plan_only` | bool (`false`) | Return the trajectory only, do not execute |
| `grip` | double (`-1`) | Gripper target (m, 0~0.03); negative = keep current value |
| `planner_id` · `controller` | string | **Ignored** |

| Feedback | Value |
|---|---|
| `state` | `"executing"` |
| `progress` | elapsed / trajectory duration (0~1) |

| Result `error_code` | Value | When |
|---|---|---|
| `NONE` | 0 | Success (including plan_only) |
| `UNKNOWN` | 1 | Waiting for URDF chain or joint_states |
| `INVALID_GOAL` | 2 | Arm error, outside joint limits, below floor, IK failure |
| `PLANNING_FAILED` | 3 | Planner failure |
| `CONTROLLER_FAILED` | 4 | Controller rejected or failed; already executing |
| `CANCELLED` | 5 | Canceled |

The result's `trajectory` holds the planned `JointTrajectory`.

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | `robot_description` | `std_msgs/String` | `QOS_LATCHED` | URDF |
| In | `joint_states` | `sensor_msgs/JointState` | `QOS_DEFAULT` | Current joints |
| In | `arm_status` | `std_msgs/String` | `QOS_DEFAULT` | Only the `err=…;` part is read (`x` or blank = unknown) |
| Out | `moveit_status` | `std_msgs/String` | `QOS_DEFAULT` | Human-readable status text ("Plan OK: …", "Execute: 1.20 / 3.00 s (40%)") |
| Out | `moveit_state` | `std_msgs/String` | `QOS_DEFAULT` | `tcp=x,y,z;pitch=deg;grip=mm;points=N;duration=s;index=i;executing=0/1;has_plan=0/1;err=0/1` |
| Out | `moveit_arm` | `nav_msgs/Path` | `QOS_DEFAULT` | Link transforms of the preview pose (in `base_link`) |
| Out | `moveit_path` | `nav_msgs/Path` | `QOS_DEFAULT` | Planned TCP path (only when it changes) |
| Out | `moveit_target_pose` | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` | Target tool tip pose |
| Out | `arm_stop` (parameter) | `std_msgs/Empty` | `QOS_DEFAULT` | Emergency stop on arm error during execution |

### Services

| Name | Request → Response | Description |
|---|---|---|
| `<node_name>/scrub` (default `move_group/scrub`) | `std_msgs/String` (point index) → `std_msgs/Bool` | Shows the i-th pose of the planned trajectory on `moveit_arm`. `false` while executing or with no plan |

### Actions (client) and services (client)

- `controller_manager.action` (default `joint_trajectory_controller/follow_joint_trajectory`) — called by SimpleControllerManager ([controllers.md](controllers.md)).

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `base_link` | string | `"base_link"` | | Chain start link and output frame |
| `tip_link` | string | `"end_effector_link"` | | Chain end (TCP) |
| `joint_names` | string[] | `["joint1","joint2","joint3","joint4"]` | Must have 4 (otherwise error log) | |
| `lower_limits` | double[] | `[-π, -2.2, -2.0, -2.0]` | 4 values | Joint lower limits (override URDF values) |
| `upper_limits` | double[] | `[π, 2.2, 2.0, 2.2]` | 4 values | Joint upper limits |
| `max_joint_speed` | double | `0.35` | > 0 | rad/s |
| `max_joint_accel` | double | `1.0` | > 0 | rad/s² |
| `cartesian_speed` | double | `0.08` | > 0 | TCP m/s |
| `cartesian_accel` | double | `0.25` | > 0 | TCP m/s² |
| `sample_time` | double | `0.05` | > 0 | Trajectory point spacing (s) |
| `min_tcp_z` | double | `0.02` | | Tool tip targets below this are rejected (m) |
| `arm_stop_topic` | string | `"arm_stop"` | | |
| `kinematics.plugin` | string | `"srf_moveit/ArmChainKinematics"` | | |
| `planner.plugin` | string | `"srf_moveit/CartesianPlanner"` | | |
| `controller_manager.plugin` | string | `"srf_moveit/SimpleControllerManager"` | | |
| `controller_manager.action` | string | `"joint_trajectory_controller/follow_joint_trajectory"` | | Declared by SimpleControllerManager when the chain is ready |
| `controller_manager.switch_service` | string | `"controller_manager/switch_controller"` | | See "Caveats" below |
| `controller_manager.trajectory_controller` | string | `"joint_trajectory_controller"` | | |
| `controller_manager.manual_controller` | string | `"arm_command_controller"` | | |

## Example

```cpp
#include "srf/nodes/moveit/move_group.hpp"

auto move_group = std::make_unique<srf::moveit::MoveGroup>(
    context, "move_group",
    std::map<std::string, srf::ParamValue>{
        {"base_link", std::string("base_link")},
        {"tip_link", std::string("end_effector_link")},
        {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
        {"max_joint_speed", 0.35},
        {"cartesian_speed", 0.08},
        {"planner.plugin", std::string("srf_moveit/CartesianPlanner")},
        {"controller_manager.action", std::string("joint_trajectory_controller/follow_joint_trajectory")}});
```

Sending a goal:

```cpp
srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                  srf::msgs::moveit::MoveGroupResult>
    client(context, srf::msgs::moveit::MOVE_ACTION);

srf::msgs::moveit::MoveGroupGoal goal;
goal.target_pose.pose.position = {0.20, 0.0, 0.10};                     // in base_link (m)
goal.target_pose.pose.orientation = srf::tfmath::from_rpy(0.0, -0.5, 0.0);  // only pitch is used: pitch_down = −rpy.pitch → 0.5 rad down
goal.grip = 0.01;
auto result = client.send_goal(goal)->result(20.0);
auto move = std::any_cast<srf::msgs::moveit::MoveGroupResult>(result.result);
// move.error_code == MoveGroupResult::NONE ?
```

The same `Context` must contain a node that publishes `robot_description` (robot_state_publisher, etc.) and a [controller_manager](../../control/README.md) with JTC and JSB active.

## Compared with ROS 2 MoveIt

- **Same**: the action name `move_action`, the "model → IK → plan → FollowJointTrajectory execution" structure, and kinematics, planner, and controller manager split out into plugins.
- **Different**: see the [comparison table in the overview](README.md#compared-with-ros-2-moveit). Notably: fixed at 4 joints, no collision checking, `planner_id` and `controller` ignored, gripper joint name fixed to `gripper_left_joint`.

## Caveats and limitations

- **`move_action` does not switch controllers.** The `controller_manager.switch_service`, `trajectory_controller`, and `manual_controller` parameters are declared and switching code exists (`ensure_trajectory_controller`), but no Execute path calls it at the moment. If the manual-control `arm_command_controller` is active and the JTC is off, the JTC rejects the goal and you get `CONTROLLER_FAILED`. Turn the JTC on yourself with `switch_controller` before executing.
- The header comment says it also provides "the existing `moveit_*` topics for Viz", but the input topics (`moveit_target`, `moveit_preset`, Plan / Execute / Cancel) only have handler functions and are **not subscribed**. The only inputs are `move_action` and the `scrub` service; `moveit_*` topics are output only.
- If `robot_description` arrives **a second time with different content**, re-initializing the plugins tries to declare the `controller_manager.action` parameter again, fails, and leaves the chain "not ready". Publish the URDF only once.
- Goals run one at a time. A new goal during execution is rejected (no preemption); cancel first to change it.
- `target_pose.header.frame_id` is ignored. Always give coordinates in `base_link`.

## Related docs

- [moveit overview](README.md) · [kinematics](kinematics.md) · [planners](planners.md) · [controllers](controllers.md)
- [JointTrajectoryController](../../control/README.md#built-in-controllers-builtin_controllers) · [Node list](../README.md)

## Source locations

- [`include/srf/nodes/moveit/move_group.hpp`](../../../include/srf/nodes/moveit/move_group.hpp)
- [`src/nodes/moveit/move_group.cpp`](../../../src/nodes/moveit/move_group.cpp)
- [`include/srf/msgs/moveit_msgs.hpp`](../../../include/srf/msgs/moveit_msgs.hpp)
