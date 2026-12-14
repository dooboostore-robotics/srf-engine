# nav2 — autonomous navigation stack

> **Summary**: A set of nodes that, given a single target pose on the map (`navigate_to_pose`), **plans a path (planner), follows it while producing velocity (controller), and recovers when stuck (behavior)**. Uses the same action names, messages, and plugin names as ROS 2 Nav2.

## When to use

- When the robot must **move on its own to coordinates on the map** ("go to the charger", "point A → point B → point C").
- When you want to **choose a path planning algorithm** (Navfn / Theta\* / Smac) or path following algorithm (Pure Pursuit / DWB / MPPI), **or swap in your own**.
- When you want to draw **no-go zones (keepout)** and **slow zones (speed)** on the map and have driving respect them.

> A simpler alternative: the `srf::nodes::Navigator` node, a single A\* + Pure Pursuit node ([Node list](../README.md)). If you don't need plugins, recovery, or costmaps, it is lighter.

## Components at a glance

| Node (class) | What it does | Doc |
|---|---|---|
| `BtNavigator` | Receives `navigate_to_pose` / `navigate_through_poses` and conducts the **plan → follow → (on failure) recover → replan** flow | [bt_navigator.md](bt_navigator.md) |
| `PlannerServer` | `compute_path_to_pose` — builds a **path (Path)** on the global costmap | [planner_server.md](planner_server.md) |
| `ControllerServer` | `follow_path` — publishes **velocity (cmd_vel) every cycle** while watching the local costmap | [controller_server.md](controller_server.md) |
| `BehaviorServer` | `spin` · `backup` · `wait` — rotate in place, drive backward, wait | [behavior_server.md](behavior_server.md) |
| `Costmap2DROS` | Layers the map, laser, and map marker zones into a **per-cell cost (0~255)** (two instances: global and local) | [costmap.md](costmap.md) |
| Local controller plugins | Regulated Pure Pursuit · DWB · MPPI · Rotation Shim | [controllers.md](controllers.md) |
| Global planner plugins | Navfn · Theta\* · Smac 2D · Smac Hybrid | [planners.md](planners.md) |

## Data flow

This is the configuration used in the actual app (the `recycling-ws` engine (srf-examples)). The nav2 nodes publish velocity on **`cmd_vel_nav`**, and downstream `twist_mux` → `velocity_smoother` → `collision_monitor` mix it with teleop, smooth it, and prevent collisions before sending the final `cmd_vel` to the wheel controller.

```mermaid
flowchart LR
  subgraph IN["Inputs"]
    MAP[["map<br/>(OccupancyGrid, latch)"]]
    SCAN[["scan<br/>(LaserScan)"]]
    MK[["map_markers<br/>(MapMarkers, latch)"]]
    TF[["TF<br/>map→odom→base_footprint"]]
    ODOM[["odom<br/>(Odometry)"]]
  end

  subgraph NAV2["nav2"]
    GC["global_costmap<br/>Costmap2DROS<br/>frame=map"]
    LC["local_costmap<br/>Costmap2DROS<br/>frame=odom, rolling"]
    PS["planner_server"]
    CS["controller_server"]
    BS["behavior_server"]
    BT["bt_navigator"]
  end

  MAP --> GC
  MK --> GC
  MK --> LC
  SCAN --> LC
  TF --> GC & LC & BT
  ODOM --> CS & BS

  GC -. "costmap() read directly" .-> PS
  LC -. "costmap() read directly" .-> CS
  GC -- "speed_limit<br/>(SpeedLimit, latch)" --> CS

  BT -- "compute_path_to_pose" --> PS
  BT -- "follow_path" --> CS
  BT -- "spin / backup / wait" --> BS

  PS -- "plan (Path, latch)" --> VIZ[viewer]
  CS -- "local_plan (Path)" --> VIZ
  BT -- "goal_status (String, latch)" --> VIZ

  CS -- "cmd_vel_nav" --> MUX
  BS -- "cmd_vel_nav" --> MUX
  TELEOP["teleop"] -- "cmd_vel_teleop" --> MUX
  MUX["twist_mux"] -- "cmd_vel_mux" --> SM["velocity_smoother"]
  SM -- "cmd_vel_smoothed" --> CM["collision_monitor"]
  CM -- "cmd_vel" --> DD["diff_drive_controller<br/>(control)"]
  DD -- "odom" --> ODOM
```

- Dashed lines are not topics but **direct reads through a C++ reference**. `PlannerServer` and `ControllerServer` take a `Costmap2DROS&` in their constructors and read `costmap()` directly (the costmap is not copied over a topic).
- `twist_mux`, `velocity_smoother`, and `collision_monitor` are regular nodes outside nav2 ([Node list](../README.md)). For `diff_drive_controller`, see the [control](../../control/README.md#built-in-controllers-builtin_controllers) docs.
- By default, `controller_server`'s `cmd_vel_topic` is `cmd_vel` and `behavior_server`'s is `cmd_vel_nav`. When using a mux as above, set both to `cmd_vel_nav`.

## One navigate_to_pose, step by step

```mermaid
sequenceDiagram
  autonumber
  participant C as client
  participant BT as bt_navigator
  participant PS as planner_server
  participant CS as controller_server
  participant BS as behavior_server

  C->>BT: navigate_to_pose (goal)
  BT->>PS: compute_path_to_pose (start=robot TF)
  PS-->>BT: path (+ plan topic latched)
  BT->>CS: follow_path (path)
  Note over BT: goal_status = "following"
  loop every 10 ms
    CS-->>BT: (in progress)
    BT-->>C: feedback (remaining straight-line distance · elapsed time · recoveries)
    alt replanning_period (default 1 s) elapsed
      BT->>PS: compute_path_to_pose
      PS-->>BT: new path
      BT->>CS: follow_path (new path) — previous goal ends with "새 경로로 바뀌었다"
    end
  end
  alt arrived
    CS-->>BT: error_code = NONE
    BT-->>C: result NONE, goal_status = "reached"
  else following failed (recoveries left)
    CS-->>BT: error_code ≠ NONE
    BT->>BS: spin (π)
    BT->>BS: backup (0.5 m, 0.1 m/s)  — when recovery_backup=true
    BT->>BS: wait (1 s)
    BT->>PS: replan immediately → follow_path
  else recoveries used up
    BT-->>C: result = controller error_code, goal_status = "failed"
  end
```

("새 경로로 바뀌었다" is the `error_msg` the controller returns when preempted; it means "switched to a new path".)

## Action and topic names

All action names are **global names without a node-name prefix** (one nav2 stack per `Context`).

| Name | Kind | Server | Message |
|---|---|---|---|
| `navigate_to_pose` | action | bt_navigator | `nav2_msgs/NavigateToPose` |
| `navigate_through_poses` | action | bt_navigator | `nav2_msgs/NavigateThroughPoses` |
| `compute_path_to_pose` | action | planner_server | `nav2_msgs/ComputePathToPose` |
| `compute_path_through_poses` | action | planner_server | `nav2_msgs/ComputePathThroughPoses` |
| `follow_path` | action | controller_server | `nav2_msgs/FollowPath` |
| `spin` · `backup` · `wait` | action | behavior_server | `nav2_msgs/Spin` · `BackUp` · `Wait` |
| `plan` | topic (latch) | planner_server, bt_navigator | `nav_msgs/Path` |
| `local_plan` | topic | controller_server | `nav_msgs/Path` |
| `<costmap_name>/costmap` | topic (latch) | Costmap2DROS | `nav_msgs/OccupancyGrid` |
| `speed_limit` | topic (latch) | Costmap2DROS (`speed_filter`) | `nav2_msgs/SpeedLimit` |
| `goal_status` | topic (latch) | bt_navigator | `std_msgs/String` |

Internally, actions work through the `<action>/send_goal` and `<action>/cancel_goal` services and the `<action>/_action/event` topic. Each server runs **goals one at a time, in order**.

## Example (full stack)

```cpp
#include "srf/nodes/nav2/behavior_server.hpp"
#include "srf/nodes/nav2/bt_navigator.hpp"
#include "srf/nodes/nav2/controller_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/nodes/nav2/planner_server.hpp"

using srf::ParamValue;
namespace nav2 = srf::nodes::nav2;

auto global = std::make_unique<nav2::Costmap2DROS>(
    context, "global_costmap",
    std::map<std::string, ParamValue>{
        {"global_frame", std::string("map")},
        {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
        {"robot_radius", 0.22},
        {"inflation_radius", 0.55}});
auto local = std::make_unique<nav2::Costmap2DROS>(
    context, "local_costmap",
    std::map<std::string, ParamValue>{
        {"global_frame", std::string("odom")},
        {"plugins", std::vector<std::string>{"obstacle_layer", "keepout_filter", "inflation_layer"}},
        {"rolling_window", true}, {"width", 3.0}, {"height", 3.0},
        {"robot_radius", 0.22}, {"inflation_radius", 0.35}});

// Costmaps are passed by reference → create them before planner/controller, and keep them alive longer.
auto planner = std::make_unique<nav2::PlannerServer>(
    context, *global, "planner_server",
    std::map<std::string, ParamValue>{{"planner_plugins", std::vector<std::string>{"GridBased"}}});
auto controller = std::make_unique<nav2::ControllerServer>(
    context, *local, "controller_server",
    std::map<std::string, ParamValue>{
        {"controller_plugins", std::vector<std::string>{"FollowPath"}},
        {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
        {"cmd_vel_topic", std::string("cmd_vel_nav")}});
auto behavior = std::make_unique<nav2::BehaviorServer>(context);   // cmd_vel_nav is the default
auto bt = std::make_unique<nav2::BtNavigator>(context);
```

Sending a goal:

```cpp
srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                  srf::msgs::nav2::NavigateToPoseResult>
    client(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION);
srf::msgs::nav2::NavigateToPoseGoal goal;
goal.pose.header.frame_id = "map";
goal.pose.pose.position = {2.0, 1.0, 0.0};
goal.pose.pose.orientation.w = 1.0;
auto handle = client.send_goal(goal);
auto result = handle->result(60.0);   // ActionResult (status + std::any result)
```

## Choosing plugins

Plugins are selected through a **static name → factory registry** instead of pluginlib. Put the same strings as in Nav2 into the parameters.

```mermaid
flowchart LR
  P["controller_plugins = [FollowPath]<br/>FollowPath.plugin = '...RegulatedPurePursuitController'"] --> R{"ControllerRegistry<br/>(builtin_controllers())"}
  R -- "create(name)" --> I["RegulatedPurePursuitController"]
  I -- "configure(*this, 'FollowPath')" --> N["declare parameters 'FollowPath.*'"]
```

To use your own plugin, `add` it to the registry and pass the registry as the last argument of the server constructor.

```cpp
nav2::ControllerRegistry registry = nav2::builtin_controllers();
registry.add("my_pkg::MyController", [] { return std::make_unique<MyController>(); });
nav2::ControllerServer controller(context, *local, "controller_server",
    {{"FollowPath.plugin", std::string("my_pkg::MyController")}}, registry);
```

## Compared with ROS 2 Nav2

| | ROS 2 Nav2 | SRF |
|---|---|---|
| Action, message, and plugin names | — | **Same** (`navigate_to_pose`, `nav2_navfn_planner::NavfnPlanner` …) |
| Behavior tree | Reads BehaviorTree.CPP XML | The default BT's flow (`navigate_to_pose_w_replanning_and_recovery`) is **fixed in C++ code**. The `behavior_tree` field is ignored |
| Plugin loading | pluginlib (.so) | Static registry (`builtin_*()` + `add`) |
| Costmap sharing | Each server owns its own costmap node | `Costmap2DROS` is created separately and **passed by reference** |
| Lifecycle | lifecycle nodes + lifecycle_manager | Construction = start, destruction = stop |
| Footprint | Polygon or radius | **Radius (`robot_radius`) only** |
| Costmap filters | Mask images + filter info server | Reads **map marker zones** (`map_markers`) directly |
| Velocity smoother, collision monitor | nav2 packages | Regular nodes outside nav2 (same role) |

## Caveats and limitations

- Because all action names are global, **only one nav2 stack fits in a `Context`**.
- `navigate_through_poses` does no recovery or replanning ([bt_navigator.md](bt_navigator.md)).
- Failures usually still have action status `Succeeded`; **tell success from failure by `result.error_code`** (only cancellation gives `Canceled`). See the "results" table in each doc below.

## Related docs

- [Node list](../README.md) — twist_mux, velocity_smoother, collision_monitor, navigator, map_marker, etc.
- [control](../../control/README.md) — `diff_drive_controller` (cmd_vel → wheels)
- [moveit](../moveit/README.md) — arm planning (same plugin structure as nav2)

## Source locations

- [`include/srf/nodes/nav2/`](../../../include/srf/nodes/nav2/) — headers (servers, costmap, controllers, planners)
- [`src/nodes/nav2/`](../../../src/nodes/nav2/) — implementations
- [`include/srf/msgs/nav2_msgs.hpp`](../../../include/srf/msgs/nav2_msgs.hpp) — action messages, error codes, action name constants
- [`tests/test_nav2.cpp`](../../../tests/test_nav2.cpp) — full stack usage example (driving, cancellation)
