# navigator — lightweight navigation (A* path + path following)

> **Summary**: Takes `goal_pose` (a single goal) or `goal_poses` (multiple goals), builds a **path with A\*** on `map`, and follows it by steering toward a point ahead (lookahead). The resulting velocity is published on `cmd_vel_nav`. A minimal version of nav2 (planner + controller + BT) squeezed into one node.

## When to use

- When a small robot or demo needs to **go to a point on the map** and the full nav2 stack ([nav2 nodes](nav2/README.md)) is too heavy.
- When you want "set goal", "multiple waypoints", and "preview" from the viewer out of the box.
- If you need dynamic obstacle avoidance, recovery behaviors, or behavior trees, use nav2.

## Flow diagram

```mermaid
flowchart LR
    M["map (latched)"] --> N[navigator]
    G["goal_pose<br/>(PoseStamped)"] --> N
    GS["goal_poses<br/>(Path)"] --> N
    P["preview_goal · preview_goals"] --> N
    C["cancel_goal (Empty)"] --> N
    TF["tf: map → base_footprint"] --> N
    N -- "cmd_vel_nav" --> MUX[twist_mux]
    N -- "plan (latched)" --> V[viewer]
    N -- "goal_status (latched)" --> V
    N -- "global_costmap/costmap<br/>local_costmap/costmap (latched)" --> V
```

States (`goal_status` string):

```mermaid
stateDiagram-v2
    [*] --> map_ready: map received ("map ready")
    map_ready --> following: goal_pose / goal_poses
    map_ready --> preview: preview_goal(s) — draws the path only
    following --> aligning: within goal xy_tolerance, heading off ("aligning waypoint")
    aligning --> waypoint_reached: intermediate goal heading OK → next segment
    waypoint_reached --> following
    aligning --> reached: final goal heading OK (stop)
    following --> canceled: cancel_goal
    following --> map_ready: new map (path discarded)
    reached --> following: new goal
```

## How it works

### 1. Map → cost grid

Every time `map` arrives, the goal in progress is discarded and the grid is rebuilt.

| Map value | Cost |
|---|---|
| −1 (unknown) | 255 — **not traversable** (drives only through known areas of the map) |
| ≥ 50 (wall) | 254 — not traversable |
| within `inflation` m of a wall | by distance, from 99 (right next to the wall) → 1 (edge) |
| everything else | 0 |

On a size-0 map (map_server `unload_map`) it reports "map unloaded", and on a malformed map "map invalid", publishing a stop command (0).

### 2. A* path

- Start = TF `map_frame → robot_frame`; goal = the message pose (transformed via TF if `frame_id` is empty or not `map_frame`).
- If the start or goal cell is blocked, it moves to the nearest free cell within a radius of 24 cells.
- 8-way moves (diagonals are forbidden if either side cell is blocked — no corner cutting). Cell cost is `distance moved + 0.01 × inflation value`, so paths slightly away from walls are preferred.
- `goal_poses` plans each segment between consecutive goals and merges them into one path. If any segment fails, the whole request is rejected. Goals that cannot be transformed are skipped.
- The plan is published on `plan` (latched). `preview_*` only plans and publishes; the robot doesn't move.

### 3. Following (`controller_frequency` Hz)

1. If the distance to the end of the current segment is within `xy_tolerance`:
   - Heading error within `yaw_tolerance` → for an intermediate goal, next segment ("waypoint reached"); for the final goal, stop ("reached").
   - Otherwise rotate in place, `w = clamp(1.5 × error, ±wz_max)` ("aligning waypoint").
2. Otherwise, take as the target the first path point at least `lookahead` m beyond the closest point on the path, and with the heading error `e` toward it:
   - `|e| > 1.2 rad` → rotate in place, `w = clamp(1.8e, ±wz_max)`
   - otherwise → `v = vx_max × max(0.25, 1 − |e|/1.6)`, `w = clamp(1.8e, ±wz_max)`
3. Publishes `local_costmap/costmap` (a `local_costmap_size` m square around the robot, cropped from the global grid) every `costmap_period`.

On `cancel_goal`, it publishes a stop command and an empty `plan`, and the state becomes "canceled".

## Interface

### Topics

| Direction | Default name (parameter) | Type | QoS |
|---|---|---|---|
| In | `map` (`map_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |
| In | `goal_pose` (`goal_topic`) | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` |
| In | `goal_poses` (`goals_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` |
| In | `preview_goal` (`preview_goal_topic`) | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` |
| In | `preview_goals` (`preview_goals_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` |
| In | `cancel_goal` (`cancel_topic`) | `std_msgs/Empty` | `QOS_DEFAULT` |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` |
| Out | `cmd_vel_nav` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` |
| Out | `plan` (`plan_topic`) | `nav_msgs/Path` | `QOS_LATCHED` |
| Out | `goal_status` (`status_topic`) | `std_msgs/String` | `QOS_LATCHED` (only on change) |
| Out | `global_costmap/costmap` (`global_costmap_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |
| Out | `local_costmap/costmap` (`local_costmap_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |

An empty `goal_poses` (0 poses) clears the goals and stops ("no goals").

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `map_topic` and the other 11 topic names | string | see table above | | Read at construction only |
| `map_frame` | string | `"map"` | | |
| `robot_frame` | string | `"base_footprint"` | | |
| `controller_frequency` | double | `20.0` | > 0 | Control rate (Hz, at construction) |
| `vx_max` | double | `0.20` | > 0 | Max linear velocity (m/s) |
| `wz_max` | double | `1.0` | > 0 | Max angular velocity (rad/s) |
| `lookahead` | double | `0.35` | > 0 | Target point distance (m) |
| `inflation` | double | `0.24` | > 0 | Wall inflation radius (m, applied when a map arrives) |
| `xy_tolerance` | double | `0.20` | > 0 | Arrival distance (m) |
| `yaw_tolerance` | double | `0.35` | > 0 | Arrival heading (rad) |
| `local_costmap_size` | double | `4.0` | > 0 | Local costmap side length (m) |
| `costmap_period` | double | `0.5` | > 0 | Local costmap publish period (s) |

## Example

```cpp
#include "srf/nodes/navigator.hpp"

nodes.push_back(std::make_unique<srf::nodes::Navigator>(
    context, "navigator",
    std::map<std::string, srf::ParamValue>{{"vx_max", 0.3}, {"inflation", 0.3}}));

// Send a goal from another node
srf::msgs::PoseStamped goal;
goal.header.frame_id = "map";
goal.pose.position = {2.0, 1.0, 0.0};
goal.pose.orientation = srf::tfmath::from_yaw(1.57);
publish("goal_pose", goal);
```

State: `navigator.active()`, `path_size()`.

## Differences from ROS 2

- nav2 is split into planner_server, controller_server, bt_navigator, and behavior_server, connected by actions (`navigate_to_pose`). This node takes goals **over topics only** and reports results as the `goal_status` string (not an action). If you need actions, use [nav2](nav2/README.md).
- It avoids **only obstacles on the map** (it doesn't look at the lidar). Real-time obstacles are handled by [collision_monitor](collision_monitor.md).
- The header comment says "pure pursuit", but the actual control is not a curvature computation; it is **angular velocity proportional to the heading error toward the target point** plus linear velocity reduced according to that error.

## Caveats and limitations

- Unknown cells (−1) are not traversable, so during SLAM it won't plan into areas not yet seen.
- When a new map arrives (possibly every second during mapping), **the goal in progress is canceled**. For driving while mapping, use [frontier_explorer](frontier_explorer.md) + nav2.
- Without a pose (`map → base_footprint` TF), it rejects the goal with "no map pose (2D Pose Estimate first)".
- It never drives backward.

## Related docs

- [twist_mux](twist_mux.md) — mixes `cmd_vel_nav` (priority 10) with human control
- [cartographer](cartographer.md) · [map_server](map_server.md) — map and pose
- [nav2](nav2/README.md) — the full navigation stack

## Source locations

- [`include/srf/nodes/navigator.hpp`](../../include/srf/nodes/navigator.hpp)
- [`src/nodes/navigator.cpp`](../../src/nodes/navigator.cpp)
