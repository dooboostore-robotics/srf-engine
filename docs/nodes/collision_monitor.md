# collision_monitor — the last safety stage (checks velocity commands against lidar)

> **Summary**: Checks the velocity command just before it reaches the hardware against **lidar points + polygons/circles around the robot**. If an obstacle is inside a zone, it stops (`stop`), slows down (`slowdown`), or limits (`limit`) the command before publishing it on `cmd_vel`. A minimal version of nav2's `collision_monitor`.

## When to use

- When the robot must react to obstacles not on the map (people, boxes) **independently of the planner**.
- When you want to avoid hitting walls even during teleoperation.
- When you want the robot to **stop safely** if a sensor drops out (`source_timeout`).

## Flow diagram

```mermaid
flowchart LR
    I["cmd_vel_mux<br/>(velocity command)"] --> C[collision_monitor]
    S["scan<br/>(LaserScan)"] --> C
    TF["tf / tf_static"] --> C
    TP["cmd_vel_teleop<br/>(detects human control)"] -.-> C
    C -- "cmd_vel" --> HW[hardware]
    C -- "collision_status<br/>(String, latched)" --> UI[viewer / logs]
```

Default zones seen from above the robot (in `base_footprint`, x = forward):

```mermaid
flowchart TB
    subgraph PolygonSlow["PolygonSlow (slowdown): x 0~0.5, y ±0.2"]
      subgraph PolygonStop["PolygonStop (stop): x 0~0.3, y ±0.15"]
        R((robot origin))
      end
    end
```

```mermaid
flowchart TD
    A[cmd_vel_in arrives] --> E{enabled?}
    E -- no --> PASS[pass through as is<br/>status disabled]
    E -- yes --> T{"ignore_collision_during_teleop and<br/>teleop within teleop_timeout?"}
    T -- yes --> PASS2[pass through as is<br/>status teleop]
    T -- no --> F{"have all sources sent an observation<br/>within source_timeout?"}
    F -- no --> STOP["publish 0<br/>no fresh observation: stop"]
    F -- yes --> P[check each zone for at least min_points points]
    P --> ESC[apply escape exceptions on stop]
    ESC --> BEST[pick the slowest result] --> OUT[publish cmd_vel + status]
```

## How it works

1. **Build observations**: for each source in `observation_sources`, receives a `LaserScan` and builds a list of 2D points transformed via TF into `base_frame_id`. Points closer than `range_min`, farther than `min(range_max, max_observation_range)`, or infinite are dropped. Scans whose TF lookup fails are dropped. If the scan stamp is 0, the current time is used.
2. **Freshness check**: when a command arrives, if any source has no observation or one older than `source_timeout` seconds, it **always publishes 0**.
3. **Zone check**: for each enabled zone, if at least `min_points` points fall inside, that zone's action applies.
   - `stop` → (0, 0)
   - `slowdown` → linear and angular velocity × `slowdown_ratio`
   - `limit` → clamp to `±linear_limit`, `±angular_limit`
   - `approach` → currently handled the same as `slowdown` (no time-to-collision computation as in nav2)
4. **Escape exceptions** (only when a `stop` zone blocks):
   - If a front zone (one with points where x > 0) blocks and the command is **reverse**, reversing is allowed at `reverse_escape_ratio`.
   - If the command is an **in-place rotation** (linear velocity ≈ 0) and the nearest point is at least `rotation_clearance` away, rotation is allowed at angular velocity × `rotation_escape_ratio`.
   (These let a robot that stopped in front of a wall get out.)
5. **Pick the result**: among all zone results, publishes the one with the smallest absolute linear velocity (on a tie, the smaller angular velocity). Only `linear.x` and `angular.z` are published.
6. **Teleop bypass**: with `ignore_collision_during_teleop=true`, checking is turned off while `teleop_topic` has received a command within the last `teleop_timeout` seconds (the command itself still comes from `cmd_vel_in_topic`; the teleop topic is used only to know that "a human is driving").
7. **Status**: publishes strings such as `"enabled"`, `"disabled"`, `"enabled | PolygonStop: stop"`, `"enabled | no fresh observation: stop"`, latched, **only when they change**.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `cmd_vel_in_topic` (default `cmd_vel_mux`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Command to check |
| In | value of `<source>.topic` (default `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | Observations |
| In | value of `teleop_topic` (default `cmd_vel_teleop`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Human control detection |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | Scan → body transform |
| Out | value of `cmd_vel_out_topic` (default `cmd_vel`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Safe command |
| Out | value of `status_topic` (default `collision_status`) | `std_msgs/String` | `QOS_LATCHED` | Status string |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `base_frame_id` | string | `"base_footprint"` | | Zone frame |
| `cmd_vel_in_topic` | string | `"cmd_vel_mux"` | | |
| `cmd_vel_out_topic` | string | `"cmd_vel"` | | |
| `teleop_topic` | string | `"cmd_vel_teleop"` | | |
| `status_topic` | string | `"collision_status"` | | |
| `source_timeout` | double | `2.0` | > 0 | Stop if observations are older than this (s) |
| `teleop_timeout` | double | `0.5` | > 0 | How long human control is considered active (s) |
| `max_observation_range` | double | `1.5` | > 0 | Points farther than this are ignored (m) |
| `reverse_escape_ratio` | double | `0.3` | 0~1 | Reverse ratio allowed when the front is blocked |
| `rotation_clearance` | double | `0.22` | ≥ 0 | Minimum distance for allowing in-place rotation (m) |
| `rotation_escape_ratio` | double | `0.5` | 0~1 | In-place rotation ratio allowed |
| `enabled` | bool | `true` | | When off, commands pass through as is (changeable at runtime) |
| `ignore_collision_during_teleop` | bool | `false` | | Disable checking during human control |
| `polygons` | string[] | `["PolygonStop", "PolygonSlow"]` | | List of zone names |
| `observation_sources` | string[] | `["scan"]` | | List of source names |

Per zone (`<zone>.` prefix):

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `type` | string | `PolygonStop`/`PolygonSlow`: `"polygon"`, others: `"circle"` | `polygon`·`circle` | |
| `points` | double[] | Stop: `[0.3, 0.15, 0.3, -0.15, 0.0, -0.15, 0.0, 0.15]`<br/>Slow: `[0.5, 0.2, 0.5, -0.2, 0.0, -0.2, 0.0, 0.2]`<br/>others: `[]` | Empty or at least 3 x,y pairs | `[x1, y1, x2, y2, …]` |
| `radius` | double | `0.3` | > 0 | Circle radius |
| `action_type` | string | Stop: `"stop"`, Slow: `"slowdown"`, others: `"stop"` | `stop`·`slowdown`·`limit`·`approach` | |
| `min_points` | int | `4` | > 0 | Reacts only when this many points are inside |
| `slowdown_ratio` | double | `0.3` | 0~1 | |
| `linear_limit` | double | `0.1` | ≥ 0 | For `limit` (m/s) |
| `angular_limit` | double | `0.5` | ≥ 0 | For `limit` (rad/s) |
| `enabled` | bool | `true` | | Turn the zone on/off (read at construction) |

Per source: `<source>.topic` (string, default: the source name).

## Example

```cpp
#include "srf/nodes/collision_monitor.hpp"

nodes.push_back(std::make_unique<srf::nodes::CollisionMonitor>(
    context, "collision_monitor",
    std::map<std::string, srf::ParamValue>{
        {"cmd_vel_in_topic", std::string("cmd_vel_smoothed")},
        {"polygons", std::vector<std::string>{"PolygonStop", "Around"}},
        {"Around.type", std::string("circle")},
        {"Around.radius", 0.6},
        {"Around.action_type", std::string("limit")},
        {"Around.linear_limit", 0.15},
        {"ignore_collision_during_teleop", true},
    }));
```

To turn it off/on at runtime, change `enabled` via `collision_monitor/set_parameters` ([parameter services](../README.md#parameter-services)).

## Differences from ROS 2

- Only `LaserScan` observation sources are accepted (no PointCloud or Range).
- The `approach` action is handled like `slowdown`, without time-to-collision computation.
- There is no dynamic zone input over a topic (`polygon_sub_topic`) and no velocity-dependent zones (`VelocityPolygon`).
- Instead, it has **reverse and in-place rotation escape exceptions** and a **bypass during human control**.
- Output is published only when a command comes in (no timer of its own).

## Caveats and limitations

- Zone configuration, sources, and topic names are read **at construction only**. What you can change at runtime is `enabled` and the values read on every command (`source_timeout`, `*_escape_ratio`, etc.).
- In the status string, `limit` and `approach` are also shown as `"slowdown"`.
- Without a TF between the scan and the body (`base_footprint → base_scan`), no observations are produced and the robot **stays stopped**. Check [robot_state_publisher](robot_state_publisher.md) first.
- Scans received while `enabled=false` are dropped, so right after re-enabling it may briefly stop with "no fresh observation".

## Related docs

- [twist_mux](twist_mux.md) → [velocity_smoother](velocity_smoother.md) → **collision_monitor** → hardware
- [map_marker](map_marker.md) — keepout and speed zones on the map (used at the planning stage)
- [nav2](nav2/README.md)

## Source locations

- [`include/srf/nodes/collision_monitor.hpp`](../../include/srf/nodes/collision_monitor.hpp)
- [`src/nodes/collision_monitor.cpp`](../../src/nodes/collision_monitor.cpp)
