# velocity_smoother — smooth velocity commands within acceleration limits

> **Summary**: Clamps incoming velocity commands (`cmd_vel_mux`) to the maximum speed and publishes, at a fixed rate on `cmd_vel_smoothed`, a value that follows the command step by step without exceeding the maximum acceleration. When input stops, it ramps down to zero. A minimal version of nav2's `velocity_smoother`.

## When to use

- When commands jumping from 0 to full speed make the robot jerk or the wheels slip.
- When you want the robot to **stop on its own** if whatever was sending commands dies (`input_timeout`).
- It usually sits in the order `twist_mux → velocity_smoother → collision_monitor → hardware`.

## Flow diagram

```mermaid
flowchart LR
    I["cmd_vel_mux<br/>(Twist)"] --> V[velocity_smoother]
    V -- "every frequency Hz<br/>cmd_vel_smoothed" --> C[collision_monitor]
```

```mermaid
xychart-beta
    title "Output for a 0.26 m/s target with max_linear_accel 0.5 m/s²"
    x-axis "time (s)" [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    y-axis "linear velocity (m/s)" 0 --> 0.3
    line [0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.26, 0.26]
```

## How it works

1. **Input**: takes `linear.x` and `angular.z` from `cmd_vel_in_topic`, clamps them to `±max_linear_speed` and `±max_angular_speed`, and stores the result as the **target**. Other components (`linear.y`, etc.) are discarded.
2. **Tick** (`frequency` Hz):
   - `dt` = time since the last tick (clamped to 0~0.2 s; `1/frequency` on the first tick).
   - If `input_timeout` seconds have passed since the last input, the target becomes 0.
   - Output = output moved toward the target by at most `max_*_accel × dt`.
   - If the target is 0 and the output is below `1e-4`, the output becomes exactly 0.
   - Publishes on `cmd_vel_out_topic`. **It publishes every tick even without input** (keeps sending 0 while stopped).
3. Deceleration uses the same limit as acceleration (there is no separate deceleration limit).

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `cmd_vel_in_topic` (default `cmd_vel_mux`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Raw command |
| Out | value of `cmd_vel_out_topic` (default `cmd_vel_smoothed`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Smoothed command (`linear.x` and `angular.z` only) |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `cmd_vel_in_topic` | string | `"cmd_vel_mux"` | | Input topic (read at construction only) |
| `cmd_vel_out_topic` | string | `"cmd_vel_smoothed"` | | Output topic |
| `max_linear_accel` | double | `0.5` | > 0 | Linear acceleration limit (m/s²) |
| `max_angular_accel` | double | `2.0` | > 0 | Angular acceleration limit (rad/s²) |
| `max_linear_speed` | double | `0.26` | > 0 | Linear velocity limit (m/s) |
| `max_angular_speed` | double | `1.82` | > 0 | Angular velocity limit (rad/s) |
| `frequency` | double | `50.0` | > 0 | Output rate (Hz, read at construction only) |
| `input_timeout` | double | `0.5` | > 0 | Target becomes 0 after this long without input (s) |

The default velocity limits (0.26 m/s, 1.82 rad/s) match the TurtleBot3 Burger.

## Example

```cpp
#include "srf/nodes/twist_mux.hpp"
#include "srf/nodes/velocity_smoother.hpp"

nodes.push_back(std::make_unique<srf::nodes::TwistMux>(
    context, "twist_mux", std::map<std::string, srf::ParamValue>{{"cmd_vel_out", std::string("cmd_vel_mux")}}));
nodes.push_back(std::make_unique<srf::nodes::VelocitySmoother>(
    context, "velocity_smoother",
    std::map<std::string, srf::ParamValue>{
        {"max_linear_speed", 0.5},
        {"max_linear_accel", 1.0},
    }));
```

## Differences from ROS 2

- No `OPEN_LOOP`/`CLOSED_LOOP` (odometry feedback), per-axis array parameters (`max_velocity: [x, y, theta]`), separate deceleration limits, or deadband as in the nav2 version. Only the two differential-drive axes `linear.x` and `angular.z` are handled.
- Default topic names differ (nav2: `cmd_vel` → `cmd_vel_smoothed`, SRF: `cmd_vel_mux` → `cmd_vel_smoothed`).

## Caveats and limitations

- The two axes are limited independently, so while driving a curve the ratio of linear to angular velocity (the turning radius) can briefly change.
- Limits are read every tick, so runtime changes apply immediately, but `frequency` and the input topic are fixed at construction.

## Related docs

- [twist_mux](twist_mux.md) · [collision_monitor](collision_monitor.md)

## Source locations

- [`include/srf/nodes/velocity_smoother.hpp`](../../include/srf/nodes/velocity_smoother.hpp)
- [`src/nodes/velocity_smoother.cpp`](../../src/nodes/velocity_smoother.cpp)
