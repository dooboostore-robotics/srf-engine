# twist_mux — pick one of several velocity commands

> **Summary**: Of the velocity commands coming from multiple sources (navigation, teleop, scripts, …), sends only the **highest-priority live** one to `cmd_vel_out`. A `lock` topic (`std_msgs/Bool`) can block everything at or below a given priority. Same concept as ROS `twist_mux`.

## When to use

- When navigation is driving the robot and you want a human **cutting in** with a joystick or keyboard to win.
- When you need something like an emergency stop button: "while this signal is on, block all lower-level commands".

## Flow diagram

```mermaid
flowchart LR
    N["cmd_vel_nav<br/>(navigation, priority 10)"] --> M[twist_mux]
    T["cmd_vel_teleop<br/>(teleop, priority 100)"] --> M
    L["lock topic<br/>(std_msgs/Bool)"] -. block .-> M
    M -- "cmd_vel_out<br/>(winning input as is)" --> S[velocity_smoother]
```

```mermaid
flowchart TD
    A[Twist arrives on input X] --> B[update X's last receive time]
    B --> C[select live input]
    C --> D{"did X win?<br/>(within timeout · above lock · highest priority)"}
    D -- yes --> P[publish as is on cmd_vel_out]
    D -- no --> Q[drop]
```

## How it works

1. **Input list**: the `topics` parameter is a **list of input names** (not topic names). For each name, the constructor declares `<name>.topic`, `<name>.timeout`, and `<name>.priority` parameters.
   - For `navigation`, the defaults are `cmd_vel_nav` / 0.5 s / priority 10
   - For `teleop`, the defaults are `cmd_vel_teleop` / 0.5 s / priority 100
   - For any other name, the default topic is the name itself / 0.5 s / priority 50
2. **Selection**: an input is live if it has been received at least once and the last message arrived within `timeout` seconds. Among live inputs, the highest priority wins. On a tie, the name that sorts later alphabetically wins.
3. **When it publishes**: **each time** a message from the winning input arrives, that message is republished as is on `cmd_vel_out`. There is no timer.
4. **lock**: each name in `locks` gets `<name>.topic` (default: the name), `<name>.timeout` (default 0), and `<name>.priority` (default 255). A lock is **engaged** if either:
   - the last value received was `true`
   - `timeout > 0` and no message has arrived for `timeout` seconds (heartbeat lost → block to be safe; counted from start time)
   Every input whose priority is **at or below** an engaged lock's priority is blocked.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `<input>.topic` (defaults `cmd_vel_nav`, `cmd_vel_teleop`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Velocity command |
| In | value of `<lock>.topic` | `std_msgs/Bool` | `QOS_COMMAND` | `true` blocks |
| Out | value of the `cmd_vel_out` parameter (default `cmd_vel_out`) | `geometry_msgs/Twist` | `QOS_DEFAULT` | Winning command |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `cmd_vel_out` | string | `"cmd_vel_out"` | | Output topic. Empty means no output |
| `topics` | string[] | `["navigation", "teleop"]` | read-only | List of input names |
| `locks` | string[] | `[]` | read-only | List of lock names |
| `<input>.topic` | string | see above | read-only | Input topic |
| `<input>.timeout` | double | `0.5` | > 0 | How long an input counts as live (s) |
| `<input>.priority` | int | 10 / 100 / 50 | 0~255 | Higher wins |
| `<lock>.topic` | string | lock name | read-only | Lock topic |
| `<lock>.timeout` | double | `0.0` | ≥ 0 | 0 disables the timeout check |
| `<lock>.priority` | int | `255` | 0~255 | Blocks inputs at or below this value |

> `topics`, `locks` and every `.topic` are read-only: they are set at construction and fix the subscriptions. `timeout` and `priority` can be changed at runtime and take effect on the next message. `cmd_vel_out` can be changed at runtime too.

## Example

```cpp
#include "srf_engine/nodes/twist_mux_node.hpp"

nodes.push_back(std::make_unique<srf_engine::nodes::TwistMuxNode>(
    context, "twist_mux",
    std::map<std::string, srf_engine::ParamValue>{
        {"cmd_vel_out", std::string("cmd_vel_mux")},
        {"topics", std::vector<std::string>{"navigation", "teleop", "script"}},
        {"script.topic", std::string("cmd_vel_script")},
        {"script.priority", 50},
        {"locks", std::vector<std::string>{"estop"}},
        {"estop.topic", std::string("e_stop")},
        {"estop.priority", 255},   // blocks everything when engaged
    }));
```

The currently winning input name is available via `mux.active()`, and the highest engaged lock priority via `mux.lock_priority()` (-1 if none).

## Differences from ROS 2

- Like ROS `twist_mux`, it publishes nothing once all inputs go stale. In SRF, the next stage, [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother.md), ramps velocity to zero after `input_timeout`.
- There is no `diagnostics` topic and no `TwistStamped` input.
- Configuration is given as node parameters (`<name>.topic`, etc.), not YAML.

## Caveats and limitations

- Even when every input times out, it **does not publish a stop command**. Used alone, hardware that received the last command may keep moving, so put a velocity_smoother or a hardware-side command timeout after it.
- It also does not publish a stop command when a lock engages (messages from blocked inputs are simply dropped).

## Related docs

- [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother.md) → [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor.md) — usually chained in this order
- [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator.md) · [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md)

## Source locations

- [`include/srf_engine/nodes/twist_mux_node.hpp`](../../include/srf_engine/nodes/twist_mux_node.hpp)
- [`src/nodes/twist_mux_node.cpp`](../../src/nodes/twist_mux_node.cpp)
