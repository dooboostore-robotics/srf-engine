# tf_echo — periodically print the transform between two frames

> **Summary**: Logs the transform of `source_frame` as seen from `target_frame` every `rate` Hz (console + `rosout`). Same output format as ROS's `tf2_echo`.

## When to use

- To **visually check** that the TF tree is connected properly or that sensor positions are right.
- To watch the robot's pose remotely with `srf topic echo rosout` (since logs go out on a topic).

## Flow diagram

```mermaid
flowchart LR
    TF["tf / tf_static"] --> L[TransformListener]
    L --> B[(Buffer)]
    T["timer (1/rate s)"] --> E[tf_echo.tick]
    B -- "lookup_transform(target, source)" --> E
    E -- "info log" --> C[console + rosout]
```

```mermaid
stateDiagram-v2
    [*] --> Idle: target or source is empty
    Idle --> Lookup: both names set
    Lookup --> Success: lookup succeeds → info log
    Lookup --> Failure: TransformException
    Failure --> Failure: same error is not printed again
    Failure --> Success: "lookup works again" info log, then value
    Success --> Lookup: next timer
```

## How it works

1. The node owns its own `Buffer` and `TransformListener`.
2. On every `rate` Hz timer tick it calls `buffer.lookup_transform(target_frame, source_frame)` (no time is given, so it returns the transform at the **latest common time**).
3. On success it emits an info log in this format:
   ```
   At time 12.345
   - Translation: [0.100, 0.000, 0.200]
   - Rotation: in Quaternion [0.000, 0.000, 0.000, 1.000]
   - Rotation: in RPY (radian) [0.000, 0.000, 0.000]
   ```
4. On failure it prints the error message once as a warning and **stays quiet while the same error continues**. When it succeeds again, it logs "`<target> -> <source> 조회가 다시 된다`" ("lookup works again").
5. If `target_frame` or `source_frame` is empty, it does nothing.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | (TransformListener, Reentrant) |
| In | `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF_STATIC` | |
| Out | `rosout` | `rcl_interfaces/Log` | `QOS_DEFAULT` | Emitted by the node logger |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `target_frame` | string | `""` | | Reference frame (e.g. `map`) |
| `source_frame` | string | `""` | | Frame to observe (e.g. `base_footprint`) |
| `rate` | double | `1.0` | > 0 | Output rate (Hz). Read **at construction only** |

## Example

```cpp
#include "srf_engine/nodes/tf_echo.hpp"

nodes.push_back(std::make_unique<srf_engine::nodes::TfEcho>(
    context, "tf_echo",
    std::map<std::string, srf_engine::ParamValue>{
        {"target_frame", std::string("map")},
        {"source_frame", std::string("base_footprint")},
        {"rate", 2.0},
    }));
```

`target_frame`/`source_frame` are read every tick, so changing them at runtime through the parameter service takes effect immediately.

## Differences from ROS 2

- It is a **node**, not a command-line tool. Put it in the app and change the target via parameters.
- Output goes to the node log (console + the `rosout` topic) rather than stdout, so it can be recorded and viewed remotely.

## Caveats and limitations

- `rate` is only used for the timer period at construction, so changing it later does not change the period.
- There is no lookup at a specific time and no setting for output decimal places.

## Related docs

- [Engine guide: TF](../README.md#tf-coordinate-transforms)
- [robot_state_publisher](robot_state_publisher.md)

## Source locations

- [`include/srf_engine/nodes/tf_echo.hpp`](../../include/srf_engine/nodes/tf_echo.hpp)
- [`src/nodes/tf_echo.cpp`](../../src/nodes/tf_echo.cpp)
