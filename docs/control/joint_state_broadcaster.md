# joint_state_broadcaster — joint state publishing

> **In one line**: collects the hardware's `<joint>/position` state interfaces (plus `velocity` · `effort` if present) and publishes them on `joint_states` (`sensor_msgs/JointState`) on every update.

## When to use

- Almost always. `robot_state_publisher` (TF), `move_group` and the viewer all read `joint_states`.

## Flow diagram

```mermaid
flowchart LR
  P{"joints parameter<br/>empty?"} -- yes --> A["every state interface<br/>whose name ends in '/position'"]
  P -- no --> B["'&lt;j&gt;/position' in joints order<br/>(on_init fails if missing)"]
  A & B --> ACT["on_activate:<br/>look up '/velocity' · '/effort' per joint"]
  ACT --> U["publish JointState on every update<br/>name · position (+velocity · effort)"]
```

## How it works

- **Joint selection (`on_init`)**: if `joints` is set, uses that order; otherwise uses every `…/position` interface the hardware exports (sorted by name). Fails if there are none.
- **velocity · effort (`on_activate`)**: looks up `<j>/velocity` and `<j>/effort` for each joint. If **at least one joint** has them, the array is filled and joints without them get `NaN`. If no joint has them, the array is left empty.
- **Publishing (`update`)**: once per controller manager cycle while active, `header.stamp = time`. There is no publish-rate parameter (= `update_rate` or the control hook period).
- It uses no command interfaces, so it never conflicts with other controllers.

## Interface

### Topics

| Direction | Name | Type | QoS |
|---|---|---|---|
| Output | `joint_states` (fixed) | `sensor_msgs/JointState` | `QOS_DEFAULT` |

### Parameters (after `<name>.`, declared on the ControllerManagerNode node)

| Name | Type | Default | Description |
|---|---|---|---|
| `type` | string | — | `joint_state_broadcaster/JointStateBroadcaster` |
| `joints` (ro) | string[] | `[]` | Empty means all position interfaces |

### State / command interfaces

| Reads | Writes |
|---|---|
| `<j>/position` (required), `<j>/velocity` · `<j>/effort` (optional) | none |

## Usage example

```cpp
{"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", /* … */}},
{"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
// omit joints and both arm and wheel joints are published
```

## Similarities and differences with ROS 2 ros2_control

- **Same**: type name, empty `joints` means all joints, `joint_states` topic.
- **Different**: no `interfaces`, `map_interface_to_joint_state` or `use_local_topics` parameters, and `dynamic_joint_states` is not published. The topic name is fixed.

## Caveats and limitations

- Publish rate = control rate, so running at 100 Hz means `joint_states` is also 100 Hz.
- With `joints` empty, the order is by interface name (lexicographic).

## Related docs

- [control overview](README.md) · [node list](../nodes/README.md) · [move_group](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/move_group.md)

## Source

- [`include/srf_engine/control/joint_state_broadcaster.hpp`](../../include/srf_engine/control/joint_state_broadcaster.hpp)
- [`src/control/joint_state_broadcaster.cpp`](../../src/control/joint_state_broadcaster.cpp)
