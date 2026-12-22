# control — hardware control layer (ros2_control equivalent)

> **In one line**: a scaled-down ros2_control made of `Control`, which exposes a piece of hardware as **named values (state/command interfaces)**; **controllers (`Controller`)**, which read and write those values every cycle; and **`ControllerManagerNode` / `ControlManager`**, which connect the two and manage lifecycle, conflicts and timing.

## When to use

- When **attaching real devices to SRF**, such as motor boards, arms or wheels — implement a single `Control` and you get the joint state broadcaster, trajectory execution, differential drive and manual command controllers as-is.
- When the same joints must **switch between trajectory execution (JTC) and manual control (forward)** (`switch_controller`).

## Components at a glance

| Name | What it does | Docs |
|---|---|---|
| `Control` | Hardware adapter — exports interfaces, `read()` · `write()` | This document |
| `ControlManager` | Real-time loop that runs several `Control`s, **each with its own read/write period** (+ control hook) | This document |
| `ControllerManagerNode` | Node. Loads, configures, activates and switches controllers; `update()` loop; 4 services | This document |
| `JointStateBroadcaster` | position (+velocity, effort) state → `joint_states` | [joint_state_broadcaster.md](joint_state_broadcaster.md) |
| `JointTrajectoryController` | `FollowJointTrajectory` action → interpolated position commands | [`joint_trajectory_controller.hpp`](../../include/srf_engine/control/joint_trajectory_controller.hpp) |
| `ForwardCommandController` | `JointState` topic → position commands as-is | [`forward_command_controller.hpp`](../../include/srf_engine/control/forward_command_controller.hpp) |
| `DiffDriveController` | `cmd_vel` → wheel velocity commands, wheel positions → `odom` | [`diff_drive_controller.hpp`](../../include/srf_engine/control/diff_drive_controller.hpp) |

## Overview

```mermaid
flowchart LR
  subgraph HW["Control (hardware adapter, implemented by the project)"]
    SI["state interfaces<br/>joint1/position<br/>wheel_left_joint/position …"]
    CI["command interfaces<br/>joint1/position<br/>wheel_left_joint/velocity …"]
  end
  subgraph CM["ControllerManagerNode (node)"]
    JSB["joint_state_broadcaster"]
    JTC["joint_trajectory_controller"]
    FWD["arm_command_controller<br/>(forward, usually inactive)"]
    DD["diff_drive_controller"]
  end
  SI --> JSB -- "joint_states" --> OUT1["move_group · robot_state_publisher"]
  SI --> JTC
  SI --> DD -- "odom" --> OUT2["ekf"]
  MV["move_group"] -- "follow_joint_trajectory" --> JTC
  TEL["Viewer sliders"] -- "arm_joint_command" --> FWD
  NAV["nav2 → … → cmd_vel"] --> DD
  JTC --> CI
  FWD --> CI
  DD --> CI
```

With `StateInterface` and `CommandInterface`, **the hardware and the controllers share the same object** through a `shared_ptr`. Values are `std::atomic<double>`, so the hardware loop and the controllers can read and write from different threads safely. Names follow the `<joint>/<kind>` convention (`position`, `velocity`, `effort`).

## Control — hardware adapter

```cpp
class Control {
  virtual bool on_init(const ControlInfo& info);   // info = {name, type, group}
  virtual bool on_activate();
  virtual bool on_deactivate();
  virtual std::vector<std::shared_ptr<StateInterface>>   export_state_interfaces() = 0;
  virtual std::vector<std::shared_ptr<CommandInterface>> export_command_interfaces() = 0;
  virtual bool read(double time, double period) = 0;    // device → state
  virtual bool write(double time, double period) = 0;   // command → device
};
```

```mermaid
stateDiagram-v2
  [*] --> Created
  Created --> Initialized: on_init(ControlInfo)
  Initialized --> Active: on_activate()
  Active --> Active: read() → (controller update) → write()
  Active --> Inactive: on_deactivate()
  Inactive --> [*]
```

The SRF engine ships no default `Control` implementation. The project provides one (e.g. an OpenCR board, a simulator), and starting/stopping the physical connection is handled separately by `srf_engine::hardware::Hardware`.

## Two execution modes

```mermaid
flowchart TB
  subgraph A["① ControllerManagerNode owns the hardware"]
    direction LR
    A1["created from ControlRegistry<br/>via hardware.plugin"] --> A2["on_init · on_activate<br/>one read"]
    A2 --> A3["timer 1/update_rate:<br/>read → update active controllers → write"]
  end
  subgraph B["② ControlManager runs the hardware (real-robot app)"]
    direction LR
    B1["ControlManager.add(control, name,<br/>read_period, write_period)"] --> B2["set_control_hook(<br/>cm.update(time, period), period)"]
    B2 --> B3["dedicated thread (steady clock):<br/>due reads → hook → due writes"]
    B4["ControllerManagerNode(…, Control&)<br/>no timer, only update(time, period)"] -.-> B2
  end
```

| | ① Owned mode | ② External mode |
|---|---|---|
| Constructor | `ControllerManagerNode(ctx, name, params, ControlRegistry, controllers)` | `ControllerManagerNode(ctx, name, params, Control&, controllers)` |
| Hardware lifecycle | ControllerManagerNode calls `on_init` · `on_activate` · (on destruction) `on_deactivate` | ControlManager, in `start()` · `stop()` |
| read / write period | Shared, from a single `update_rate` | Per Control (`write_period=0` means no write) |
| Controller update | Same timer | ControlManager hook calls `update(time, period)` |
| `hardware.plugin` | **Required** (throws if empty) | Not used |

### ControlManager

Every `Context` owns one, already tied to its time source: `context.controls()` (and `context.sensors()` for `Sensor`s). A hardware driver node adds its `Control` there when it is created and removes it when it is destroyed, so an app only creates the driver nodes and calls `start()` once (see the driver repos, e.g. [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf)). You can still create your own `ControlManager` for tests.

| Function | Description |
|---|---|
| `add(control, name, read_period, write_period)` | Any time. If already running, calls `on_init` · `on_activate` right away. Returns `false` on a duplicate name, `read_period ≤ 0`, `write_period < 0` or a failed activation |
| `remove(name)` | Any time. If running, calls `on_deactivate` first. The owner of a `Control` removes it before destroying it |
| `set_control_hook(hook, period)` | Calls `hook(time, period)` every `period` (between read and write) |
| `start(run_loop = true)` | Calls `on_init({name, "control", "srf"})` · `on_activate` on every Control. Starts the thread if `run_loop` |
| `poll(time)` | Runs one iteration (for tests with `run_loop=false`). Returns the failure count |
| `stop()` | Stops the thread, calls `on_deactivate` in reverse order |
| `read_failures()` · `write_failures()` · `hook_failures()` · `missed()` | Counts of `false` returns and exceptions; count of missed deadlines |

When a deadline is missed, it does not run the backlog in a burst; the next deadline is set to "now + period".

## ControllerManagerNode

### Controller lifecycle

```mermaid
stateDiagram-v2
  [*] --> Unconfigured: load_controller<br/>(registry.create + on_init)
  Unconfigured --> Inactive: configure_controller<br/>(on_configure)
  Inactive --> Active: switch_controller start<br/>(conflict check → on_activate)
  Active --> Inactive: switch_controller stop<br/>(on_deactivate)
  Inactive --> Finalized: node destroyed (on_cleanup)
  Active --> Finalized: node destroyed (on_deactivate → on_cleanup)
```

The constructor runs **load → configure** for each name in `controller_plugins`, then activates all controllers with `<name>.auto_activate` (default `true`) in one `switch_controller(start, {}, strict)`. If load or configure fails, the constructor throws.

### Command interface claims

```mermaid
flowchart LR
  S["start request: arm_command_controller"] --> Q{"Is any of its command_interface_names()<br/>used by another Active controller?"}
  Q -- yes --> N["activation fails (error log)"]
  Q -- no --> Y["on_activate → Active"]
```

JTC and the forward controller both use `joint1/position`, so they cannot be active at the same time. To switch, send **stop and start together in one request** (stop is processed first). Controllers that use no commands, like JSB, can always be activated.

### Update loop

Only Active controllers receive `update(time, period)`. `time` is the node clock `now()` (in external mode the `time` passed by the hook is ignored and `now()` is read again — so the same time base as `cmd_vel` reception times is used).

### Services

| Name | Request | Response |
|---|---|---|
| `<node>/list_controllers` | (none) | `name[]`, `type[]`, `state[]` (`unconfigured` · `inactive` · `active` · `finalized`) |
| `<node>/list_controller_types` | (none) | `types[]`, `base_classes[]` (all `controller_interface::ControllerInterface`) |
| `<node>/load_controller` | `name` | `ok`, `message` (`"loaded"` / `"load failed"`) |
| `<node>/configure_controller` | `name` | `ok`, `message` |
| `<node>/switch_controller` | `start_controllers[]`, `stop_controllers[]`, `strictness` (0 = best effort, 1 = strict), `start_asap`, `timeout` | `ok`, `message` (`"switched"` / `"switch failed"`) |

- strict (≠0): an unknown name or a failed activation returns **`false` immediately**. Stops and starts already processed are not rolled back.
- best effort (0): unknown stops are skipped, the rest continues even if a start fails, and `ok=false` if anything failed.
- `start_asap` and `timeout` are ignored.
- From C++ you can call `load_controller()`, `configure_controller()`, `switch_controller(start, stop, strictness=1)`, `state_of(name)` (`Finalized` if missing), `controller_names()`, `state_interfaces()` and `command_interfaces()` directly.

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `update_rate` | double | `50.0` | > 0 | Loop rate in owned mode (Hz); controller `period` = 1/value |
| `hardware.plugin` (ro) | string | `""` | Required in owned mode | Name registered in `ControlRegistry` |
| `hardware.name` (ro) | string | `"controller_manager_hardware"` | | `ControlInfo.name` |
| `controller_plugins` (ro) | string[] | `[]` | | List of controller **names** to load at startup |
| `<name>.type` (ro) | string | (required) | Must be in the registry | Type string from the table below |
| `<name>.auto_activate` (ro) | bool | `true` | | Whether to activate at startup |
| `<name>.*` | | | | Per-controller parameters (see their docs) |

### Built-in controllers (`builtin_controllers()`)

| `<name>.type` | Class | Claimed commands |
|---|---|---|
| `joint_state_broadcaster/JointStateBroadcaster` | `JointStateBroadcaster` | none |
| `joint_trajectory_controller/JointTrajectoryController` | `JointTrajectoryController` | `<joint>/position` for each joint |
| `forward_command_controller/ForwardCommandController` | `ForwardCommandController` | `<joint>/position` for each joint |
| `diff_drive_controller/DiffDriveController` | `DiffDriveController` | `<left>/velocity`, `<right>/velocity` |

### Controller parameters

All names are prefixed with the controller name (`<name>.`). (ro) = read-only after start.

**DiffDriveController**

| Name | Default | Description |
|---|---|---|
| `left_wheel`, `right_wheel` (ro) | `wheel_left_joint`, `wheel_right_joint` | Wheel joints (`position` state, `velocity` command) |
| `cmd_vel_topic` (ro) | `cmd_vel` | Velocity command |
| `odom_topic`, `odom_frame`, `base_frame` | `odom`, `odom`, `base_footprint` | Published odometry |
| `wheel_separation`, `wheel_radius` | `0.288`, `0.033` (m, > 0) | Geometry |
| `command_timeout` | `0.5` (s, > 0) | Older commands are treated as zero velocity |
| `jump_threshold` | `1.0` (rad, > 0) | A larger wheel position change in one cycle is not integrated |
| `odom_publish_rate` | `20.0` (Hz, > 0) | |
| `publish_tf` | `false` | Also publish `odom` → base TF |
| `pose_covariance_diagonal`, `twist_covariance_diagonal` | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 6 non-negative values |

**JointTrajectoryController**

| Name | Default | Description |
|---|---|---|
| `joints` (ro) | `[]` (required) | Controlled joints |
| `action_name` (ro) | `follow_joint_trajectory` | Without a `/`, prefixed with `<name>/` |
| `state_topic` | `<name>/state` | Desired / actual / error, about 10 Hz |
| `command_topic` (ro) | `""` | If set, commands are published there as `JointState` (`QOS_COMMAND`) and no command interface is claimed, e.g. to feed a ForwardCommandController |
| `goal_time_tolerance` | `0.5` (s, ≥ 0) | Extra time after the trajectory before it counts as finished |

**ForwardCommandController**

| Name | Default | Description |
|---|---|---|
| `joints` (ro) | `[]` (required) | Commanded joints |
| `command_topic` (ro) | `arm_joint_command` | `JointState`; matched by `name`, or by order when `name` is empty |

A message updates only the joints it contains; the others keep their last command. A joint that has had no command since activation is not written (a 4-joint arm command does not move the gripper to 0).

## Usage examples

### ① Owned mode (tests · simulator)

```cpp
#include "srf_engine/control/controller_manager_node.hpp"

srf_engine::control::ControlRegistry hardware;
hardware.add("my_robot/ArmSystem", [] { return std::make_unique<ArmSystem>(); });

srf_engine::control::ControllerManagerNode manager(
    context, "controller_manager",
    {{"update_rate", 50.0},
     {"hardware.plugin", std::string("my_robot/ArmSystem")},
     {"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller",
                                                     "arm_command_controller"}},
     {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
     {"joint_trajectory_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
     {"joint_trajectory_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
     {"arm_command_controller.type", std::string("forward_command_controller/ForwardCommandController")},
     {"arm_command_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
     {"arm_command_controller.auto_activate", false}},
    hardware);

// Switch to manual control
(void)manager.switch_controller({"arm_command_controller"}, {"joint_trajectory_controller"});
```

### ② External mode (real-robot app, same approach as the `recycling-ws` engine (srf-examples))

```cpp
#include "srf_engine/control/control_manager.hpp"

auto cm = std::make_unique<srf_engine::control::ControllerManagerNode>(
    context, "controller_manager", controller_params, *opencr_control);   // Control&

// a driver node (e.g. opencr_srf::OpenCrNode) has already added opencr_control to context.controls()
context.controls().set_control_hook([&](double t, double p) { cm->update(t, p); }, /*period*/ 0.01);
(void)context.controls().start();
```

### Writing your own Control

```cpp
class ArmSystem final : public srf_engine::control::Control {
 public:
  ArmSystem() {
    for (const char* j : {"joint1", "joint2", "joint3", "joint4"}) {
      state_.push_back(std::make_shared<srf_engine::control::StateInterface>(std::string(j) + "/position"));
      command_.push_back(std::make_shared<srf_engine::control::CommandInterface>(std::string(j) + "/position"));
    }
  }
  std::vector<std::shared_ptr<srf_engine::control::StateInterface>> export_state_interfaces() override { return state_; }
  std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> export_command_interfaces() override { return command_; }
  bool read(double, double) override { /* read from the device into state_[i]->set(...) */ return true; }
  bool write(double, double) override { /* send command_[i]->get() to the device */ return true; }
 private:
  std::vector<std::shared_ptr<srf_engine::control::StateInterface>> state_;
  std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> command_;
};
```

### Writing your own Controller

Derive from `Controller` and implement `update()` · `type()` (and, if needed, `on_init` · `on_configure` · `on_activate` · `on_deactivate` · `on_cleanup`, `command_interface_names()`), then `add` it to the registry returned by `builtin_controllers()` and pass that as the constructor's last argument. In `on_init(ControllerContext&)`, use `context.node->declare_parameter(context.name + ".x", …)`, `context.state("j/position")` and `context.command("j/position")`.

## Similarities and differences with ROS 2 ros2_control

| | ros2_control | SRF |
|---|---|---|
| Hardware | `hardware_interface::SystemInterface` + URDF `<ros2_control>` tag | `Control` + `ControlRegistry` (owned) or pass `Control&` directly. No URDF tag |
| Interface values | Handles (loaned interfaces) | Shared `shared_ptr` + atomic |
| Controller type names | `joint_trajectory_controller/JointTrajectoryController` … | **Same** |
| Services | list / load / configure / switch / unload / list_hardware … | **4: list · load · configure · switch** |
| Claims | Interfaces are loaned to the active controller (others cannot access them) | Only name conflicts are checked at activation. Every controller can see every interface |
| Lifecycle | rclcpp_lifecycle (cleanup can return to unconfigured) | 4 states, cleanup only on destruction, no unload |
| Per-hardware rate | A single update_rate (recent versions have per-hardware rates) | Per-Control read/write periods via ControlManager |

## Caveats and limitations

- Claims are **a promise**. Controllers receive every interface through `ControllerContext`, so writing to an interface not listed in `command_interface_names()` cannot be prevented.
- To start a new controller through the `load_controller` service, its parameters such as `<name>.type` **must already be in the constructor's parameter map** (otherwise they are declared empty and loading fails).
- In external mode the ControllerManagerNode calls `export_*_interfaces()` in its constructor, so a `Control` must be able to export interfaces even before `on_init` (ControlManager's `start()` is called afterwards).
- In owned mode, update runs on a node timer (executor thread), so real-time behavior is not guaranteed. Use external mode on real hardware.

## Related docs

- [Node list](../nodes/README.md)
- [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README.md) — sends trajectories to JTC
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) — produces `cmd_vel`
- [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) (srf-localization) — standalone node that computes odometry from `joint_states` alone

## Source

- [`include/srf_engine/control/`](../../include/srf_engine/control/) — `control.hpp` · `controller.hpp` · `controller_manager.hpp` · `control_manager.hpp` · controller headers
- [`src/control/`](../../src/control/) — implementation; `builtin_controllers()` is in `controller_manager.cpp`
- [`tests/test_control.cpp`](../../tests/test_control.cpp) — `control_manager_jsb_jtc_and_switch`
