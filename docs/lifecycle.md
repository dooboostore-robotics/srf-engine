# Lifecycle

[한국어](lifecycle_KO.md) · [Guide](README.md)

`LifecycleNode` is `rclcpp_lifecycle::LifecycleNode`: same states, numbers, transitions and services. A plain `Node` has no state and is unchanged.

```mermaid
stateDiagram-v2
    [*] --> unconfigured
    unconfigured --> inactive: configure
    inactive --> active: activate
    active --> inactive: deactivate
    inactive --> unconfigured: cleanup
    unconfigured --> finalized: shutdown
    inactive --> finalized: shutdown
    active --> finalized: shutdown
```

```cpp
class LidarNode : public srf_engine::LifecycleNode {
 public:
  explicit LidarNode(srf_engine::Context& context) : LifecycleNode(context, "lidar") {
    create_wall_timer(0.1, [this] { follow_device(device_.connected(), device_.error()); });
    autostart();              // last line of the constructor
  }
  ~LidarNode() override { shutdown(); }   // first line of the destructor

 protected:
  CallbackReturn on_configure(const State&) override { device_.search(); return CallbackReturn::SUCCESS; }
  CallbackReturn on_activate(const State&) override {
    if (device_.connected()) return CallbackReturn::SUCCESS;
    set_reason("looking for the lidar");
    return CallbackReturn::FAILURE;       // stays inactive; follow_device activates it later
  }
  CallbackReturn on_cleanup(const State&) override { device_.close(); return CallbackReturn::SUCCESS; }
};
```

The two marked lines are needed because C++ does not call a derived class's `on_*` from the base constructor or destructor. Only the class that is finally constructed calls `autostart()`.

**Inactive means "does not publish".** Subscriptions, timers and services keep running; stop costly timers in `on_deactivate` yourself.

- Topic switches (`enable_<topic>`) keep their value; a topic goes out when it is switched on *and* the node is active.
- `rosout`, `diagnostics`, `parameter_events` and `transition_event` always go out.
- If the last velocity (`Twist`) was not zero, one zero goes out on leaving active.
- Latched messages published while inactive go out on activation (in ROS 2 they are lost).
- An `ActionServer` made with the node rejects new goals. Goals already running are yours to cancel in `on_deactivate`.
- Only what goes through the node is stopped. A sensor that publishes through `context().topics()` must pass the node's name.

**Results.** `FAILURE` goes back to the state before (a failed shutdown still finalizes, and `on_cleanup` is called in any case). `ERROR`, or an exception, calls `on_error`: `SUCCESS` there leads to unconfigured, anything else (the default) to finalized. No other callback follows `on_error`, so a node that holds something (motors, a connection) lets it go there.

**Start.** `autostart()` configures and activates if the parameter `autostart_node` is true. The name is nav2's; the default here is **true**, so Apps need no manager.

**Devices.** `follow_device(present, reason)` deactivates the node when its device goes and activates it when the device is back; what fails is tried again after 1 s. If a person deactivated the node, it stays inactive until a person activates it. A device that must not come on by itself, such as motors, is only told when it goes (`present = false`).

**Threads.** A transition runs on the caller's thread, one at a time. Inside `on_*` you cannot start another; it is refused and logged.

**This is not the emergency stop.** Deactivating a node sends one zero and then nothing. Safety stays with the E-STOP and the command timeouts below it.

## Interfaces of a node

| Name | Type |
|---|---|
| `<node>/change_state` | `lifecycle_msgs/srv/ChangeState` (id, or id 0 and a label such as `shutdown`) |
| `<node>/get_state` | `lifecycle_msgs/srv/GetState` |
| `<node>/get_available_states` | `lifecycle_msgs/srv/GetAvailableStates` |
| `<node>/get_available_transitions`, `<node>/get_transition_graph` | `lifecycle_msgs/srv/GetAvailableTransitions` |
| `<node>/transition_event` | `lifecycle_msgs/TransitionEvent`, two per transition. Differs from ROS 2: latched, and has a `reason` |

From C++, `srf_engine::LifecycleServiceClient` (`nav2_util::LifecycleServiceClient`) changes the state of another node, also in another App, and gives the reason when it did not:

```cpp
srf_engine::LifecycleServiceClient lidar(context, "lidar");
if (const auto why = lidar.activate(); !why.empty()) logger.warn("%s", why.c_str());
lidar.deactivate_everywhere();   // in every App that has this node. Pressed while it is being activated, off wins
```

The node's status in `diagnostics` starts with the state and reason: WARN while the device is missing, ERROR after an error.
