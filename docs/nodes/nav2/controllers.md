# Local controller plugins — RPP, DWB, MPPI, Rotation Shim

> **Summary**: The four "current pose, velocity, path, local costmap → (linear velocity, angular velocity)" calculators that controller_server calls every cycle, and how to write your own.

## Which one to use

| Plugin name (`<id>.plugin`) | Method | Use when |
|---|---|---|
| `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` | Draws an arc toward a point ahead on the path (the carrot) | **Default.** A differential-drive robot just needs to follow the planned path smoothly. Lightweight and predictable |
| `dwb_core::DWBLocalPlanner` | Samples feasible (v, w) on a grid, rolls each out, and picks the lowest score | You need a reaction that **steers around obstacles** even if it strays a bit from the path |
| `nav2_mppi_controller::MPPIController` | Rolls out many noisy control sequences and takes a weighted average | You need **smooth, look-ahead** motion in tight spaces or around dynamic obstacles (compute-heavy) |
| `nav2_rotation_shim_controller::RotationShimController` | Rotates in place first if the heading difference is large, otherwise hands off to another controller | When the path's starting direction differs a lot from the robot's, **to avoid swinging a big, odd circle** (placed in front of RPP/DWB) |

```mermaid
flowchart TD
  Q1{"Just follow the path as is?"} -- yes --> RPP["RPP"]
  Q1 -- "no, must avoid obstacles" --> Q2{"Compute budget to spare?"}
  Q2 -- yes --> MPPI["MPPI"]
  Q2 -- no --> DWB["DWB"]
  RPP & DWB & MPPI --> Q3{"Need to rotate in place<br/>first when starting?"}
  Q3 -- yes --> SHIM["Rotation Shim<br/>primary_controller = the one chosen above"]
```

All plugin parameters are declared on the controller_server node as **`<id>.<name>`** (e.g. `FollowPath.desired_linear_vel`).

## Common contract

```cpp
class NavControllerPlugin {
  virtual void configure(Node& node, const std::string& name);   // declare parameters
  virtual Velocity compute_velocity_commands(const Pose2& pose, const Velocity& velocity,
                                             const std::vector<Pose2>& path,
                                             const Costmap& costmap, double dt) = 0;
  const std::vector<Pose2>& local_plan() const;   // published on the local_plan topic
  virtual std::string type() const = 0;
};
```

- `pose` and `path` are in the **local costmap frame** (usually `odom`), `velocity` is the velocity from the `odom` topic, and `dt` = `1/controller_frequency`.
- If it cannot move, it throws `ControllerError(FollowPathResult::NO_VALID_CONTROL, "…")` → that goal fails.
- [controller_server](controller_server.md) handles the arrival check, final rotation, speed limit, and progress checking, so the plugin only has to compute "the velocity right now".

## Regulated Pure Pursuit (RPP)

```mermaid
flowchart TD
  A["find the closest point on the path"] --> B{"distance to end < goal_dist_tol?"}
  B -- yes --> B1["v=0, rotate to goal yaw"]
  B -- no --> C["first point at least lookahead away = carrot<br/>(with use_velocity_scaled_lookahead_dist,<br/>|v|·lookahead_time clamped to min~max)"]
  C --> D{"carrot heading angle > rotate_to_heading_min_angle?<br/>(use_rotate_to_heading)"}
  D -- yes --> D1["v=0, rotate in place<br/>(limited by angular accel and stoppable speed)"]
  D -- no --> E["curvature κ = 2y / L²"]
  E --> F["sharp-turn slowdown: if radius < min_radius<br/>v ∝ radius (at least min_speed)"]
  F --> G["approach slowdown: if remaining path length < approach_dist<br/>v ∝ remaining length (at least min_approach)"]
  G --> H["w = v·κ"]
  H --> I{"use_collision_detection:<br/>does the predicted arc touch a cell ≥ 253?"}
  I -- yes --> X["NO_VALID_CONTROL"]
  I -- no --> OUT["(v, w)"]
```

| Parameter (after `<id>.`) | Type | Default | Description |
|---|---|---|---|
| `desired_linear_vel` | double | `0.22` | Target linear velocity (m/s) |
| `lookahead_dist` | double | `0.6` | Fixed lookahead (m) |
| `min_lookahead_dist` · `max_lookahead_dist` | double | `0.3` · `0.9` | Range of the velocity-scaled lookahead |
| `lookahead_time` | double | `1.5` | Velocity-scaled lookahead = \|v\|·this value |
| `use_velocity_scaled_lookahead_dist` | bool | `false` | Use velocity-scaled lookahead |
| `use_rotate_to_heading` | bool | `true` | Rotate in place when the carrot heading difference is large |
| `rotate_to_heading_angular_vel` | double | `1.8` | Max angular velocity for in-place rotation (rad/s) |
| `rotate_to_heading_min_angle` | double | `0.785` | Rotate in place above this angle (rad) |
| `max_angular_accel` | double | `3.2` | Angular acceleration limit for in-place rotation (rad/s²) |
| `use_regulated_linear_velocity_scaling` | bool | `true` | Sharp-turn slowdown |
| `regulated_linear_scaling_min_radius` | double | `0.9` | Slow down below this radius (m) |
| `regulated_linear_scaling_min_speed` | double | `0.05` | Minimum speed in sharp turns |
| `approach_velocity_scaling_dist` | double | `0.6` | Distance at which the approach slowdown starts (m, path length) |
| `min_approach_linear_velocity` | double | `0.05` | Minimum approach speed |
| `use_collision_detection` | bool | `true` | Collision check along the predicted arc |
| `max_allowed_time_to_collision_up_to_carrot` | double | `1.0` | Time horizon for the collision check (s) |
| `goal_dist_tol` | double | `0.2` | Only rotate when the end point is closer than this |

All numeric parameters must be > 0.

## DWB (Dynamic Window)

1. If the end point is within `xy_goal_tolerance`, it only rotates toward the goal yaw.
2. Prunes the path to within `prune_distance` around the robot (the local path) and uses its end as the local goal.
3. **Sampling**: takes `vx_samples × vtheta_samples` (v, w) pairs from the range reachable within one cycle from the current velocity (acceleration and deceleration limits), clamped to the maximum velocity.
4. Rolls out each (v, w) for `sim_time` at 0.1 s steps. If any point lands on a cell ≥ 253, the sample is discarded.
5. Score (lower is better) = `BaseObstacle.scale`·accumulated cost + `PathDist.scale`·(end point ↔ local path distance) + `GoalDist.scale`·(end point ↔ local goal distance) + `PathAlign.scale`·(point `forward_point_distance` ahead of the end ↔ path distance) + `GoalAlign.scale`·(that point ↔ local goal distance). Distances are in cells. Near the end point (within `forward_point_distance`) the Align terms are dropped.
6. If everything is blocked, `NO_VALID_CONTROL`.

| Parameter (after `<id>.`) | Type | Default | Validation |
|---|---|---|---|
| `min_vel_x` · `max_vel_x` | double | `0.0` · `0.22` | ≥0 · >0 |
| `max_vel_theta` | double | `1.0` | > 0 |
| `acc_lim_x` · `acc_lim_theta` | double | `2.5` · `3.2` | > 0 |
| `decel_lim_x` · `decel_lim_theta` | double | `-2.5` · `-3.2` | < 0 |
| `vx_samples` · `vtheta_samples` | int | `6` · `15` | > 0 |
| `sim_time` | double | `1.7` | > 0 |
| `prune_distance` | double | `1.0` | > 0 |
| `xy_goal_tolerance` | double | `0.2` | > 0 |
| `BaseObstacle.scale` | double | `0.02` | ≥ 0 |
| `PathDist.scale` · `GoalDist.scale` | double | `32.0` · `24.0` | ≥ 0 |
| `PathAlign.scale` · `GoalAlign.scale` | double | `32.0` · `24.0` | ≥ 0 |
| `PathAlign.forward_point_distance` · `GoalAlign.forward_point_distance` | double | `0.325` · `0.325` | ≥ 0 |
| `RotateToGoal.scale` | double | `32.0` | ≥ 0 — **declared but unused** |

## MPPI

```mermaid
flowchart LR
  A["previous control sequence<br/>(time_steps long)"] --> B["batch_size candidates<br/>#0 = unchanged<br/>others = one noise sample (dv, dw) per candidate,<br/>added to the whole sequence and clamped to limits"]
  B --> C["roll out each candidate at model_dt steps"]
  C --> D["sum of critic costs<br/>(1,000,000 if it touches a cell ≥ 253)"]
  D --> E["weight = exp(−(cost−min)/temperature)"]
  E --> F["weighted-average sequence → smoothing_window moving average"]
  F --> G["output the first command · shift the sequence by one"]
```

Critics (each weighted by `<id>.<Critic>.cost_weight`):

| Critic | When | Penalizes |
|---|---|---|
| `CostCritic` | always | Average cost of cells the trajectory passes through |
| `GoalCritic` | distance to goal < `GoalCritic.threshold_to_consider` | Average trajectory point ↔ goal distance |
| `GoalAngleCritic` | distance to goal < `GoalAngleCritic.threshold_to_consider` | Trajectory yaw ↔ goal yaw difference |
| `PathAlignCritic` | distance to goal ≥ the GoalAngle threshold | Trajectory points (every 3rd) ↔ path distance |
| `PathFollowCritic` | distance to goal ≥ `PathFollowCritic.threshold_to_consider` | Trajectory end ↔ the point `offset_from_furthest` ahead on the path |
| `PathAngleCritic` | when the direction to the point ahead is off by more than `max_angle_to_furthest` | How much the trajectory points fail to face the point ahead |
| `PreferForwardCritic` | always | Reverse distance |

| Parameter (after `<id>.`) | Type | Default | Validation |
|---|---|---|---|
| `batch_size` | int | `80` | > 0 |
| `time_steps` | int | `20` | > 0 |
| `model_dt` | double | `0.1` | > 0 |
| `vx_std` · `wz_std` | double | `0.2` · `0.2` | ≥ 0 |
| `vx_max` · `vx_min` | double | `0.22` · `-0.1` | >0 · ≤0 |
| `wz_max` | double | `1.5` | > 0 |
| `temperature` | double | `0.3` | > 0 |
| `smoothing_window` | int | `7` | ≥ 1 |
| `seed` | int | `0` | Random seed (for reproducibility) |
| `CostCritic.cost_weight` | double | `3.81` | ≥ 0 |
| `GoalCritic.cost_weight` · `.threshold_to_consider` | double | `5.0` · `1.0` | |
| `GoalAngleCritic.cost_weight` · `.threshold_to_consider` | double | `3.0` · `0.2` | |
| `PathAlignCritic.cost_weight` | double | `14.0` | |
| `PathFollowCritic.cost_weight` · `.threshold_to_consider` · `.offset_from_furthest` | double · double · int | `5.0` · `1.0` · `6` | |
| `PathAngleCritic.cost_weight` · `.offset_from_furthest` · `.max_angle_to_furthest` | double · int · double | `2.0` · `4` · `0.785` | |
| `PreferForwardCritic.cost_weight` | double | `5.0` | |

## Rotation Shim

```mermaid
stateDiagram-v2
  [*] --> Delegate
  Delegate --> Rotating: |heading diff| > angular_dist_threshold
  Rotating --> Rotating: |heading diff| > angular_disengage_threshold
  Rotating --> Delegate: |heading diff| ≤ angular_disengage_threshold
  Delegate: hand off to primary_controller
  Rotating: v = 0, rotate in place
```

- **Heading difference**: picks the first point at least `forward_sampling_distance` from the path's **first point**, and takes the difference between the robot yaw and either the angle from the robot to that point (default) or that point's yaw (`use_path_orientations=true`).
- Entry and exit thresholds differ (hysteresis), so it doesn't chatter at the boundary.
- Rotation targets `rotate_to_heading_angular_vel`, clamped by the angular acceleration `max_angular_accel` and by "the speed at which it can still stop at that angle". The current angular velocity is the `odom` value with `closed_loop=true`, otherwise the last value it published.
- If the cost of the robot's cell is at least `max_cost_threshold` before rotating, `NO_VALID_CONTROL`.
- The primary is created from the same registry via `primary_controller.plugin` and receives its parameters as **`<id>.primary_controller.*`**.

| Parameter (after `<id>.`) | Type | Default | Validation |
|---|---|---|---|
| `angular_dist_threshold` | double | `0.785` | 0 < x ≤ π |
| `angular_disengage_threshold` | double | `0.3925` | 0 < x ≤ π |
| `forward_sampling_distance` | double | `0.5` | > 0 |
| `rotate_to_heading_angular_vel` | double | `1.8` | > 0 |
| `max_angular_accel` | double | `3.2` | > 0 |
| `max_cost_threshold` | double | `254` | 0~255 |
| `simulate_ahead_time` | double | `1.0` | > 0 |
| `use_path_orientations` | bool | `false` | |
| `closed_loop` | bool | `true` | |
| `primary_controller.plugin` | string | `"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"` | Must be in the registry |

## Example

```cpp
// Rotation Shim in front, with DWB as the primary
std::map<std::string, srf::ParamValue> params{
    {"controller_plugins", std::vector<std::string>{"FollowPath"}},
    {"FollowPath.plugin", std::string("nav2_rotation_shim_controller::RotationShimController")},
    {"FollowPath.angular_dist_threshold", 0.6},
    {"FollowPath.primary_controller.plugin", std::string("dwb_core::DWBLocalPlanner")},
    {"FollowPath.primary_controller.max_vel_x", 0.25}};
srf::nodes::nav2::ControllerServer controller(context, *local, "controller_server", params);
```

Testing a plugin alone, without the server (the same approach as the test `nav2_controller_plugins_choose_motion`):

```cpp
srf::Node host(context, "plugin_host");
srf::nodes::nav2::RegulatedPurePursuitController rpp;
rpp.configure(host, "FollowPath");
auto cmd = rpp.compute_velocity_commands(pose, srf::nodes::nav2::Velocity{}, path, costmap, 0.05);
```

## Writing your own

```cpp
class MyController final : public srf::nodes::nav2::NavControllerPlugin {
 public:
  void configure(srf::Node& node, const std::string& name) override {
    NavControllerPlugin::configure(node, name);                 // fills node_, name_
    speed_ = node.declare_parameter<double>(name + ".speed", 0.2);
  }
  srf::nodes::nav2::Velocity compute_velocity_commands(
      const srf::nodes::nav2::Pose2& pose, const srf::nodes::nav2::Velocity& velocity,
      const std::vector<srf::nodes::nav2::Pose2>& path, const srf::nodes::nav2::Costmap& costmap,
      double dt) override {
    local_plan_ = srf::nodes::nav2::simulate(pose, speed_.value(), 0.0, 1.0, 0.1);  // for the viewer
    return {speed_.value(), 0.0};
  }
  std::string type() const override { return "my_pkg::MyController"; }
 private:
  srf::Parameter<double> speed_;
};

auto registry = srf::nodes::nav2::builtin_controllers();
registry.add("my_pkg::MyController", [] { return std::make_unique<MyController>(); });
// ControllerServer(context, local, name, params, registry)
```

`controller.hpp` provides the helpers `closest_index`, `to_robot`, `blocked`, `distance_to_path`, `simulate`, and `wrap_angle`.

## Compared with ROS 2 Nav2

- **Same**: plugin name strings, main parameter names and defaults (based on TurtleBot3 values), and the contract of receiving the parent node in `configure(parent, name)`.
- **Different**:
  - All are **simplified reimplementations**. For example: RPP has no cost-based slowdown (`use_cost_regulated_linear_velocity_scaling`); DWB critics are a fixed set of six (not a plugin list); MPPI adds one noise sample per candidate to the whole sequence (not per time step), and its motion model is differential drive only.
  - Collision checking uses the **robot's center point** against the inflated costmap (≥ 253), not a footprint.
  - Rotation Shim's collision check during rotation looks only at **the single cell the robot occupies**.

## Caveats and limitations

- RPP's and DWB's "only rotate near the end point" branches are preempted by controller_server's `xy_goal_tolerance` (default 0.25), so if the plugin values (`goal_dist_tol`, `xy_goal_tolerance`, default 0.2) are smaller than the server's, they are effectively never used.
- Rotation Shim measures the heading difference **relative to the path's first point**. bt_navigator sends a new path from the robot's position every `replanning_period`, so this is usually fine, but given a long path without replanning, heading decisions can go wrong mid-drive.
- MPPI ignores the `dt` argument and rolls out with `model_dt`.

## Related docs

- [nav2 overview](README.md) · [controller_server](controller_server.md) · [costmap](costmap.md)
- [Node list](../README.md)

## Source locations

- [`include/srf/nodes/nav2/controllers/`](../../../include/srf/nodes/nav2/controllers/) — `controller.hpp` (base, registry, helpers) and each plugin header
- [`src/nodes/nav2/controllers/`](../../../src/nodes/nav2/controllers/) — implementations, `controller_plugins.cpp` (default registry)
- [`tests/test_nav2.cpp`](../../../tests/test_nav2.cpp) — standalone plugin tests
