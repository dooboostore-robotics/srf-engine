# planners — arm trajectory planners (Cartesian, JointSpace)

> **Summary**: A MoveGroup plugin that connects start joints to goal joints by a **straight tool-tip line (Cartesian)** or **joint-space interpolation**, and builds a trajectory timed with a trapezoidal velocity profile.

## When to use

| Registered name (`planner.plugin`) | Class | Use when |
|---|---|---|
| `srf_moveit/CartesianPlanner` | `CartesianPlanner` | **Default.** With `cartesian=true` in the goal, for when the tool tip must move straight (grasp approach, lifting). With `cartesian=false`, joint space |
| `srf_moveit/JointSpacePlanner` | `JointSpacePlanner` | **Always joint space**, regardless of the goal (fastest and most reliable; the tool tip path is curved) |

## Flow diagram

```mermaid
flowchart TD
  R["PlanningRequest<br/>start, goal, cartesian, velocity/accel limits, sample_time"] --> C{"cartesian?"}
  C -- no --> J["Joint-space plan"]
  C -- yes --> K["Cartesian plan<br/>TCP along a straight line, pitch linear too<br/>IK every sample_time (fast, previous solution as seed)"]
  K -- "IK failure · too long (>4000 points)<br/>· still over limits after 6 reductions" --> J2["Fall back to joint space<br/>fallback = true"]
  K -- "joint velocity/accel limit exceeded" --> SL["Reduce TCP velocity/accel and retry (up to 6 times)"]
  SL --> K
  K --> OK["Trajectory (cartesian=true)"]
  J --> OK2["Trajectory (cartesian=false)"]
  J2 --> OK3["Trajectory (fallback=true, note=reason)"]
```

## How it works

- **Joint space**: computes a trapezoidal (accelerate → cruise → decelerate) timing from the change of the joint that moves the most, and interpolates all joints at the same ratio (they start and arrive together). Points come out at `sample_time` intervals, and the last point is exactly the goal. If the resulting max joint velocity exceeds 1.08× the limit, planning fails.
- **Cartesian**: gets two TCP points and two pitch values from FK of the start and goal joints, times "distance + 0.15 × pitch change" with a trapezoid, and runs IK at each point. If joint velocity exceeds 1.05× the limit or acceleration exceeds 1.25×, it lowers TCP velocity and acceleration and resamples.
- A `Trajectory` holds the points (4 joints + time), the TCP path (for the viewer's `moveit_path`), the length, and `cartesian`, `fallback`, and `note`. On fallback, MoveGroup appends "Cartesian 실패 → joint-space 대체" ("Cartesian failed → joint-space fallback") to the status text.

## Interface (plugin contract)

```cpp
struct PlanningRequest {
  std::array<double,4> start{}, goal{};
  bool cartesian = true;
  double max_joint_speed = 0.35, max_joint_accel = 1.0, sample_time = 0.05;
  double cartesian_speed = 0.08, cartesian_accel = 0.25;
};
struct PlanningResult { bool success = false; manipulation::Trajectory trajectory; std::string error; };

class MoveItPlannerPlugin {
  virtual bool initialize(Node& node, const std::string& name, const manipulation::ArmChain& chain,
                          const manipulation::PlanOptions& options);
  virtual PlanningResult plan(const PlanningRequest& request) = 0;
  virtual std::string type() const = 0;
 protected:
  PlanningResult run(const PlanningRequest& request, bool cartesian) const;  // default implementation (algorithm above)
};
```

The request's limits are filled from MoveGroup parameters (`max_joint_speed`, `max_joint_accel`, `sample_time`, `cartesian_speed`, `cartesian_accel`) on every call ([move_group.md](move_group.md#parameters)). The plugin has no parameters or topics of its own. The rest of `PlanOptions`, such as the TCP straight-line sample spacing, use code defaults.

## Example

```cpp
// Always joint space
srf::moveit::MoveGroup mg(context, "move_group",
                          {{"planner.plugin", std::string("srf_moveit/JointSpacePlanner")}});

// Writing your own: wrap the default run() to slow things down
class SlowPlanner final : public srf::moveit::MoveItPlannerPlugin {
 public:
  srf::moveit::PlanningResult plan(const srf::moveit::PlanningRequest& request) override {
    auto slow = request;
    slow.max_joint_speed *= 0.5;
    return run(slow, request.cartesian);
  }
  std::string type() const override { return "my_pkg/SlowPlanner"; }
};
auto planners = srf::moveit::builtin_planners();
planners.add("my_pkg/SlowPlanner", [] { return std::make_unique<SlowPlanner>(); });
// MoveGroup(context, name, params, builtin_kinematics(), planners)
```

## Compared with ROS 2 MoveIt

- **Same**: planners split out into a plugin like `PlannerManager`, the concept of a Cartesian path request (`computeCartesianPath`), and a time-parameterized `JointTrajectory` result.
- **Different**: no sampling-based planning (OMPL) or optimization (CHOMP); only interpolation planning that **ignores obstacles and self-collision**. On Cartesian failure it automatically switches to joint space (MoveIt returns the failure).

## Caveats and limitations

- On a joint-space path the tool tip moves along a curve and **can hit objects or the floor**. There is no collision checking, so have a higher-level node choose waypoints.
- `success` is true even when a `fallback` occurs. If you need a straight line, check the result's `trajectory.fallback` or the status text (the `move_action` result does not carry this flag).

## Related docs

- [moveit overview](README.md) · [move_group](move_group.md) · [kinematics](kinematics.md) · [controllers](controllers.md)
- [Node list](../README.md)

## Source locations

- [`include/srf/nodes/moveit/planners/`](../../../include/srf/nodes/moveit/planners/) · [`src/nodes/moveit/planners/`](../../../src/nodes/moveit/planners/)
- [`src/manipulation/arm_chain.cpp`](../../../src/manipulation/arm_chain.cpp) — `plan_trajectory`, `plan_joint`, `plan_cartesian`
