# kinematics — kinematics plugin (ArmChainKinematics)

> **Summary**: A MoveGroup plugin that uses a 4-joint arm chain extracted from the URDF to compute "joint angles → tool tip position (FK)" and "tool tip position + pitch-down angle → joint angles (IK)".

## When to use

- When MoveGroup converts a `target_pose` goal into a joint target (automatic).
- For a different arm structure or an analytic IK, **replace this plugin with your own**.

## Flow diagram

```mermaid
flowchart TD
  Q["KinematicsQuery<br/>target (x,y,z) · pitch_down · seed · fast"] --> S["Multiple start points<br/>seed, seed + direction estimate, 7 canonical poses"]
  S --> L["Up to 260 iterations per start point<br/>numerical Jacobian (perturb each joint by 1e-6)<br/>damped least squares Δq = (JᵀJ + λ²I)⁻¹ Jᵀe, λ=0.02<br/>max 0.35 rad per step, halved until cost decreases"]
  L --> C{"position error < 0.3 mm<br/>and pitch error < 3e-3 rad?"}
  C -- yes --> R["Best solution within joint limits"]
  C -- no --> L
  R --> OUT["KinematicsResult<br/>success · solution · error"]
```

## How it works

- **Chain**: MoveGroup receives `robot_description`, collects the joints between `base_link` and `tip_link` with `ArmChain::from_urdf(robot, base_link, tip_link, joint_names)`, and uses the 4 joints in `joint_names` as the actuated joints. Joint limits are overridden by MoveGroup's `lower_limits`/`upper_limits`.
- **4 target DOF**: 3 for tool tip position + **pitch_down** (the angle at which the approach axis +x points down; 0 = horizontal, + = down). On a 4-axis arm, yaw is determined by position. Pitch is clamped to ±1.5 rad.
- **IK**: as shown above, solves with damped least squares (Levenberg–Marquardt family) from several start points, clamping to joint limits on each iteration. With `fast=true`, it returns as soon as a solution near the seed is found (for the planner's straight-line path samples and drag previews).
- **FK**: `get_position_fk(joints)` returns the chain's TCP position (`ArmChain::tcp`).

## Interface (plugin contract)

```cpp
struct KinematicsQuery  { msgs::Vector3 target; double pitch_down = 0.0; std::array<double,4> seed{}; bool fast = false; };
struct KinematicsResult { bool success = false; std::array<double,4> solution{}; std::string error; };

class MoveItKinematicsPlugin {
  virtual bool initialize(Node& node, const std::string& name, const manipulation::ArmChain& chain);
  virtual KinematicsResult search_position_ik(const KinematicsQuery& query) const = 0;
  virtual msgs::Vector3 get_position_fk(const std::array<double,4>& joints) const = 0;
  virtual std::string type() const = 0;
};
```

| Registered name | Class | Parameters |
|---|---|---|
| `srf_moveit/ArmChainKinematics` | `ArmChainKinematics` | None (selected via MoveGroup's `kinematics.plugin`) |

There are no topics or services. The `name` passed to `initialize` is `"kinematics"` (declare any parameters as `kinematics.*`).

## Example

```cpp
class MyIk final : public srf::moveit::MoveItKinematicsPlugin {
 public:
  srf::moveit::KinematicsResult search_position_ik(const srf::moveit::KinematicsQuery& q) const override {
    srf::moveit::KinematicsResult r;
    // analytic IK using chain_ (const ArmChain*) …
    r.success = chain_->ik(q.target, q.pitch_down, q.seed, r.solution, r.error, q.fast);
    return r;
  }
  srf::msgs::Vector3 get_position_fk(const std::array<double, 4>& j) const override { return chain_->tcp(j); }
  std::string type() const override { return "my_pkg/MyIk"; }
};

auto kinematics = srf::moveit::builtin_kinematics();
kinematics.add("my_pkg/MyIk", [] { return std::make_unique<MyIk>(); });
srf::moveit::MoveGroup mg(context, "move_group", {{"kinematics.plugin", std::string("my_pkg/MyIk")}},
                          kinematics);
```

## Compared with ROS 2 MoveIt

- **Same**: IK/FK split out into a plugin as in `kinematics_base`, with the names `search_position_ik` / `get_position_fk`.
- **Different**: joint count fixed at 4 (`std::array<double,4>`); the target is position + pitch rather than a 6D pose; numerical IK rather than analytic or KDL; the chain is passed in from a topic rather than a `robot_description` parameter.

## Caveats and limitations

- Works only with 4-joint arms (`ArmChain::valid()` requires 4 joints).
- Because the IK is numerical, poses with multiple solutions can yield different solutions depending on the seed. MoveGroup passes the current joints as the seed so the nearest solution is chosen.

## Related docs

- [moveit overview](README.md) · [move_group](move_group.md) · [planners](planners.md)
- [Node list](../README.md)

## Source locations

- [`include/srf/nodes/moveit/kinematics/`](../../../include/srf/nodes/moveit/kinematics/) · [`src/nodes/moveit/kinematics/`](../../../src/nodes/moveit/kinematics/)
- [`src/manipulation/arm_chain.cpp`](../../../src/manipulation/arm_chain.cpp) — `ArmChain::ik` · `fk` · `from_urdf`
