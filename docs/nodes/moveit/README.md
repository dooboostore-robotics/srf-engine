# moveit — arm motion planning and execution (MoveGroup)

> **Summary**: A scaled-down MoveIt `move_group`. Given "move the tool tip here" or "move the joints to these angles" over `move_action`, it uses an arm chain built from the URDF to go all the way from **IK → trajectory planning → execution on JointTrajectoryController**.

## When to use

- When you want to give a 4-axis arm (structured like OpenMANIPULATOR-X) a target as **tool tip (TCP) position and pitch-down angle**.
- When you want to build and run a **smooth, timed trajectory** to joint targets or preset poses (`home`, `stow`).
- When you want **only the trajectory**, without executing it, for preview or inspection (`plan_only`).

## Components at a glance

| Doc | Contents |
|---|---|
| [move_group.md](move_group.md) | `MoveGroup` node — `move_action`, topics, `scrub` service, parameters |
| [kinematics.md](kinematics.md) | Kinematics plugin — `ArmChainKinematics` (URDF chain, numerical IK/FK) |
| [planners.md](planners.md) | Planner plugins — `CartesianPlanner` (straight line, joint-space fallback on failure), `JointSpacePlanner` |
| [controllers.md](controllers.md) | Execution plugin — `SimpleControllerManager` (sends via FollowJointTrajectory) |

## Big picture

```mermaid
flowchart LR
  subgraph IN["Inputs"]
    RD[["robot_description<br/>(URDF string, latch)"]]
    JS[["joint_states"]]
    AS[["arm_status<br/>('err=…')"]]
  end

  subgraph MG["move_group (MoveGroup)"]
    CH["ArmChain<br/>(URDF → base_link…tip_link, 4 joints)"]
    K["kinematics plugin<br/>ArmChainKinematics"]
    P["planner plugin<br/>CartesianPlanner / JointSpacePlanner"]
    C["controller_manager plugin<br/>SimpleControllerManager"]
  end

  RD --> CH
  CH --> K & P
  JS --> MG
  AS --> MG
  CLIENT["client"] -- "move_action" --> MG
  C -- "joint_trajectory_controller/<br/>follow_joint_trajectory" --> JTC["JointTrajectoryController<br/>(control)"]
  JTC -- "position command" --> HW["hardware (Control)"]
  HW -- "position state" --> JSB["JointStateBroadcaster"]
  JSB -- "joint_states" --> JS

  MG -- "moveit_status / moveit_state<br/>moveit_arm / moveit_path / moveit_target_pose" --> VIZ["viewer"]
  VIZ -- "move_group/scrub (service)" --> MG
```

## One move_action, step by step

```mermaid
sequenceDiagram
  autonumber
  participant CL as client
  participant MG as move_group
  participant K as kinematics
  participant P as planner
  participant CM as SimpleControllerManager
  participant JTC as joint_trajectory_controller

  CL->>MG: move_action (preset / joint_goal / target_pose)
  alt already running (busy)
    MG-->>CL: goal rejected
  end
  MG->>MG: check URDF chain, joint_states, arm errors
  alt target_pose
    MG->>K: search_position_ik(position, pitch, seed=current joints)
    K-->>MG: joint target
  end
  MG->>P: plan(start=current, goal, cartesian)
  P-->>MG: Trajectory (timed points)
  alt plan_only
    MG-->>CL: result NONE + trajectory
  else execute
    MG->>CM: send(JointTrajectory + gripper)
    CM->>JTC: follow_joint_trajectory
    loop 10 ms
      MG-->>CL: feedback (progress 0~1)
    end
    JTC-->>CM: SUCCESSFUL
    MG-->>CL: result NONE + trajectory
  end
```

## Choosing plugins

All three plugins are selected by **parameter string → registry**, and you can swap in a different registry through a constructor argument.

| Parameter | Default | Default registry | Base class |
|---|---|---|---|
| `kinematics.plugin` | `srf_moveit/ArmChainKinematics` | `builtin_kinematics()` | `MoveItKinematicsPlugin` |
| `planner.plugin` | `srf_moveit/CartesianPlanner` | `builtin_planners()` | `MoveItPlannerPlugin` |
| `controller_manager.plugin` | `srf_moveit/SimpleControllerManager` | `builtin_controller_managers()` | `MoveItControllerManagerPlugin` |

Plugins are created **after** `robot_description` arrives and the chain is built, and they receive `initialize(*this, "kinematics" | "planner" | "controller_manager", …)`.

## Compared with ROS 2 MoveIt

| | MoveIt 2 | SRF |
|---|---|---|
| Action | `move_action` (`moveit_msgs/MoveGroup`, full MotionPlanRequest) | `move_action` — only `target_pose`, `joint_goal`, `preset`, `cartesian`, `plan_only`, `grip` |
| Robot model | URDF + SRDF, any DOF | Only a **4-joint chain** from the URDF (+ `gripper_left_joint`) |
| IK | Plugins such as KDL, TRAC-IK | Numerical IK (damped least squares, multiple start points) — 3 position + 1 pitch |
| Planning | OMPL, Pilz, CHOMP | TCP straight-line or joint-space interpolation (trapezoidal velocity) — **no obstacle avoidance** |
| Collision checking / planning scene | Yes | No (only a `min_tcp_z` floor height check) |
| Execution | MoveItSimpleControllerManager → FollowJointTrajectory | Same structure (`SimpleControllerManager`) |
| Plugin loading | pluginlib | Static registry |

## Related docs

- [Node list](../README.md)
- [control](../../control/README.md) — JointTrajectoryController, JointStateBroadcaster, controller_manager
- [nav2](../nav2/README.md) — the driving stack, with the same plugin structure

## Source locations

- [`include/srf/nodes/moveit/`](../../../include/srf/nodes/moveit/) · [`src/nodes/moveit/`](../../../src/nodes/moveit/)
- [`include/srf/manipulation/arm_chain.hpp`](../../../include/srf/manipulation/arm_chain.hpp) · [`src/manipulation/arm_chain.cpp`](../../../src/manipulation/arm_chain.cpp) — the chain, IK, and trajectory computation
- [`include/srf/msgs/moveit_msgs.hpp`](../../../include/srf/msgs/moveit_msgs.hpp) — `MoveGroupGoal/Feedback/Result`, `MOVE_ACTION`
- [`tests/test_control.cpp`](../../../tests/test_control.cpp) — `moveit_move_group_action_with_plugins`
