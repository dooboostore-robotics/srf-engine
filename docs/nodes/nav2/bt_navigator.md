# bt_navigator — the navigation conductor

> **Summary**: Handles the `navigate_to_pose` and `navigate_through_poses` actions: asks planner_server for a path, has controller_server follow it, and on failure recovers via behavior_server and replans.

## When to use

- When you want to send just "go to this coordinate" and have **planning, following, replanning, and recovery handled automatically**.
- When you want to pass through several waypoints **as one continuous path** (`navigate_through_poses`).

## Flow diagram

State flow of `navigate_to_pose` (the ROS 2 Nav2 default BT `navigate_to_pose_w_replanning_and_recovery`, ported to code).

```mermaid
stateDiagram-v2
  [*] --> Planning: goal received
  Planning --> Fail: planning failed<br/>(planner error_code as is)
  Planning --> Following: follow_path sent
  Following --> Following: every replanning_period<br/>replan succeeds → new follow_path
  Following --> Reached: controller result NONE
  Following --> Recovering: controller failed<br/>&& recoveries < number_of_recoveries
  Following --> Fail: controller failed<br/>&& recoveries used up
  Recovering --> Replan: spin → backup → wait
  Replan --> Following: replan succeeds
  Replan --> Fail: replan fails
  Following --> Canceled: cancel requested
  Following --> Preempted: new goal arrived
  Reached --> [*]
  Fail --> [*]
  Canceled --> [*]
  Preempted --> [*]
```

## How it works

### navigate_to_pose

1. **Start**: `execute_mutex_` keeps the two actions from running at the same time, and the `preempt_` and cancel flags are cleared.
2. **Initial plan**: sends only `goal` to `compute_path_to_pose` (`use_start=false` → the planner picks the start from the robot TF). Waits up to 30 s for the result. On failure it publishes `goal_status="plan failed"` and returns the planner's `error_code` as is.
3. **Follow**: sends the path to `follow_path`, with `goal_status="following"`.
4. **Loop every 10 ms**:
   - Cancel requested → cancels the follow goal and ends with `"canceled"`, `error_code=NONE`, `error_msg="취소"` ("canceled").
   - A new goal arrived (`preempt_`) → leaves the follow goal alone and ends with `error_msg="새 경로로 바뀌었다"` ("switched to a new path") (when the next goal sends its new path, the controller switches over on its own).
   - If the follow goal has finished, checks its result.
     - `NONE` and not "새 경로로 바뀌었다" → **arrived**. Publishes an empty `plan` and `"reached"`.
     - Failed with recoveries left → **recover**, then replan immediately.
     - Recoveries used up → empty `plan`, `"failed"`, and the controller's `error_code` is returned.
   - If `replanning_period` has elapsed, it replans. On success it sends a new `follow_path` (the previous follow ends in the controller with "새 경로로 바뀌었다"); on failure it **keeps following the current path** (unless the follow has already ended, in which case it ends as a planning failure).
   - Publishes feedback.
5. **Recovery (`recover`)**: sets `goal_status="recovering"`, then in order:
   - `spin` — `target_yaw=π`, `time_allowance=5 s` (waits up to 10 s for the result)
   - `backup` — `backup_dist=0.5 m`, `backup_speed=0.1 m/s`, `time_allowance=5 s` (skipped if `recovery_backup=false`)
   - `wait` — `1 s`
   A failure at any step is only logged and it moves on to the next.

### navigate_through_poses

1. Starting from the robot's TF pose, calls **`compute_path_to_pose` (use_start=true) for each waypoint** to get segment paths and concatenates them (keeping only one copy of each shared joint point). If any fails, `"plan failed"`.
2. Publishes the merged path on the `plan` topic (latched) and sends it as a single `follow_path`.
3. When the robot comes **within 0.25 m** of the current waypoint, `current_waypoint` is incremented (for feedback).
4. If the follow ends with `NONE`, `"reached"`; otherwise `"failed"`. **No recovery or replanning.**

## Interface

### Actions (server)

| Name | Type | Goal acceptance |
|---|---|---|
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | Always accepted. On acceptance, signals the goal in progress to back off (`preempt_`) |
| `navigate_through_poses` | `nav2_msgs/NavigateThroughPoses` | Same as above (the two actions preempt each other) |

| Goal field | Use |
|---|---|
| `pose` / `poses` | Target (PoseStamped, usually in the `map` frame) |
| `behavior_tree` | **Ignored** |

| Feedback field | Value |
|---|---|
| `current_pose` | `global_frame → robot_base_frame` TF |
| `distance_remaining` | **Straight-line distance** to the goal (not path length) |
| `navigation_time` | Seconds since the goal started |
| `number_of_recoveries` | Recoveries so far (always 0 for `through_poses`) |
| `current_waypoint` | (`through_poses` only) index of the waypoint currently headed to |

| Outcome | Action status | `error_code` | `error_msg` |
|---|---|---|---|
| Arrived | Succeeded | `NONE`(0) | empty string |
| Canceled | Canceled | `NONE`(0) | `"취소"` ("canceled") |
| Preempted by a new goal | Succeeded | `NONE`(0) | `"새 경로로 바뀌었다"` ("switched to a new path") |
| Planning failed | Succeeded | planner code (`2xx`) | planner message |
| Following failed | Succeeded | controller code (`1xx`) | controller message |
| Server connection failure, etc. | Succeeded | `UNKNOWN`(9000) | exception message |

> Failures also have action status `Succeeded`. **Always check `error_code`.**

### Actions (called as a client)

`compute_path_to_pose`, `follow_path`, `spin`, `backup`, `wait`

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| Out | `goal_status` (parameter) | `std_msgs/String` | `QOS_LATCHED` | `planning` (through only) · `following` · `recovering` · `reached` · `failed` · `plan failed` · `canceled`. The same text is not republished |
| Out | `plan` | `nav_msgs/Path` | `QOS_LATCHED` | An **empty path** on arrival, failure, or cancel (clears the display); the merged path for `through_poses` |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | | Robot pose |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `replanning_period` | double | `1.0` | > 0 | Replanning interval while driving (s) |
| `number_of_recoveries` | int | `3` | ≥ 0 | Max number of recoveries on following failure |
| `recovery_backup` | bool | `true` | | Whether recovery includes the backup step |
| `global_frame` | string | `"map"` | | Frame for the robot pose and the empty path |
| `robot_base_frame` | string | `"base_footprint"` | | Robot frame |
| `status_topic` | string | `"goal_status"` | | Status text topic |

## Example

```cpp
#include "srf/nodes/nav2/bt_navigator.hpp"

auto bt = std::make_unique<srf::nodes::nav2::BtNavigator>(
    context, "bt_navigator",
    std::map<std::string, srf::ParamValue>{
        {"replanning_period", 1.0},
        {"number_of_recoveries", std::int64_t{3}},
        {"recovery_backup", true}});
```

planner_server, controller_server, and behavior_server must be in the same `Context` ([full stack example](README.md#example-full-stack)).

## Compared with ROS 2 Nav2

- **Same**: action names, goal/feedback/result fields, error code values, and the default BT's "periodic replanning + recover and replan on failure" flow.
- **Different**:
  - It does not read BT XML. The flow is fixed in code and `behavior_tree` is ignored.
  - Recovery runs **spin → backup → wait all at once** (the Nav2 default BT rotates through them one per recovery and also includes clearing costmaps).
  - `distance_remaining` is the straight-line distance, not the path length.
  - Failures have action status `Succeeded`, not `Aborted`.
  - `navigate_through_poses` plans each waypoint only once, with no replanning or recovery.

## Caveats and limitations

- The recovery backup asks for 0.5 m at 0.1 m/s with `time_allowance=5 s`, so in practice it often **backs up for about 5 s and ends with a timeout** (the result is ignored, so this doesn't affect the flow).
- If someone else sends `follow_path` directly and takes over the controller's goal, bt_navigator sees that result ("새 경로로 바뀌었다") and just keeps waiting. While using nav2, only bt_navigator should send `follow_path`.
- Without the robot TF (`global_frame → robot_base_frame`), `through_poses` fails planning and `to_pose` feedback has an empty pose.

## Related docs

- [nav2 overview](README.md) · [planner_server](planner_server.md) · [controller_server](controller_server.md) · [behavior_server](behavior_server.md)
- [Node list](../README.md)

## Source locations

- [`include/srf/nodes/nav2/bt_navigator.hpp`](../../../include/srf/nodes/nav2/bt_navigator.hpp)
- [`src/nodes/nav2/bt_navigator.cpp`](../../../src/nodes/nav2/bt_navigator.cpp)
