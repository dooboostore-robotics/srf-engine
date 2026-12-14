# frontier_explorer — roam into unknown areas on its own to fill in the map

> **Summary**: Finds **frontiers** (the boundary between known free cells and unknown cells) in the `map` built by SLAM, sends `navigate_to_pose` to the best one, and repeats until no frontiers remain (or time runs out). Started and canceled with the `explore` action. Modeled on ROS's `explore_lite` (m-explore).

## When to use

- When you want to fill in the whole map in [cartographer](cartographer.md) `mapping` mode **without a human driving**.
- When higher-level logic such as an LLM or the scheduler wants to say "explore this room" with a single action.

## Flow diagram

```mermaid
flowchart LR
    U["caller<br/>(ActionClient 'explore')"] -- "goal JSON" --> FE[frontier_explorer]
    M["map (latched)<br/>cartographer"] --> FE
    TF["tf: map → base_footprint"] --> FE
    FE -- "navigate_to_pose action" --> BT[bt_navigator]
    FE -- "feedback / result JSON" --> U
```

What a frontier is:

```mermaid
flowchart LR
    subgraph map
      A["■ wall (≥50)"]
      B["□ known free cell (0~49)"]
      C["? unknown cell (-1)"]
      F["★ frontier = a free cell<br/>with a ? above, below, left, or right"]
    end
    B --- F --- C
```

One exploration run:

```mermaid
flowchart TD
    S[goal received · blacklist cleared] --> L{cancel requested?}
    L -- yes --> RC["result: cancelled"]
    L -- no --> T{"elapsed > max_seconds?"}
    T -- yes --> RT["result: time (ok=true)"]
    T -- no --> G{map and robot TF available?}
    G -- no --> W{"missing for more than 10 s in a row?"}
    W -- yes --> RN["result: no_map / no_tf"]
    W -- no --> SL[wait 0.2 s] --> L
    G -- yes --> FF["find frontiers (at least min_frontier cells)<br/>excluding those within blacklist radius"]
    FF --> E{frontiers left?}
    E -- none --> RD["result: complete (ok=true)"]
    E -- some --> FB[publish feedback · navigate_to_pose to the first]
    FB --> WAIT["check every replan_period"]
    WAIT --> C1{navigation finished?}
    C1 -- success --> BL1[add goal to blacklist] --> L
    C1 -- failure --> BL2["failed++ · blacklist"] --> L
    C1 -- in progress --> C2{"is the goal still a frontier?<br/>past goal_timeout?"}
    C2 -- "already seen" --> CN[cancel navigation · treat as arrived] --> BL1
    C2 -- "timed out" --> CT[cancel navigation] --> BL2
    C2 -- continue --> WAIT
```

## How it works

### 1. Finding frontiers (`find_frontiers`)

1. Marks as frontier cells the free cells (0 ≤ value < 50) that have an unknown cell (−1) among their **4 neighbors** (up, down, left, right) (the outermost row/column of the map is skipped).
2. Groups frontier cells into clusters by **8-connectivity**. Clusters smaller than `min_size` (= the goal's `min_frontier`) cells are discarded.
3. For each cluster, uses the **actual frontier cell** closest to the centroid as the target position (the centroid itself may be inside a wall). The map origin's rotation is applied when converting to map coordinates.
4. Sorts by `distance (m) − size (cells) × resolution`, ascending — **closer and larger** first.

### 2. Sending a goal and watching it

- Sends `navigate_to_pose` to the first frontier, oriented facing from the robot toward the target.
- Every `replan_period` seconds it checks the result, and while still driving it re-finds frontiers **on the current map**.
  - If no frontier remains within `blacklist_radius` of the goal, it was already seen on the way → cancels navigation and counts it as arrived.
  - If more than `goal_timeout` seconds have been spent on this goal → cancels and counts it as a failure.
- Finished goals, successful or not, go on the **blacklist**. From then on, frontiers within `blacklist_radius` of a blacklisted point are not chosen (so it doesn't keep picking places the sensor can't see). Failures are also counted in `failed`.
- If an exception occurs, such as no `navigate_to_pose` server, it counts as a failure and it moves on after a 0.5 s pause.

### 3. When the map or TF is briefly missing (`missing_since`)

If no map has been received yet or the `map → base_footprint` TF can't be read, it doesn't give up immediately but waits in 0.2 s steps. Only when it has been missing for **more than 10 s in a row** since it first went missing (`missing_since`) does it end with `no_map` (no map) or `no_tf` (no TF). A single successful read in between resets the count.

### 4. Ending

- No frontiers left → `complete` (ok=true)
- `max_seconds` exceeded → `time` (ok=true)
- Canceled → `cancelled` (ok=false, action status `Canceled`)
- Case 3 above → `no_map` / `no_tf` (ok=false)

## Interface

### Actions

| Name | Goal / Feedback / Result type |
|---|---|
| node name (default `explore`) | `std_msgs/String` / `std_msgs/String` / `std_msgs/String` (all JSON strings) |

| Kind | JSON | Description |
|---|---|---|
| Goal | `{"max_seconds": 300, "min_frontier": 5}` | Both optional. Defaults 300 s, 5 cells |
| Feedback | `{"goal": [x, y], "frontiers": n, "goals": k, "elapsed": s}` | Each time a new goal is chosen |
| Result | `{"ok": true, "reason": "complete", "goals": k, "failed": f, "elapsed": s}` | `reason`: `complete`·`time`·`cancelled`·`no_map`·`no_tf` |

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `map_topic` (default `map`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | SLAM map |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | Robot pose |

### Actions called

| Name | Type |
|---|---|
| `navigate_to_pose` | `nav2::NavigateToPoseGoal` / `Feedback` / `Result` ([nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md)) |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `map_topic` | string | `"map"` | | Read at construction only |
| `global_frame` | string | `"map"` | | |
| `robot_base_frame` | string | `"base_footprint"` | | |
| `blacklist_radius` | double | `0.5` | > 0 | Radius for the blacklist and the "already seen" check (m) |
| `replan_period` | double | `3.0` | > 0 | Progress check period (s) |
| `goal_timeout` | double | `60.0` | > 0 | Max time to spend on one goal (s) |

## Example

```cpp
#include "srf/action.hpp"
#include "srf/nodes/explore/frontier_explorer.hpp"

nodes.push_back(std::make_unique<srf::nodes::FrontierExplorer>(context));   // action name "explore"

// Elsewhere (requires cartographer mode=mapping and nav2 running)
srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String> explore(context, "explore");
auto goal = explore.send_goal(srf::msgs::String{R"({"max_seconds": 600})"},
                              [](const srf::msgs::String& feedback) { std::printf("%s\n", feedback.data.c_str()); });
const srf::ActionResult outcome = goal->result();          // waits until done
const auto* text = std::any_cast<srf::msgs::String>(&outcome.result);
auto result = srf::Json::parse(text ? text->data : "").value_or(srf::Json());
// result["reason"].as_string() == "complete"
```

`find_frontiers(grid, robot_x, robot_y, min_size)` can also be used as a plain function without the node.

## Differences from ROS 2

- `explore_lite` runs continuously via topics and pauses with a `resume` topic; SRF starts and cancels with an **action** and returns a result (reason, goal count, failure count).
- It looks at `map` (OccupancyGrid) directly instead of a costmap. Values below 50 are treated as free.
- The cost function is simplified: `distance − size × resolution` (no `potential_scale`, `gain_scale`, or `orientation_scale` parameters as in explore_lite).
- It moves on immediately when the goal becomes visible on the way.

## Caveats and limitations

- Elapsed times (`max_seconds`, `goal_timeout`, the 10 s wait) are measured on the **wall clock (steady_clock)**. Even if simulation time runs faster, these elapse in real seconds.
- The robot pose is read from TF at time `now() − 0.05 s`. If TF is older than that, the lookup fails and it waits as "no TF".
- The blacklist is cleared for each goal. Only one goal runs at a time (the SRF ActionServer runs goals sequentially).
- The header comment lists only `complete|time|no_map` for `reason`, but `cancelled` and `no_tf` also occur.

## Related docs

- [cartographer](cartographer.md) — `mapping` mode
- [map_catalog](map_catalog.md) — save the map after exploring
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) — `navigate_to_pose`
- [Engine guide: actions](../README.md#actions)

## Source locations

- [`include/srf/nodes/explore/frontier_explorer.hpp`](../../include/srf/nodes/explore/frontier_explorer.hpp)
- [`src/nodes/explore/frontier_explorer.cpp`](../../src/nodes/explore/frontier_explorer.cpp)
- Tests: [`tests/test_explore.cpp`](../../tests/test_explore.cpp)
