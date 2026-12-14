# Global planner plugins — Navfn, Theta\*, Smac 2D, Smac Hybrid

> **Summary**: The four "start → goal path on the costmap" calculators that planner_server calls, and how to write your own.

## Which one to use

| Plugin name (`<id>.plugin`) | Method | Path shape | Use when |
|---|---|---|---|
| `nav2_navfn_planner::NavfnPlanner` | 8-way grid Dijkstra (or A\*) | Staircase along cells, 45° turns | **Default.** Simplest and most stable. Differential drive |
| `nav2_theta_star_planner::ThetaStarPlanner` | Theta\* (grid + line of sight to skip vertices) | A few **straight segments** | Short, zigzag-free paths in open spaces |
| `nav2_smac_planner::SmacPlanner2D` | 8-way A\* + path smoothing | Smooth curves | Smoother paths than Navfn, when an iteration cap is needed |
| `nav2_smac_planner::SmacPlannerHybrid` | Hybrid-A\* (position + heading state, arc motions) | Curves that **respect a minimum turning radius** | Large robots or ones that can't turn in place; reverse allowed (Reeds-Shepp) |

```mermaid
flowchart TD
  Q1{"Can the robot turn in place?"} -- no --> HY["Smac Hybrid"]
  Q1 -- yes --> Q2{"Does path shape matter?"}
  Q2 -- "prefer straight lines" --> TH["Theta*"]
  Q2 -- "prefer curves" --> S2["Smac 2D"]
  Q2 -- "doesn't matter" --> NF["Navfn"]
```

All parameters are declared on the planner_server node as **`<id>.<name>`**.

## Common behavior

```mermaid
flowchart TD
  A["start, goal (costmap frame)"] --> B{"start cell inside the map?"}
  B -- no --> E1["START_OUTSIDE_MAP"]
  B -- yes --> C{"goal cell inside the map?"}
  C -- no --> E2["GOAL_OUTSIDE_MAP"]
  C -- yes --> D{"start cell = 254 (wall)?"}
  D -- yes --> E3["START_OCCUPIED"]
  D -- no --> F{"is the goal cell traversable?"}
  F -- no --> G["move the goal to the nearest free cell<br/>within the tolerance radius"]
  G -- none --> E4["GOAL_OCCUPIED"]
  F -- yes --> S["search"]
  G --> S
  S -- no path --> E5["NO_VALID_PATH"]
  S -- iteration limit --> E6["TIMEOUT (Smac only)"]
  S --> OK["list of (x, y) points"]
```

- **Traversable cell**: cost < 253, or 255 (unknown) with `allow_unknown=true`.
- **Escaping the inflation band**: if the start cell is 253 (a cell where the body touches a wall), non-wall (non-254) cells within **0.3 m** of the start are treated as traversable.
- Diagonal moves are allowed only when both side cells are traversable (no corner cutting; Navfn and Smac 2D).
- Moving through unknown cells (255) is costed as 252.
- Path heading (yaw) and handling of the last point are done by [planner_server](planner_server.md).

## Navfn

- Move cost = cell distance (1 or √2) × (`50 + 0.8 × cell cost`). It routes around cells near walls (high cost).
- With `use_astar=true`, straight-line distance × 50 is added as a heuristic to search faster with A\*.

| Parameter | Type | Default | Validation | Description |
|---|---|---|---|---|
| `tolerance` | double | `0.5` | ≥ 0 | Radius to try moving the goal within when it's blocked (m) |
| `use_astar` | bool | `false` | | A\* heuristic |
| `allow_unknown` | bool | `true` | | Allow passing through unknown cells |

## Theta\*

- Expands cells like A\*, but when moving to a neighbor, **if the grandparent cell has line of sight to it (every cell on the Bresenham line is traversable)**, the parent is replaced by the grandparent, skipping the vertex.
- Segment cost = length × (`w_euc_cost` + `w_traversal_cost` × average cost along the line / 252).
- The result fills in points between vertices at cell-size spacing.

| Parameter | Type | Default | Validation |
|---|---|---|---|
| `w_euc_cost` | double | `1.0` | ≥ 0 |
| `w_traversal_cost` | double | `2.0` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `tolerance` | double | `0.5` | ≥ 0 |

## Smac 2D

- 8-way A\*; move cost = cell distance × (`1 + cost_travel_multiplier` × cell cost / 252); heuristic = straight-line distance in cells.
- Exceeding `max_iterations` gives `TIMEOUT`.
- With `smooth_path=true` the path is smoothed: each point is pulled toward its original position (`w_data`) and toward the average of its neighbors (`w_smooth`), repeated until changes become negligible (up to `smoother.max_iterations`). If the new position would be 253 or higher, that point is not moved.

| Parameter | Type | Default | Validation |
|---|---|---|---|
| `tolerance` | double | `0.125` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `cost_travel_multiplier` | double | `2.0` | ≥ 0 |
| `max_iterations` | int | `1000000` | > 0 |
| `smooth_path` | bool | `true` | |
| `smoother.w_smooth` | double | `0.3` | ≥ 0 |
| `smoother.w_data` | double | `0.2` | ≥ 0 |
| `smoother.max_iterations` | int | `1000` | > 0 |

## Smac Hybrid

```mermaid
flowchart LR
  S["state (cell i, j, heading bin)"] --> M["3 motions (3 more in reverse with Reeds-Shepp)<br/>straight · left arc · right arc<br/>length = √2 × cell size<br/>turn angle = length / minimum_turning_radius"]
  M --> W["cost = length × (1 + cost_penalty·cell cost/252)<br/>× non_straight_penalty (when turning)<br/>× reverse_penalty (when reversing)"]
  W --> H["heuristic = max(straight-line distance, 2D grid distance solved from the goal)"]
```

- Heading is divided into `angle_quantization_bins` bins (72 → 5°).
- It finishes on reaching the goal cell or getting within one cell size of the goal. **It does not match the goal heading (yaw)** (heading after arrival is fixed by controller_server's final rotation).
- Exceeding `max_iterations` gives `TIMEOUT`.

| Parameter | Type | Default | Validation |
|---|---|---|---|
| `motion_model_for_search` | string | `"DUBIN"` | `DUBIN` (forward only) or `REEDS_SHEPP` (reverse allowed) |
| `minimum_turning_radius` | double | `0.25` | > 0 (m) |
| `angle_quantization_bins` | int | `72` | > 0 |
| `cost_penalty` | double | `2.0` | ≥ 0 |
| `non_straight_penalty` | double | `1.2` | ≥ 1 |
| `reverse_penalty` | double | `2.0` | ≥ 1 |
| `tolerance` | double | `0.25` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `max_iterations` | int | `200000` | > 0 |

## Example

```cpp
srf::nodes::nav2::PlannerServer planner(
    context, *global, "planner_server",
    {{"planner_plugins", std::vector<std::string>{"GridBased", "Hybrid"}},
     {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")},
     {"GridBased.use_astar", true},
     {"Hybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
     {"Hybrid.motion_model_for_search", std::string("REEDS_SHEPP")},
     {"Hybrid.minimum_turning_radius", 0.4}});
// select with goal.planner_id = "Hybrid" (if empty, the first by name = "GridBased")
```

## Writing your own

```cpp
class StraightLine final : public srf::nodes::nav2::NavPlannerPlugin {
 public:
  std::vector<std::pair<double, double>> create_plan(const srf::nodes::nav2::Costmap& costmap,
                                                     const srf::nodes::nav2::Pose2& start,
                                                     const srf::nodes::nav2::Pose2& goal) override {
    // on failure, throw PlannerError(ComputePathToPoseResult::NO_VALID_PATH, "...")
    return {{start.x, start.y}, {goal.x, goal.y}};
  }
  std::string type() const override { return "my_pkg::StraightLine"; }
};

auto registry = srf::nodes::nav2::builtin_planners();
registry.add("my_pkg::StraightLine", [] { return std::make_unique<StraightLine>(); });
// PlannerServer(context, global, name, params, registry)
```

If you need parameters, override `configure(Node& node, const std::string& name)` and call `node.declare_parameter(name + ".x", …)`. `global_planner.hpp` provides the helpers `endpoints`, `make_passable`, `walk_back`, `to_world`, `densify`, and `line_cells_bresenham`.

## Compared with ROS 2 Nav2

- **Same**: plugin names, main parameter names and defaults, error codes.
- **Different**: all are **simplified reimplementations**.
  - Navfn outputs the cell path of a grid Dijkstra/A\* as is, rather than the original's potential field interpolation and gradient descent.
  - Smac 2D's smoother is simple iterative smoothing, and Smac Hybrid has no analytic expansion, goal heading matching, or path smoothing.
  - There is no footprint collision checking; only the cost of the robot's center cell (including inflation) is considered.

## Caveats and limitations

- Search state is stored in a `std::map`, so it can be slow on large maps. Hybrid in particular is heavy because heading is part of the state (set an upper bound with `max_iterations`).
- Even if the plugin moves a blocked goal, planner_server puts the last point back at the original goal ([planner_server caveats](planner_server.md#caveats-and-limitations)).

## Related docs

- [nav2 overview](README.md) · [planner_server](planner_server.md) · [costmap](costmap.md)
- [Node list](../README.md)

## Source locations

- [`include/srf/nodes/nav2/planners/`](../../../include/srf/nodes/nav2/planners/) — `global_planner.hpp` (base, registry, common helpers) and each plugin header
- [`src/nodes/nav2/planners/`](../../../src/nodes/nav2/planners/) — implementations, `planner_plugins.cpp` (default registry)
