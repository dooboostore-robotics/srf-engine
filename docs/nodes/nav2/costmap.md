# costmap — Costmap2DROS, layers, and filters

> **Summary**: Layers the map (`map`), laser (`scan`), and map marker zones (`map_markers`) in turn to build a grid with a **0~255 cost per cell**, and publishes it on `<name>/costmap`. planner_server and controller_server read this node's `costmap()` directly.

## When to use

- When using nav2 you **always create two**.
  - `global_costmap` — `map` frame, full map size, for path planning.
  - `local_costmap` — `odom` frame, a small window that follows the robot (rolling window), obstacles seen by the laser, for path following.
- When you want **no-go zones** (keepout) or **slow zones** (speed) on the map to affect driving.

## Cost values

| Value | Name | Meaning | When published as `OccupancyGrid` |
|---|---|---|---|
| 0 | `FREE_SPACE` | Free | 0 |
| 1~252 | (inflation cost) | Smaller the farther from a wall | `1 + 97·(c−1)/251` |
| 253 | `INSCRIBED_INFLATED_OBSTACLE` | If the robot center is here, the body touches a wall | 99 |
| 254 | `LETHAL_OBSTACLE` | Wall or obstacle | 100 |
| 255 | `NO_INFORMATION` | Unknown | −1 |

Planners and controllers treat **253 and above as blocked**.

## Flow diagram

A single `rebuild()` paints the layers in this order (only those listed in `plugins`).

```mermaid
flowchart TD
  subgraph BASE["1. Base"]
    direction LR
    G1["global (rolling_window=false)<br/>static_layer: copies the map as is<br/>map size · resolution · origin"]
    G2["local (rolling_window=true)<br/>width×height window centered on the robot<br/>if static_layer is present and the map frame matches, copies the window area from the map"]
  end
  BASE --> OB["2. obstacle_layer<br/>obstacle cells remembered from the laser = 254"]
  OB --> KO["3. keepout_filter<br/>cells inside kind 'keepout' zones = 254"]
  KO --> IN["4. inflation_layer<br/>spread cost around 254 cells"]
  IN --> PUB["swap costmap_ → publish 'node_name/costmap' (latched)"]
  SP["speed_filter (separate, periodic)<br/>if the robot is inside a kind 'speed' zone<br/>publish speed_limit"]
```

When it repaints:

```mermaid
flowchart LR
  M["map received"] --> R["rebuild()"]
  K["map_markers received<br/>(with keepout_filter)"] --> R
  T["timer 1/update_frequency<br/>(with rolling_window or obstacle_layer)"] --> R
  S["scan received"] --> O["update only the obstacle cell set<br/>(painted on the next rebuild)"]
```

## How it works

### static_layer

Converts `map` (OccupancyGrid) cell by cell: **65 or above → 254**, 0~64 → 0, −1 (unknown) → 255 if `track_unknown_space`, otherwise 0. No intermediate costs are produced. When an empty map (size 0) arrives, the global costmap is cleared and an empty grid is published.

### obstacle_layer

- Subscribes to `<source>.topic` for each source in `observation_sources`.
- When a scan arrives, from the sensor position (TF at the scan time → latest on failure) along each beam:
  - cells the beam passed through are **cleared** (up to `raytrace_max_range`, or `range_max` if the beam hit nothing).
  - if the hit point is within `obstacle_max_range`, that cell is **remembered as an obstacle**.
- The memory is a set of grid coordinates relative to (0, 0) in `global_frame`, so it persists as the rolling window moves. It does not fade over time; cells are cleared **only when a beam passes through them**.
- With `scan_period > 0`, scans arriving more often than that are dropped.

### keepout_filter

For each zone in `map_markers` with `kind == "keepout"`, it transforms the ground-projected polygon (polygons as is, boxes by their four corners, spheres approximated as circles) into the costmap frame (TF) and paints **cells whose center is inside the polygon as 254**. It paints **before** inflation, so inflation cost also forms around the zone.

### inflation_layer

Stamps a circular kernel only from **edge** 254 cells (those with a non-254 cell above, below, left, or right). For distance `d`:

- `d ≤ robot_radius` → 253 (inscribed radius = body touches)
- `robot_radius < d ≤ inflation_radius` → `252 · exp(−cost_scaling_factor · (d − robot_radius))`

Existing larger values are left alone. Unknown cells (255) are overwritten only by values of 253 or more.

```mermaid
flowchart LR
  W["wall (254)"] --- A["d ≤ robot_radius<br/>253"] --- B["exponential decay<br/>252·e^(−k(d−r))"] --- C["d > inflation_radius<br/>original value"]
```

### speed_filter

Every `update_frequency` period it checks the robot pose (`global_frame → robot_base_frame`) and publishes on the `speed_limit` topic (latched) the **smallest** `properties.speed_limit` (m/s) among the `kind == "speed"` zones containing the robot. Outside all zones it publishes 0 (= no limit). It publishes **only when the value changes**. controller_server follows this value.

### footprint

The robot's shape is represented **only by the radius `robot_radius`**. There is no polygon footprint parameter. The 253 band from inflation is exactly "the area a circular robot touches", and controllers and planners check cost only at the robot's **center point**.

## Interface

### Topics

| Direction | Name (parameter) | Type | QoS | When |
|---|---|---|---|---|
| In | `map` (`map_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | `static_layer` |
| In | `<source>.topic` (default `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | `obstacle_layer` |
| In | `map_markers` (`markers_topic`) | `srf_msgs/MapMarkers` | `QOS_LATCHED` | `keepout_filter` or `speed_filter` |
| In | `tf`, `tf_static` | | | always |
| Out | `<node_name>/costmap` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | every rebuild |
| Out | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | `speed_filter`, when the value changes |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `global_frame` | string | `"map"` | | Costmap frame (`odom` for local) |
| `robot_base_frame` | string | `"base_footprint"` | | |
| `plugins` | string[] | `["static_layer", "inflation_layer"]` | Only `static_layer` · `obstacle_layer` · `inflation_layer` · `keepout_filter` · `speed_filter` | Layers and filters to enable (paint order is fixed as in the diagram above) |
| `robot_radius` | double | `0.1` | > 0 | Robot radius = inscribed radius (m) |
| `inflation_radius` | double | `0.55` | > 0 | Inflation end distance (m) |
| `cost_scaling_factor` | double | `3.0` | > 0 | Inflation decay rate |
| `track_unknown_space` | bool | `true` | | Whether map −1 becomes 255 (unknown) or 0 (free) |
| `map_topic` | string | `"map"` | | |
| `rolling_window` | bool | `false` | | Window that follows the robot |
| `width` · `height` | double | `3.0` · `3.0` | > 0 | Window size (m, when rolling) |
| `resolution` | double | `0.05` | > 0 | Cell size (m, when rolling; global uses the map resolution) |
| `update_frequency` | double | `5.0` | > 0 | Rebuild and speed_filter rate (Hz) |
| `scan_period` | double | `0.0` | ≥ 0 | Minimum scan interval (s); 0 = use all |
| `observation_sources` | string[] | `["scan"]` | | obstacle_layer source names |
| `<source>.topic` | string | source name | | (declared only with obstacle_layer) |
| `obstacle_max_range` | double | `2.5` | > 0 | Points farther than this are not added as obstacles (m) |
| `raytrace_max_range` | double | `3.0` | > 0 | Max length of clearing beams (m) |
| `markers_topic` | string | `"map_markers"` | | |
| `speed_limit_topic` | string | `"speed_limit"` | | |

### C++ accessors

| Function | Returns |
|---|---|
| `costmap()` | `std::shared_ptr<const Costmap>` — the last completed grid (`nullptr` if none). It is replaced wholesale, so a pointer you hold is safe to read |
| `get_robot_pose()` | `std::optional<Pose2D>` — robot x, y, yaw in `global_frame` |
| `global_frame()` · `robot_base_frame()` · `buffer()` | Frame names and TF buffer |

## Example

```cpp
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"

// Global: map + keepout zones + inflation + speed zones
auto global = std::make_unique<srf::nodes::nav2::Costmap2DROS>(
    context, "global_costmap",
    std::map<std::string, srf::ParamValue>{
        {"global_frame", std::string("map")},
        {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
        {"robot_radius", 0.22},
        {"inflation_radius", 0.55},
        {"cost_scaling_factor", 3.0}});

// Local: laser obstacles + keepout zones + inflation, 3×3 m around the robot
auto local = std::make_unique<srf::nodes::nav2::Costmap2DROS>(
    context, "local_costmap",
    std::map<std::string, srf::ParamValue>{
        {"global_frame", std::string("odom")},
        {"plugins", std::vector<std::string>{"obstacle_layer", "keepout_filter", "inflation_layer"}},
        {"rolling_window", true}, {"width", 3.0}, {"height", 3.0}, {"resolution", 0.05},
        {"update_frequency", 10.0},
        {"observation_sources", std::vector<std::string>{"scan"}},
        {"scan.topic", std::string("scan")},
        {"robot_radius", 0.22}, {"inflation_radius", 0.35}});
```

Zones come in through `map_markers`, published by the `map_marker` node. For example: one kind `keepout` polygon, and one kind `speed` polygon with `properties: speed_limit=0.15` ([Node list](../README.md)).

## Compared with ROS 2 Nav2

- **Same**: cost values (0/253/254/255) and the `OccupancyGrid` conversion rule, the inflation formula, layer names, the `<name>/costmap` topic, and the `SpeedLimit` convention.
- **Different**:
  - Layers are not plugins but **a fixed set of five, enabled by name**, and the paint order is fixed too.
  - **Costmap filters are built from map marker zones, not mask images** (`keepout_filter`, `speed_filter`). There is no `filter_info` server or mask topic.
  - Footprint is radius only. There is no `footprint` polygon parameter.
  - Obstacle memory has no time decay, no height (z) handling, and no point cloud input (LaserScan only).
  - static_layer has no intermediate costs (`unknown_cost_value`, `lethal_cost_threshold` parameters). The threshold 65 is a code constant.
  - No lifecycle and no `clear_entirely_*` services.

## Caveats and limitations

- Using `obstacle_layer` on a non-rolling costmap requires **a map (static_layer)** to provide the base.
- Obstacle memory keeps accumulating unless cleared. Obstacles where beams can't reach (e.g. behind the laser) remain.
- Even with static_layer on a rolling costmap, the map is copied **only when the map frame matches the costmap frame** (a `map` map is not put into an `odom` costmap).
- If a keepout zone is in another frame whose TF isn't available yet, that zone is skipped (it gets painted on a rebuild after the TF appears — the global costmap only rebuilds when the map or markers change, so this can be late).
- If `speed_filter` is enabled on both the global and local costmaps, both publish on the same `speed_limit` topic. Enable it on only one.

## Related docs

- [nav2 overview](README.md) · [planner_server](planner_server.md) · [controller_server](controller_server.md)
- [Node list](../README.md) — map_marker (creating zones) · map_server

## Source locations

- [`include/srf/nodes/nav2/costmap/costmap_2d_ros.hpp`](../../../include/srf/nodes/nav2/costmap/costmap_2d_ros.hpp) · [`costmap_2d_ros.cpp`](../../../src/nodes/nav2/costmap/costmap_2d_ros.cpp)
- [`include/srf/nodes/nav2/costmap/costmap.hpp`](../../../include/srf/nodes/nav2/costmap/costmap.hpp) · [`costmap.cpp`](../../../src/nodes/nav2/costmap/costmap.cpp) — grid, inflation, conversion tables
- [`tests/test_map_marker.cpp`](../../../tests/test_map_marker.cpp) — keepout and speed filter tests
