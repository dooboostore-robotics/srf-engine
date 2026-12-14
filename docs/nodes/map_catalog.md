# map_catalog — manage maps by name (load, save, delete, switch modes, remember the last pose)

> **Summary**: Loads, saves, and deletes maps laid out as `maps_directory/<name>/map.yaml` **by name**. Actual file reading and writing is delegated to the [map_server](map_server.md) and [map_saver](map_saver.md) services; on top of that it handles [cartographer](cartographer.md) mode switching, linking [map_marker](map_marker.md) marker files, announcing the start pose (`initialpose`), and **saving the last map and pose and restoring them on restart**, all in one go.

## When to use

- When you want to **show a list of maps and let the user pick one**, as in the "Map" panel of the web/Qt viewer.
- When you want "load map = serve the map + switch SLAM to localization + load markers + announce the start pose" as a single service call.
- When you want the robot to pick up work **from the last map and last pose** right after being turned off and on (`state_file`).

## Flow diagram

Relationship to other nodes:

```mermaid
flowchart LR
    UI["viewer · LLM · scripts"] -- "map_catalog/load_map<br/>save_map · delete_map<br/>unload_map · set_slam_mode" --> MC[map_catalog]
    MC -- "map_server/load_map · unload_map" --> MS[map_server]
    MC -- "map_saver/save_map" --> SV[map_saver]
    MC -- "cartographer_node/set_parameters<br/>(mode)" --> CA[cartographer]
    MC -- "map_marker/load · save · clear" --> MM[map_marker]
    MC -- "initialpose<br/>(start marker / last pose)" --> CA
    MC -- "map_list · map_name · map_status<br/>(String, latched)" --> UI
    TF["tf (map → base_footprint)"] -. pose tracking .-> MC
    MC <-. "state_file (map.json)" .-> FS[(disk)]
```

Map loading sequence:

```mermaid
sequenceDiagram
    participant U as caller
    participant C as map_catalog
    participant S as map_server
    participant K as cartographer
    participant M as map_marker
    participant F as state_file
    U->>C: load_map {map_url: "office"}
    C->>C: check name · does maps/office/map.yaml exist
    C->>S: load_map {"office/map.yaml"}
    S-->>C: RESULT_SUCCESS
    C->>K: set_parameters mode=localization
    C->>M: load {"maps/office/markers.yaml"}
    C->>F: save {"map":"office", "pose":null}
    C->>C: pause pose recording for pose_settle seconds
    C-->>K: initialpose ×6 (0.5 s apart)<br/>start marker σ5cm·3° or restored pose σ10cm·5°
    C-->>U: map_name="office", map_status="loaded office"
```

What gets loaded on restart (`restore`):

```mermaid
flowchart TD
    A["1 s after node creation<br/>(state_file set and restore ≠ off)"] --> B{startup_map set?}
    B -- yes --> N[that name]
    B -- no --> C["map from state_file"]
    N & C --> D{"does maps/<name>/map.yaml exist?"}
    D -- no --> E[default_map]
    D -- yes --> G[that map]
    E --> H{name present?}
    H -- no --> X[load nothing]
    H -- yes --> G
    G --> P{"restore = map_and_pose and<br/>the file's map has the same name and a pose?"}
    P -- yes --> R["after loading, send the saved pose as initialpose<br/>σ 10 cm · 5°"]
    P -- no --> S["after loading, send the start marker (start_marker_role) as initialpose<br/>σ 5 cm · 3° (not sent if there is no marker)"]
```

## How it works

### Map folder layout

```
maps_directory/            (current working directory if empty)
├── map.json               ← example state_file (optional)
├── office/
│   ├── map.yaml
│   ├── map.pgm
│   └── markers.yaml       ← read and written by map_marker
└── map_20261129_101500/   ← saving without a name uses a timestamp name
```

- **List**: every `list_period` seconds, collects and sorts the names of folders under `maps_directory` that contain `map.yaml`, and publishes them on `map_list` (one per line) only when the list changes.
- **Naming rules**: must be non-empty, not `.` or `..`, and contain no `/` or `\`. If a request comes with a suffix such as `office/map.yaml` (load, delete) or `office/map` (save), the suffix is stripped and only the name is used.

### Per-service behavior

| Service | What it does |
|---|---|
| `load_map` | `map_server/load_map` → on success, cartographer `mode=localization` → marker `load` → save the map name to the state file → pause pose recording for `pose_settle` → announce the start pose → publish `map_name` |
| `save_map` | If the name is empty, `map_YYYYMMDD_HHMMSS` → `map_saver/save_map` (`<name>/map`) → marker `save` (`<name>/markers.yaml`) → make this name the **current map** → save the state file |
| `delete_map` | Deletes the whole folder. If it was the currently loaded map: `map_server/unload_map` → `mode=idle` → marker `clear` → clear the map in the state file |
| `unload_map` | `map_server/unload_map` → `mode=idle` → marker `clear` → clear the map in the state file (the folder stays) |
| `set_slam_mode` | Accepts only `mapping`/`localization`/`idle`. Changes cartographer's `mode` parameter. Switching to `mapping` **clears the old map's markers** (the new map has a different coordinate frame), unloads any loaded map from `map_server`, and clears the map in the state file |

`map_status` carries the latest result, latched, such as `"ready"`, `"loaded office"`, `"saved office"`, `"map not found: …"`, `"load failed: …"`, `"slam mode: mapping"`.

### Start pose announcement (`start_marker_role`)

When a map is loaded (via the service or by restore), it looks in `<map>/markers.yaml` for a marker whose `properties.role` equals `start_marker_role` (default `start`) and publishes its pose as `initialpose`.

- Covariance: **σ 5 cm · 3°** (`cov[0] = cov[7] = 0.05²`, `cov[35] = (3°)²`). A position written in the map is trusted as accurate, so cartographer only matches within this range ([cartographer search window](cartographer.md#3-relocalization--widening-the-search-window)).
- Right after switching maps the odom TF can lag, so the same value is resent **6 times, 0.5 s apart** (harmless since it's the same pose).
- Setting `start_marker_role` to `""` disables it. Nothing is sent if there is no marker.

### Persistence — `state_file` (e.g. `maps/map.json`)

Enabled when `state_file` is set (leaving it empty disables the whole feature). File contents:

```json
{"map": "office", "pose": {"x": 2.6, "y": 0.1, "yaw": 0.0, "frame": "map"}, "pose_source": "tracked", "updated": "2026-11-29 10:15:00"}
```

| Field | Meaning |
|---|---|
| `map` | Current map name (`""` if none) |
| `pose` | Last pose (in the `map` frame). Cleared to `null` when the map changes — coordinates from another map are meaningless |
| `pose_source` | `initialpose` (announced by a person or node) / `tracked` (recorded by following TF) / `restored` (restored pose) |
| `updated` | Wall-clock time of the save |

**When it saves immediately**

- Map `load`, `save`, `unload`, `delete`, and switching to `mapping` (the map name changes)
- On receiving `initialpose` (when a map is loaded and `frame_id` is `map_frame`) → TF recording then pauses for `pose_settle` seconds
- While moving: every `pose_save_period` seconds it checks the TF `map_frame → robot_base_frame` and saves if the robot has moved at least `pose_save_distance` or turned at least `pose_save_angle` since the last saved pose (`pose_source=tracked`)
- For `pose_settle` seconds right after loading a map and right after an `initialpose`, the pose estimate is still settling, so TF poses are not recorded.

Saves write to a temporary file (`.tmp`) and rename it — if power is lost mid-write, the previous file survives.

**Restore on startup** (`restore`, 1 s after node creation — once map_server and cartographer are up)

| `restore` | Map to load | Pose |
|---|---|---|
| `map_and_pose` (default) | `startup_map` > the file's `map` > `default_map` | The file's `pose` as `initialpose`, **σ 10 cm · 5°** (wider than the start marker, since the robot may have been moved while off). Only if it's the same map as in the file |
| `map` | same | The map's start marker (for cases like a simulator, where the robot is placed back at the start on every launch) |
| `off` | nothing loaded | — |

`startup_map` takes precedence over (forces) the file contents, and if the chosen name's folder doesn't exist it falls back to `default_map`.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| Out | value of `map_list_topic` (default `map_list`) | `std_msgs/String` | `QOS_LATCHED` | Map names (newline-separated) |
| Out | value of `map_name_topic` (default `map_name`) | `std_msgs/String` | `QOS_LATCHED` | Current map name (`""` if none) |
| Out | value of `map_status_topic` (default `map_status`) | `std_msgs/String` | `QOS_LATCHED` | Latest result |
| Out | `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | `QOS_DEFAULT` | Start marker / restored pose |
| In (with `state_file`) | `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | `QOS_DEFAULT` | Pose recording |
| In (with `state_file`) | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | Pose tracking |

### Services (provided)

| Name | Request → Response |
|---|---|
| `<node_name>/load_map` | `nav2::LoadMapRequest{map_url=name}` → `nav2::LoadMapResponse{result}` |
| `<node_name>/save_map` | `nav2::SaveMapRequest{map_url=name, …}` → `nav2::SaveMapResponse{result}` |
| `<node_name>/delete_map` | `nav2::DeleteMapRequest{map_url=name}` → `nav2::DeleteMapResponse{result, message}` |
| `<node_name>/unload_map` | `std_msgs/Empty` → `std_msgs/Empty` |
| `<node_name>/set_slam_mode` | `std_msgs/String{mapping\|localization\|idle}` → `std_msgs/Bool` |

### Services (called)

`<map_server>/load_map`, `<map_server>/unload_map`, `<map_saver>/save_map`, `<cartographer_node>/set_parameters`, `<map_marker>/load|save|clear`. If one is missing, only that step fails and is logged (a single warning if there is no marker node).

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `maps_directory` | string | `""` | | Map folder (current working directory if empty) |
| `map_frame` | string | `"map"` | | |
| `list_period` | double | `1.0` | > 0 | List refresh period (s) |
| `map_server` | string | `"map_server"` | | map_server node name |
| `map_saver` | string | `"map_saver"` | | map_saver node name |
| `map_list_topic` | string | `"map_list"` | | |
| `map_name_topic` | string | `"map_name"` | | |
| `map_status_topic` | string | `"map_status"` | | |
| `cartographer_node` | string | `"cartographer_node"` | | Node whose mode is switched |
| `map_marker` | string | `"map_marker"` | | Marker node name (`""` = don't link) |
| `start_marker_role` | string | `"start"` | | Start marker `role` (`""` = off) |
| `state_file` | string | `""` | | Persistence file path (`""` = persistence off) |
| `restore` | string | `"map_and_pose"` | `map_and_pose`·`map`·`off` | Restore on startup |
| `startup_map` | string | `""` | | Map to force-load on startup |
| `default_map` | string | `""` | | Map to use when there's nothing else to load |
| `robot_base_frame` | string | `"base_footprint"` | | Frame for pose tracking |
| `pose_save_period` | double | `1.0` | > 0 | Pose check period (s) |
| `pose_save_distance` | double | `0.05` | > 0 | Save after moving this far (m) |
| `pose_save_angle` | double | `3°` (0.0524 rad) | > 0 | Save after turning this far (rad) |
| `pose_settle` | double | `5.0` | ≥ 0 | Pause pose recording after load or initialpose (s) |

## Example

```cpp
#include "srf/nodes/cartographer.hpp"
#include "srf/nodes/map/map_catalog.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/map/map_saver.hpp"
#include "srf/nodes/map/map_server.hpp"

const std::string maps = "/home/robot/maps";
nodes.push_back(std::make_unique<srf::nodes::MapServer>(
    context, "map_server", std::map<std::string, srf::ParamValue>{{"maps_directory", maps}}));
nodes.push_back(std::make_unique<srf::nodes::MapSaver>(
    context, "map_saver", std::map<std::string, srf::ParamValue>{{"maps_directory", maps}}));
nodes.push_back(std::make_unique<srf::nodes::MapMarker>(context));
nodes.push_back(std::make_unique<srf::nodes::Cartographer>(
    context, "cartographer_node", std::map<std::string, srf::ParamValue>{{"mode", std::string("idle")}}));
nodes.push_back(std::make_unique<srf::nodes::MapCatalog>(
    context, "map_catalog",
    std::map<std::string, srf::ParamValue>{
        {"maps_directory", maps},
        {"state_file", maps + "/map.json"},   // on restart, resume from the last map and pose
        {"default_map", std::string("office")},
    }));
```

From another node:

```cpp
#include "srf/msgs/nav2_srv.hpp"
namespace nav2 = srf::msgs::nav2;

call_service<srf::msgs::String, srf::msgs::Bool>("map_catalog/set_slam_mode", srf::msgs::String{"mapping"});
// ... drive around building the map ...
nav2::SaveMapRequest save;
save.map_url = "warehouse";                // if empty, map_YYYYMMDD_HHMMSS
call_service<nav2::SaveMapRequest, nav2::SaveMapResponse>("map_catalog/save_map", save);
call_service<nav2::LoadMapRequest, nav2::LoadMapResponse>("map_catalog/load_map", nav2::LoadMapRequest{"warehouse"});
```

Start marker (`maps/warehouse/markers.yaml`):

```yaml
markers:
  - name: home
    kind: pose
    position: [1.25, 0.0, 0.0]
    yaw: 0
    properties: {role: start}
```

## Differences from ROS 2

- ROS 2 (nav2) has no dedicated node for listing and naming maps. This SRF-specific node uses nav2's `map_server`/`map_saver` services as is and adds the rule "a map = one folder (map + markers)" on top.
- Remembering the last map and pose in a file and resuming both the map choice and the initial pose on restart (`state_file`) is also SRF-specific.

## Caveats and limitations

- Service handlers proceed by calling other services synchronously on the caller's thread. Saving can take as long as map_saver's `save_map_timeout`.
- Service handlers (caller thread) and timers (node strand) both touch state. The list, name, status, and persistence state are mutex-protected, but some values such as `settle_until_` are written without protection (per the code).
- When the restored pose is announced as `initialpose` on map load, this node receives that message too, so `pose_source` soon changes to `initialpose` (semantically the same pose).
- Right after `save_map`, the map name changes so the saved `pose` is cleared; it is filled in again on the next pose tracking cycle.
- `delete_map` deletes the whole folder (no trash).

## Related docs

- [map_server](map_server.md) · [map_saver](map_saver.md) · [map_io](map_io.md) · [map_marker](map_marker.md)
- [cartographer](cartographer.md) — modes, initialpose covariance → search window
- [scheduler](scheduler.md) — another node with the same file persistence approach

## Source locations

- [`include/srf/nodes/map/map_catalog.hpp`](../../include/srf/nodes/map/map_catalog.hpp)
- [`src/nodes/map/map_catalog.cpp`](../../src/nodes/map/map_catalog.cpp)
- Tests: [`tests/test_map_marker.cpp`](../../tests/test_map_marker.cpp) (persistence and restore), [`tests/test_map_nodes.cpp`](../../tests/test_map_nodes.cpp)
