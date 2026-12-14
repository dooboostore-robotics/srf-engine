# map_marker — markers and zones on the map (one node, one message)

> **Summary**: Gathers **markers** (named 3D poses + size) and **zones** (polygon prisms, boxes, spheres) on the map into a single `srf_msgs/MapMarkers` message, publishes it on the `map_markers` topic (latched), and lets any node add, update, or delete entries via services at runtime. Saved and loaded together with `markers.yaml` in the map folder.

## When to use

- When you want to record **places to look up by name** on the map, such as "in front of the bin", "charger", or "start position", and use them in task logic.
- When you want **zone rules** such as "no entry to this aisle (keepout)" or "at most 0.12 m/s here (speed)" — the nav2 costmap's `keepout_filter` and `speed_filter` read this topic.
- When you want to share **short-lived markers** (`lifetime`, `persistent=false`), such as objects found by a camera, with other nodes.

An SRF-specific node that unifies what ROS 2 scatters across RViz Markers (drawing only), Nav2 costmap filters (mask images), collision_monitor polygons, and waypoint YAML.

![Map markers and zones (web Viz)](../images/map_markers.png)

## Flow diagram

```mermaid
flowchart LR
    W["web Viz panel · task logic · detection nodes"] -- "map_marker/upsert · remove · set" --> MM[map_marker]
    MC[map_catalog] -- "map_marker/load · save · clear" --> MM
    MM <--> F[("maps/map_name/markers.yaml")]
    MM -- "map_markers<br/>(srf_msgs/MapMarkers, latched)" --> CM["costmap keepout/speed filters"]
    MM -- "map_markers" --> V["viewer · bag · other nodes"]
```

Life of a marker:

```mermaid
stateDiagram-v2
    [*] --> InMemory: upsert (new name)
    InMemory --> InMemory: upsert (same name → overwrite)
    InMemory --> AlsoInFile: persistent=true, autosave, and a current file exists
    InMemory --> [*]: remove / clear / set
    InMemory --> [*]: lifetime seconds elapsed (checked every 0.5 s)
    AlsoInFile --> [*]: remove (file rewritten too)
```

## How it works

### Messages

```cpp
struct MapMarker {            // named pose
  std::string name;           // unique (inserting with the same name updates it)
  std::string kind;           // free-form string
  std::string frame_id = "map";
  std::string owner;          // responsible node (empty = created by a human)
  Pose pose;
  Vector3 scale;              // size (0 = point)
  std::vector<KeyValue> properties;  // free-form key-value (category=can, capacity=5, role=start …)
  double lifetime = 0.0;      // > 0: disappears after that time (s)
  bool persistent = true;     // false: not saved to file
};
struct MapZone {              // 3D region
  std::string name, kind, frame_id = "map", owner;
  std::string shape = "polygon";     // "polygon" | "box" | "sphere"
  std::vector<Point> polygon;        // polygon: floor polygon with 3+ points
  double min_z = 0.0, max_z = 0.0;   // polygon height range (both 0 = 2D, no height limit)
  Pose pose;                         // box/sphere center (box includes orientation)
  Vector3 size;                      // box: side lengths, sphere: x = radius
  std::vector<KeyValue> properties;
  double lifetime = 0.0;
  bool persistent = true;
};
struct MapMarkers { Header header; std::vector<MapMarker> markers; std::vector<MapZone> zones; };
```

`kind` is free-form, but the engine understands two zone kinds.

| Zone kind | Read by | Meaning |
|---|---|---|
| `keepout` | costmap `keepout_filter` | No entry |
| `speed` | costmap `speed_filter` → controller | At most `properties.speed_limit` (m/s) |

### Service behavior

- **`upsert`**: for each incoming marker or zone, **overwrites it if the name exists, otherwise adds it**. With `lifetime > 0` an expiry time is set; with 0 any expiry is cleared. If any entry is `persistent`, it autosaves.
- **`remove`**: deletes a list of names (comma- or newline-separated, surrounding whitespace ignored) from **both** markers and zones. Returns `true` if anything was deleted.
- **`set`**: clears everything, replaces it with the request contents, and autosaves (an empty list is written to the file too).
- **`clear`**: clears everything and **also detaches from the current file** (used when unloading a map). The file itself is not touched.
- **`load`**: reads that path, replaces the contents, and remembers it as the current file. **If the file doesn't exist, it succeeds with an empty list** (new map). Returns `false` on a format error.
- **`save`**: with an empty path, writes to the current file; if there is no current file either, returns `false`. The written path becomes the current file.
- **Autosave (`autosave`)**: when on and a current file exists, every insertion or deletion of a persistent entry is written to the file immediately. If no map has been loaded yet (no current file), entries stay in memory and are saved later when [map_catalog](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/map_catalog.md) saves the map.
- **Expiry**: every 0.5 s, entries whose `lifetime` has passed are removed.
- On every change, the full list is published latched with `header.frame_id = frame_id` and the current time.

### File format (`markers.yaml`)

```yaml
# srf map markers (map_marker). 단위: m, rad. 자세 = position + orientation[x,y,z,w]
markers:
  - name: bin_can
    kind: drop
    position: [7.6, 2.9, 0.1]      # two values (x, y) are fine too
    yaw: 0                          # or orientation: [x, y, z, w]
    scale: [0.3, 0.3, 0.5]
    properties: {category: can, capacity: 5}
zones:
  - name: walkway
    kind: keepout
    polygon: [[0, 7.2], [24, 7.2], [24, 8.2], [0, 8.2]]
    z: [0, 2.0]                     # optional: height range
  - name: near_mat
    kind: speed
    polygon: [[3, 3], [5, 3], [5, 5], [3, 5]]
    properties: {speed_limit: 0.12}
  - name: conveyor_space
    kind: info
    shape: box
    position: [13, 12, 1.2]
    size: [9.4, 0.8, 0.7]
```

- You can write it by hand. Unknown keys and top-level keys other than `markers`/`zones` are errors, and the message says which entry.
- Only persistent entries are saved, by writing to a temporary file and renaming it. `lifetime` is not saved. Orientation is written as `orientation: [x, y, z, w]`.
- The first line is the header comment the node writes on save (in Korean: "units: m, rad. pose = position + orientation[x,y,z,w]").

### Helper functions (for task logic and costmaps)

| Function | What it does |
|---|---|
| `find_marker(markers, name)` / `find_zone(markers, name)` | Look up by name (`nullptr` if absent) |
| `zones_at(markers, x, y, kind = "")` | Zones covering (x, y) (floor projection) |
| `zone_contains(zone, x, y, z = nullopt)` | Whether a point is inside a zone. Without `z`, uses the floor projection (2D) |
| `zone_footprint(zone)` | Floor projection polygon (box: convex hull of its 8 vertices; sphere: 24-gon) |
| `speed_limit_at(markers, x, y)` | Smallest `speed_limit` among covering `speed` zones |
| `marker_property(props, key)` / `marker_property_number(props, key)` | Read property values |
| `load_markers(path)` / `save_markers(m, path)` / `markers_to_yaml` / `markers_from_yaml` | File I/O |

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| Out | value of `topic_name` (default `map_markers`) | `srf_msgs/MapMarkers` | `QOS_LATCHED` | All current markers and zones |

### Services

| Name | Request → Response | Description |
|---|---|---|
| `<node_name>/upsert` | `MapMarkers` → `Bool` | Add or update |
| `<node_name>/remove` | `String` (names) → `Bool` | Delete |
| `<node_name>/set` | `MapMarkers` → `Bool` | Replace everything |
| `<node_name>/clear` | `Empty` → `Empty` | Clear everything + detach from file |
| `<node_name>/load` | `String` (path) → `Bool` | Read from file |
| `<node_name>/save` | `String` (path, empty = current file) → `Bool` | Write to file |

### Parameters

| Name | Type | Default | Description |
|---|---|---|---|
| `file` | string | `""` | `markers.yaml` to read at startup (if present, read it and make it the current file) |
| `topic_name` | string | `"map_markers"` | Topic to publish on |
| `frame_id` | string | `"map"` | `header.frame_id` of published messages |
| `autosave` | bool | `true` | Write to the current file immediately when persistent entries change |

## Example

Creating the node:

```cpp
#include "srf_engine/nodes/map/map_marker.hpp"
nodes.push_back(std::make_unique<srf_engine::nodes::MapMarker>(context));   // name "map_marker"
```

Posting a detection from another node as a 10-second temporary marker:

```cpp
srf_engine::msgs::MapMarkers update;
srf_engine::msgs::MapMarker can;
can.name = "can_1";
can.kind = "detected";
can.pose.position = {3.2, 1.1, 0.0};
can.pose.orientation.w = 1.0;
can.properties = {{"category", "can"}};
can.lifetime = 10.0;
can.persistent = false;
update.markers.push_back(can);
call_service<srf_engine::msgs::MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", update);
```

Subscribing and using it:

```cpp
subscribe<srf_engine::msgs::MapMarkers>("map_markers", [this](const srf_engine::msgs::MapMarkers& markers) {
  if (const auto* bin = srf_engine::nodes::find_marker(markers, "bin_can")) { goal_ = bin->pose; }
  if (auto limit = srf_engine::nodes::speed_limit_at(markers, x_, y_)) { max_speed_ = *limit; }
}, srf_engine::QOS_LATCHED);   // latched, so a late subscriber still gets the current list
```

Directly on the node object in the same process: `marker_node.upsert(update)`, `marker_node.remove({"can_1"})`, `marker_node.markers()`.

## Differences from ROS 2

- ROS 2 has no equivalent node. Display (RViz Markers), keepout and speed zones (Nav2 costmap filter mask images + `costmap_filter_info_server`), and waypoints (YAML) are replaced by **a single set of polygon data**. There is no need to draw separate mask images.
- Since it is a single latched topic, the network, bag recording, and the web viewer all see the same data.

## Caveats and limitations

- Keep names unique across markers and zones too. `remove` deletes the name from both.
- A marker's `frame_id` is only stored and published as is, never transformed. The helper functions assume points and zones are in the same frame.
- Services run on the caller's thread and the expiry timer on the node's strand; the internal list is protected by a mutex.
- An entry with `persistent=true` and `lifetime > 0` is also removed from the file when it expires.

## Related docs

- [map_catalog](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/map_catalog.md) — ties maps to marker files; `role=start` start marker
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) — costmap `keepout_filter` / `speed_filter`
- [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor.md) — real-time safety zones around the robot (separate from map zones)

## Source locations

- [`include/srf_engine/nodes/map/map_marker.hpp`](../../include/srf_engine/nodes/map/map_marker.hpp)
- [`src/nodes/map/map_marker.cpp`](../../src/nodes/map/map_marker.cpp)
- Messages: [`include/srf_engine/msgs.hpp`](../../include/srf_engine/msgs.hpp) (`MapMarker`, `MapZone`, `MapMarkers`)
- Tests: [`tests/test_map_marker.cpp`](../../tests/test_map_marker.cpp)
