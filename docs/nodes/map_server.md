# map_server — serve a map file on the `map` topic

> **Summary**: Reads a yaml + PGM map file and publishes it on the `map` topic (latched); at runtime the `map_server/load_map` and `map_server/unload_map` services swap or remove it. Same role as nav2's `map_server`.

## When to use

- To feed a saved map to [cartographer](cartographer.md) (localization mode), nav2 costmaps, or viewers.
- To swap maps at runtime — though if you want to manage maps by name and also switch modes and handle markers, [map_catalog](map_catalog.md) calls these services for you.

## Flow diagram

```mermaid
flowchart LR
    F["maps_directory/…/map.yaml + .pgm"] --> MS[map_server]
    CALL["map_server/load_map<br/>map_server/unload_map"] --> MS
    MS -- "map (latched)" --> C[cartographer]
    MS -- "map (latched)" --> N[costmap · viewer · map_saver]
```

```mermaid
sequenceDiagram
    participant U as caller (map_catalog, etc.)
    participant M as map_server
    participant T as map topic (latched)
    U->>M: load_map {map_url: "office/map.yaml"}
    M->>M: resolve relative path against maps_directory
    alt file missing
        M-->>U: RESULT_MAP_DOES_NOT_EXIST (1)
    else format error
        M-->>U: RESULT_INVALID_MAP_DATA (2)
    else success
        M->>T: publish OccupancyGrid
        M-->>U: RESULT_SUCCESS (0)
    end
    U->>M: unload_map {}
    M->>T: publish empty map (0×0)
```

## How it works

1. **Startup**: if `yaml_filename` is not empty, the map is read and published at construction. On failure it only logs an error and the node still comes up.
2. **Path**: absolute paths are used as is; relative paths resolve to `maps_directory / url`.
3. **Read**: reads with [map_io](map_io.md)'s `load_map(path, frame_id, now())` and publishes on the `topic_name` topic with `QOS_LATCHED`. Because it is latched, nodes that subscribe later receive it too.
4. **Result codes**: file missing → 1, `MapIoError` → 2, any other exception → 255, success → 0.
5. **Unload**: `unload_map` publishes an empty 0×0 map (resolution 0.05) on the same topic. Subscribers treat size 0 as "no map".

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| Out | value of `topic_name` (default `map`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | Map |

### Services

| Name | Request → Response | Description |
|---|---|---|
| `<node_name>/load_map` (default `map_server/load_map`) | `nav2::LoadMapRequest{map_url}` → `nav2::LoadMapResponse{result}` | Read and publish a map |
| `<node_name>/unload_map` | `std_msgs/Empty` → `std_msgs/Empty` | Publish an empty map |

`LoadMapResponse` result values: `RESULT_SUCCESS=0`, `RESULT_MAP_DOES_NOT_EXIST=1`, `RESULT_INVALID_MAP_DATA=2`, `RESULT_INVALID_MAP_METADATA=3` (currently unused), `RESULT_UNDEFINED_FAILURE=255`.

### Parameters

| Name | Type | Default | Description |
|---|---|---|---|
| `yaml_filename` | string | `""` | Map to serve at startup (construction only) |
| `topic_name` | string | `"map"` | Topic to publish on |
| `frame_id` | string | `"map"` | Map `header.frame_id` |
| `maps_directory` | string | `""` | Base folder for relative paths |

## Example

```cpp
#include "srf/nodes/map/map_server.hpp"

nodes.push_back(std::make_unique<srf::nodes::MapServer>(
    context, "map_server",
    std::map<std::string, srf::ParamValue>{
        {"maps_directory", std::string("/home/robot/maps")},
        {"yaml_filename", std::string("office/map.yaml")},
    }));
```

Swapping the map from another node:

```cpp
#include "srf/msgs/nav2_srv.hpp"

const auto response = call_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
    "map_server/load_map", srf::msgs::nav2::LoadMapRequest{"lab/map.yaml"});
if (response.result != srf::msgs::nav2::LoadMapResponse::RESULT_SUCCESS) { /* ... */ }
```

You can also call it directly from C++: `server.load("lab/map.yaml")`, `server.unload()`.

## Differences from ROS 2

- Not a lifecycle node; it works as soon as it is created.
- There is a separate `unload_map` service (not in nav2) — it publishes an empty map latched to tell subscribers "no map".
- `maps_directory` sets the base for relative paths.
- There is no `map_metadata` topic.

## Caveats and limitations

- Service names follow the node name (`<node_name>/load_map`). If you rename the node, also change [map_catalog](map_catalog.md)'s `map_server` parameter.
- For map format constraints (trinary, P5), see [map_io](map_io.md).

## Related docs

- [map_io](map_io.md) · [map_saver](map_saver.md) · [map_catalog](map_catalog.md)
- [cartographer](cartographer.md)

## Source locations

- [`include/srf/nodes/map/map_server.hpp`](../../include/srf/nodes/map/map_server.hpp)
- [`src/nodes/map/map_server.cpp`](../../src/nodes/map/map_server.cpp)
- [`include/srf/msgs/nav2_srv.hpp`](../../include/srf/msgs/nav2_srv.hpp)
