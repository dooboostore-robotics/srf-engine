# map_saver — save the map from the `map` topic to files

> **Summary**: On a `map_saver/save_map` service call, takes one map from the `map` topic (latched) and saves it as yaml + PGM files. Same role as nav2's `map_saver_server`.

## When to use

- To keep a map built with [cartographer](cartographer.md) as files.
- To manage maps by name, use `save` on [map_catalog](map_catalog.md) — it calls this service internally and also saves markers and pose.

## Flow diagram

```mermaid
sequenceDiagram
    participant U as caller
    participant S as map_saver
    participant T as map topic (latched)
    participant F as files
    U->>S: save_map {map_topic, map_url, image_format, map_mode, thresh}
    alt not pgm/trinary
        S-->>U: result=false
    end
    S->>T: latched subscription (temporary)
    T-->>S: last map
    alt not received within save_map_timeout
        S-->>U: result=false
    else received
        S->>F: <path>.pgm + <path>.yaml (map_io::save_map)
        S-->>U: result=true
    end
```

## How it works

1. **Format check**: fails immediately unless `image_format` is `pgm` and `map_mode` is `trinary`.
2. **Get the map**: **briefly subscribes with latched QoS** to `map_topic` (`map` if empty). Because the topic is latched, the last published map arrives right away. Fails if nothing arrives within `save_map_timeout` seconds.
3. **Path**: strips a `.yaml` extension from `map_url` (`map` if empty). Absolute paths are used as is; relative paths become `maps_directory / url`.
4. **Thresholds**: uses the request's `free_thresh`/`occupied_thresh` if greater than 0, otherwise the parameter defaults.
5. **Write**: writes `<path>.pgm` and `<path>.yaml` with [map_io](map_io.md)'s `save_map` (creating the folder if needed).

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In (only during a request) | request's `map_topic` (default `map`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | Map to save |

### Services

| Name | Request → Response | Description |
|---|---|---|
| `<node_name>/save_map` (default `map_saver/save_map`) | `nav2::SaveMapRequest` → `nav2::SaveMapResponse{result}` | Save |

`SaveMapRequest` fields and defaults: `map_topic="map"`, `map_url="map"`, `image_format="pgm"`, `map_mode="trinary"`, `free_thresh=0.0`, `occupied_thresh=0.0` (0 means use the parameter default).

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `save_map_timeout` | double | `2.0` | > 0 | Time to wait for the map (s) |
| `free_thresh_default` | double | `0.196` | 0 < x < 1 | |
| `occupied_thresh_default` | double | `0.65` | 0 < x < 1 | |
| `maps_directory` | string | `""` | | Base for relative paths |

## Example

```cpp
#include "srf/msgs/nav2_srv.hpp"
#include "srf/nodes/map/map_saver.hpp"

nodes.push_back(std::make_unique<srf::nodes::MapSaver>(
    context, "map_saver", std::map<std::string, srf::ParamValue>{{"maps_directory", std::string("maps")}}));

// From another node
srf::msgs::nav2::SaveMapRequest request;
request.map_url = "office/map";   // → maps/office/map.yaml + map.pgm
const auto response = call_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
    "map_saver/save_map", request);
```

## Differences from ROS 2

- Saves only `pgm` + `trinary` (no `png`, `scale`, or `raw`).
- There is no command-line `map_saver_cli`; saving is only via the service (or C++ `saver.save(request)`).
- Not a lifecycle node.

## Caveats and limitations

- The service handler runs on the caller's thread and **blocks that thread** for up to `save_map_timeout` seconds until the map arrives.
- If you call `save()` from inside this node's own callback (same strand), the map callback waits behind it on the same strand and times out. Call it from another node or via the service.
- Each save creates and cancels a temporary subscription. Canceled subscription handles stay inside the node, so they accumulate slowly over very many saves.

## Related docs

- [map_io](map_io.md) · [map_server](map_server.md) · [map_catalog](map_catalog.md)

## Source locations

- [`include/srf/nodes/map/map_saver.hpp`](../../include/srf/nodes/map/map_saver.hpp)
- [`src/nodes/map/map_saver.cpp`](../../src/nodes/map/map_saver.cpp)
