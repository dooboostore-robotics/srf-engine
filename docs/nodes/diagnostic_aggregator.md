English · [한국어](diagnostic_aggregator_KO.md)

# diagnostic_aggregator — gather diagnostics into one view

> **Summary**: Collects every status on `diagnostics` (one per node from the Node base class, plus driver and system statuses), groups them, marks the ones that stopped updating as **STALE**, and publishes `diagnostics_agg` (the whole picture) and `diagnostics_toplevel_state` (the single worst level). Same role as ROS `diagnostic_aggregator`.

## When to use

- When a viewer, a mission or a watchdog wants **one** message that says "is the robot healthy?" instead of following every node.
- When you want to notice a node or a device that **went silent** (its last status stays, as STALE).

## Flow diagram

```mermaid
flowchart LR
    N["every Node<br/>node/&lt;name&gt; (5 s)"] -- diagnostics --> A[diagnostic_aggregator]
    D["drivers · system_agent<br/>(opencr, lds03, …)"] -- diagnostics --> A
    A -- "diagnostics_agg<br/>(DiagnosticArray, period)" --> V[viewers · missions]
    A -- "diagnostics_toplevel_state<br/>(DiagnosticStatus)" --> W[watchdog]
```

## How it works

1. Every `DiagnosticStatus` on `diagnostics` is kept by its `name` (the latest wins) with the time it arrived.
2. Every `period` seconds:
   - an item older than `stale_timeout` gets level **3 (STALE)** — it is not removed, so a stopped node stays visible (a node whose diagnostics were [switched off](../README.md#switching-topics-off-and-on) says so once and is forgotten instead, and so does a node or App that ends normally);
   - each item goes into the first group in `analyzers` whose prefix its name starts with, otherwise `Other`;
   - `diagnostics_agg` = for each group a summary `/<group>` (worst level of its items, message OK / Warning / Error / Stale) followed by the items renamed `/<group>/<original name>`;
   - `diagnostics_toplevel_state` = `toplevel_state` with the worst level of all (STALE counts as worse than ERROR).

## Parameters

| Name | Default | Description |
|---|---|---|
| `period` | `1.0` | Seconds between `diagnostics_agg` / `diagnostics_toplevel_state`, above 0. A change at runtime takes effect at once |
| `stale_timeout` | `15.0` | Seconds without an update before an item is STALE, above 0 (node statuses come every 5 s) |
| `analyzers` | `["Nodes=node/"]` | `<group>=<name prefix>` entries, first match wins; no match → `Other` |
| `enable_diagnostics_agg` · `enable_diagnostics_toplevel_state` | `true` | Publish that topic. With both off nothing is computed |

## Per-node status (Node base class)

Every `srf_engine::Node` publishes its own status on `diagnostics` every `node_diagnostics_period` seconds (parameter, default 5.0, 0 turns it off):

| Field | Value |
|---|---|
| `name` | `node/<node name>` |
| `hardware_id` | the App name (`Context::name()`) |
| `message` | counts, e.g. `publisher 3 · service 5 · subscriber 2` |
| `level` | 0; 1 (WARN) while a `deadline` is missed or does not match, or a `lifespan` cannot be kept because the age is unknown |
| `values` | `<kind>/<topic or service>` → message type, for kind `publisher` · `subscriber` · `service` · `client` · `action_server` · `action_client`; `qos/<topic>` → what a subscription received, dropped and missed; `qos/publish/<topic>` → missed deadlines of a publisher; then `param/<name>` → current value |

The base class records them as the node calls `publish` / `create_publisher` / `subscribe` / `create_service` / `call_service`. Actions show up when they are created with the node: `ActionServer<…>(*this, name, …)` / `ActionClient<…>(*this, name)` (the `Context&` constructors still work, without the entry). `node.interfaces()` and `node.diagnostic_status()` give the same data in code.

## Usage

```cpp
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"

auto aggregator = std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context);  // name "diagnostic_aggregator"
```

## Related

- [Built-in nodes](README.md)

## Source

- [`include/srf_engine/nodes/diagnostic_aggregator_node.hpp`](../../include/srf_engine/nodes/diagnostic_aggregator_node.hpp)
- [`src/nodes/diagnostic_aggregator_node.cpp`](../../src/nodes/diagnostic_aggregator_node.cpp)
- [`src/node.cpp`](../../src/node.cpp) (per-node status)
