# resource_monitor — machine resource status

Periodically publishes this machine's (and this process's) **CPU, RAM, swap, temperature, load, and GPU** on `diagnostics`. It works the same way sensors and robot status each publish to that topic, so the data shows up in viz's Diagnostics tab as is; the dedicated view is viz's `resources` plugin (web, TUI, Qt).

```cpp
#include "srf_engine/nodes/resource_monitor.hpp"
srf_engine::nodes::ResourceMonitor monitor(context, "diagnostics", /*period=*/1.0);
```

| | |
|---|---|
| Node name | `resource_monitor` |
| Publishes | `diagnostics` (DiagnosticArray) — entry name `Resources`, `hardware_id` = host name |
| Period | Constructor argument (default 1 s). GPU every 5th sample |
| Level | WARN: CPU ≥ 90 %, RAM ≥ 90 %, or temperature ≥ 80 °C. Message looks like `cpu 45% mem 62% 67C` |

## Values (`status.values`)

`cpu_percent` · `cpu_cores_percent` (`"12,40,…"`) · `process_cpu_percent` (one core = 100; exceeds 100 with multiple threads) · `process_rss_mb` · `mem_percent` · `mem_used_mb` · `mem_total_mb` · `swap_used_mb` · `swap_total_mb` · `load_avg` (`"1min 5min 15min"`) · `temperature_c` (highest thermal zone) · `gpu_name` · `gpu_percent` · `gpu_mem_used_mb` · `gpu_mem_total_mb` · `gpu_temperature_c`

Missing values have their key omitted (no swap, no GPU, …). The first sample has no previous CPU reading to compare against, so `cpu_*` is omitted.

## Reading side

`srf_engine::nodes::parse_resources(const msgs::DiagnosticArray&)` reads the `Resources` entry into a `ResourceSample` (shared by the TUI and Qt plugins; web reads the same keys in JS).

## Limitations

- **Linux only** — reads `/proc/stat`, `/proc/meminfo`, `/proc/self/*`, and `/sys/class/thermal`. On other OSes the values come out empty.
- **NVIDIA GPUs only** (spawns `nvidia-smi` and parses it). If the first attempt fails it never retries (restart if you plug in a GPU later).
- Raspberry Pi throttling status (`get_throttled`) is not read yet.
- In Qt Viz, `VizModel` keeps the last value per name, so the last value remains even after the node dies (web and TUI show "끊김" ("disconnected") after 4 s without data).
