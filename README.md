English · [한국어](README_KO.md)

# srf-engine — the SRF core library

The core of [SRF (Simple Robot Framework)](https://github.com/dooboostore-robotics/srf#readme): nodes, topics with QoS, the executor and per-node strands, timers, parameters, services, actions, URDF, messages, logging, diagnostics (every node reports its own status), the PeerNetwork that links processes and machines, and the built-in nodes (diagnostic aggregator). It is one static library, `srf_engine` (CMake target `srf_engine::srf_engine`), written in C++20 against **only the standard library + pthread** (zstd compresses topics between Apps, zlib depth images for the browser). TF ([srf-tf](https://github.com/dooboostore-robotics/srf-tf)), odometry and EKF ([srf-localization](https://github.com/dooboostore-robotics/srf-localization)), hardware control ([srf-control](https://github.com/dooboostore-robotics/srf-control)), navigation ([srf-nav](https://github.com/dooboostore-robotics/srf-nav)), arm planning ([srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)), the viewers, simulator, `srf` command, ROS 2 bridge and hardware drivers live in [their own repos](https://github.com/dooboostore-robotics/srf#the-srf-family) and build on top of this one.

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib and zstd — nothing else.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git && cd srf-engine
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The engine depends on nothing but the standard library, pthread, zlib and zstd, so nothing is downloaded. OpenCL is optional: when CMake finds it, the GPU device picker `srf_engine/compute/opencl_device.hpp` (cuda → gpu → mps) is built in and `SRF_ENGINE_HAS_OPENCL` is defined. Tests (`SRF_BUILD_TESTS`) are on because the engine is the top-level project. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_engine_tests` runs about 95 cases: topics, QoS, strands, timers, parameters, services, actions, networking).

### 6. Use it in your project

With CMake's FetchContent — nothing to clone by hand. A complete `CMakeLists.txt` for the [First node](#first-node) below as `main.cpp`:

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_engine)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_engine::srf_engine)
```

Or as a git submodule (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does — every srf library sits under `libs/`):

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
```

```cmake
add_subdirectory(libs/srf-engine)
target_link_libraries(my_robot PRIVATE srf_engine::srf_engine)
```

Add the engine before any other srf library: they all use the `srf_engine::srf_engine` that is already there instead of fetching their own. `GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **`Could NOT find ZLIB`** — install `zlib1g-dev` (Ubuntu). On macOS zlib comes with the Command Line Tools; run `xcode-select --install` again after a macOS update.
- **`Could not find ZSTD_LIBRARY`** (or `ZSTD_INCLUDE_DIR`) — install `libzstd-dev` (Ubuntu) / `zstd` (`brew install zstd`).
- **`No CMAKE_CXX_COMPILER could be found`** — the compiler is missing: `build-essential` (Ubuntu) or the Command Line Tools (macOS).
- **Strange errors after switching compilers or CMake versions** — the build directory caches them; configure into a new directory (`cmake -S . -B build2 …`) or delete `build/`.
- **Race detection** — see [Tests](#tests) for the ThreadSanitizer / AddressSanitizer builds.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## First node

```cpp
#include <atomic>
#include <chrono>
#include <csignal>
#include <thread>

#include "srf_engine/app.hpp"

class TalkerNode : public srf_engine::Node {
 public:
  explicit TalkerNode(srf_engine::Context& context) : Node(context, "talker") {
    rate_ = declare_parameter<double>("rate", 10.0, [](double hz) { return hz > 0.0; });
    chatter_ = create_publisher<srf_engine::msgs::String>("chatter");
    timer_ = create_timer(1.0 / rate_.value(), [this] {
      chatter_.publish(srf_engine::msgs::String{"hello " + std::to_string(count_++)});  // no lock needed for count_
    });
  }

 private:
  srf_engine::Parameter<double> rate_;
  srf_engine::Publisher<srf_engine::msgs::String> chatter_;
  srf_engine::Timer timer_;
  int count_ = 0;
};

std::atomic<bool> running{true};

int main() {
  std::signal(SIGINT, [](int) { running = false; });
  srf_engine::App app([](srf_engine::Context& context) {
    std::vector<std::unique_ptr<srf_engine::Node>> nodes;
    nodes.push_back(std::make_unique<TalkerNode>(context));
    return nodes;
  });
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}  // destroying app cleans up timers, subscriptions and the network
```

### Subscriptions · Services · TF (srf-tf)

```cpp
subscribe<srf_engine::msgs::LaserScan>("scan", [this](const auto& scan) { on_scan(scan); }, srf_engine::QOS_SENSOR_DATA);

create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
    "enable", [](const auto& request) { return srf_engine::msgs::SetBoolResponse{request.data, "ok"}; });

srf_tf::Buffer buffer;
srf_tf::TransformListener listener(buffer, *this);
const auto map_to_scan = buffer.lookup_transform("map", "base_scan");
```

### Logging

```cpp
logger().info("goal reached x=%.2f", x);
logger().warn_throttle(1.0, "battery low: %.1fV", v);   // at most once per second from this call site
logger().info_once("controller ready");                 // only the first time
```

Logs go both to the console (printed by a separate thread so the control loop is never blocked) and to the `rosout` topic, with file:line recorded. Because it is a topic, it gets recorded and can be watched remotely (`srf topic echo rosout` — see the [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md)). Messages from outside nodes (executor, timers, network, TF) use the same format via `srf_engine::system_log(level, "srf.net", ...)`.

## Execution model

```
Node A strand: [a1, a2, a3] ─┐
Node B strand: [b1]         ─┼─▶ Executor shared queue ─▶ N worker threads
Node C strand: [c1, c2]     ─┘
```

- The only threads are the single `Executor` worker pool (`Context::Options::executor_threads`; 0 means inline).
- Each node has one **serial strand (`Strand`)**. It is not a thread, just a queue and a flag. Only one task per node is on the shared queue at a time, so:
  - Subscription and timer callbacks within one node **never run concurrently** → node members need no locks.
  - Different nodes run **in parallel** on the same pool.
  - Waiting tasks sit in the strand and do not occupy a worker thread.
- Only callbacks that need parallelism bypass the strand with `CallbackGroup::Reentrant`. `TransformListener` does this (so a `lookup_transform(timeout)` inside a callback doesn't wait on its own TF updates).
- Inline mode: publishing to your own node from inside a callback does not re-enter; it runs right after the current callback finishes.
- Service handlers and action execution run outside the strand (on the calling thread / action worker). If they touch the same members as callbacks, you need a lock.

## Topics and QoS

| Profile | History | Use |
|---|---|---|
| `QOS_DEFAULT` | Last 10 | General topics |
| `QOS_SENSOR_DATA` | Last 5 | Sensors. Slow subscribers skip stale values |
| `QOS_COMMAND` | Last 1 | Values where only the latest matters |
| `QOS_CMD_VEL` | Last 1 | Velocity commands: only the latest, dropped once older than 0.3 s |
| `QOS_LATCHED` | Remembers last 1 | Values late subscribers must still receive, like maps and robot models |
| `QOS_TF` / `QOS_TF_STATIC` | Remembers 100 / 100 | Coordinate transforms |
| `QOS_PARAMETER_EVENTS` | Last 1000 | Parameter change events |
| `QOS_KEEP_ALL` | Never drops | Events that must not be lost (action status and results) |

- A topic's type is fixed to the first type used. Publishing or subscribing with a different type throws.
- For frequently published topics, use a `create_publisher<T>(topic, qos)` handle to avoid a name lookup on every publish.
- **Time limits** (ROS 2 `lifespan` · `deadline`, off by default): `qos.lifespan = 0.3` drops messages older than 0.3 s, also across PCs whose clocks differ; `qos.deadline = 0.2` tells you when nothing comes for 0.2 s ([details](docs/README.md#lifespan-and-deadline)).
- **Remapping** (ROS 2 `from:=to`): `options.remappings = {{"scan", "scan_front"}, {"cmd_vel", "cmd_vel_nav", "controller_server"}};` renames the topics, services and actions of all nodes, or of one node, without touching their code. The first matching rule wins and is applied once ([details](docs/README.md#remapping-names)).

## Multiple processes · Multiple machines (PeerNetwork)

Give it just `host` (the address to listen on) and `servers` (peers to connect to), and processes exchange topics, services, actions and parameters over TCP. Leave both empty to run local-only with no network.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot";
network.host = "0.0.0.0";            // listen on 9100
network.port = 9100;
network.add_server("192.168.0.12", 9100);
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive remote cmd_vel under another name

srf_engine::App app(create_nodes, network);
```

- **Only topics the peer subscribes to** are sent. If nobody is watching, nothing is even serialized.
- **Topics are compressed on the way, without loss** (zstd; point clouds and raw images are rearranged first and shrink to about half). The receiver gets the original bytes. `network.compression_level = 0` turns it off ([how, and what it costs](docs/peer-network.md#62b-compressed-peer-topic-type-9)).
- **QoS travels along.** Each frame carries the publisher's history depth, latch flag, lifespan, deadline and publishing time, and the receiver republishes with the same settings.
- **The send queue holds only as many messages per topic as the publisher's depth.** Commands send only the latest one, and `tf`, written by many publishers, never has one publisher overwrite another.
- Latched topics are remembered up to their depth and **resent to peers that join later** (all static transforms from every publisher).
- If a service is not local, the call is forwarded to a remote peer and the response is matched by `request_id` (default 5 s timeout). Actions and parameter services use the same connection.
- **Version check**: protocol versions are exchanged right after connecting; on a mismatch the connection is dropped with a clear message like "peer v1, local v2 — build both with the same srf version" (no silent misinterpretation).
- **Token authentication (optional)**: give an App a token (`network.token`, read from a file) and it handles only what is confirmed with that token — topics, subscriptions, services, actions, parameters, also through other Apps. Each App it talks to has its own (`add_server(host, port, token)`, `add_app(name, token)`). Leave it empty (the default) to connect without authentication. It is an HMAC-SHA256 challenge-response (fresh nonce per connection, constant-time comparison), so the token itself never goes over the network. **Traffic is not encrypted** (not TLS), and camera images and point clouds can still be forged by an App in the middle ([peer-network.md §5](docs/peer-network.md#5-security)).
- **Fleet-wide flooding** (`relay = true`, off by default): received topics are relayed to every subscribing peer except the sender (chain and star topologies). Even when connected in a loop (A–B–C–A), each frame carries the original publisher ID and sequence number, so **each message arrives exactly once**. Subscriptions, services and actions are routed through middle peers too, so in `A ← B ← C` the robot A sends each frame once, to B ([peer-network.md §9](docs/peer-network.md#9-spreading-across-the-fleet--relaying-and-loop-prevention)).
- **Several robots on one hub**: with `relay` on, `relay_filter = {"viz"}` in the App in the middle passes messages only to and from the listed Apps, so one robot's `cmd_vel` never drives another. `srf app run router --relay-filter viz` runs such an App by itself. An entry between slashes is a regular expression that must match the **whole** App name (`"/robot.*/"`; for a part of it, `"/.*viz.*/"`). The filter chooses routes, it is not security: Apps name themselves.
- **Auto-discovery**: a listening app announces its name and port on UDP 9099 every second (disable with `announce = false`). `srf app list` lists them, and the Apps behind them, and `--robot auto` attaches to the only robot found.
- **Large messages and commands**: to cut worst-case command latency while streaming a camera over a slow link like WiFi, enable two knobs together: `fragment_threshold = 128 * 1024` (split large frames into 64 KiB fragments interleaved with small frames) + `socket_send_buffer = 128 * 1024` (shrink the kernel send buffer). On a 100 Mbps link with a 10 fps camera, command round-trip p99 drops from 87 ms → 30 ms, at the cost of the median going from 0.15 ms → 19 ms. Enabling fragmentation alone gives no benefit and only slows large-message round-trips (Linux 1 MiB 1.7 → 2.5 ms), so **both are off by default**.
- To send and record your own message type over the network, register it once with `srf_engine::net::register_topic_type<T>(kind, encode, decode)` ([example](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md#recording-your-own-message-types)).

**How peers find each other, connect, validate, send and flood** — down to the byte-level message layout, with diagrams: [**peer networking docs**](docs/peer-network.md).

## Map markers · Zones (map_marker)

In ROS 2, "what is where on the map" is scattered across RViz Markers (drawing only), Nav2 costmap filters (keepout/speed mask images), collision_monitor (polygons) and waypoints (YAML). SRF gathers it into **one node and one message** (`srf_msgs/MapMarkers`). The message is in this library; the `map_marker` node and the helpers below are in [srf-map](https://github.com/dooboostore-robotics/srf-map).

- **Markers**: a named 3D pose + size (work positions, in front of a bin, approach poses, detected items …)
- **Zones**: `polygon` (polygonal prism; 2D if no height is given) · `box` (3D box, with orientation) · `sphere`
- **Free-form info**: `properties` key-value pairs (e.g. `speed_limit=0.15`, `category=can`, `capacity=5`). The engine understands zone kinds `keepout` (blocked by the costmap `keepout_filter`) and `speed` (`speed_filter` publishes `speed_limit` and the controller obeys it)
- **Delivered on a topic**: `map_markers` (latched — late joiners get the current list, over the network, in bags and on the web alike)
- **Read · create · update · delete**: the topic (read) plus the `map_marker/upsert` (create/update; same name updates), `remove`, `set` and `clear` services — callable by any node at runtime. Markers disappear after `lifetime` (seconds), and `persistent=false` markers are not saved (transient markers such as detection results)
- **Tied to the map**: `maps/<map>/markers.yaml` — when `map_catalog` loads a map it loads the markers too, saves them along with the map, and clears them when the map is unloaded or deleted. Edits made after a map is loaded are **saved straight to that map's folder** (`autosave`, on by default)
- **[Web viewer](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web.md)** "지도 마커 · 구역" (Map markers · Zones) panel: click the map to place markers, draw polygon, box and sphere zones, edit info, delete, and save to the map. They are drawn in both the 2D and 3D views, and in Displays the **Map markers / Map zones layers toggle independently** (a plugin overlay registered with `host.addOverlay({key, label, ...})` gets its own Displays entry automatically)

![Map markers and zones (web Viz)](docs/images/map_markers.png)

```yaml
# maps/<map>/markers.yaml (can be written by hand)
markers:
  - name: bin_can
    kind: drop
    position: [7.6, 2.9, 0.1]
    yaw: 0
    properties: {category: can, capacity: 5}
zones:
  - name: walkway
    kind: keepout
    polygon: [[0, 7.2], [24, 7.2], [24, 8.2], [0, 8.2]]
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

```cpp
// In task logic: find a position by name, and which zone you are in
#include "srf_map/nodes/map_marker_node.hpp"   // srf-map
const auto* bin = srf_map::find_marker(markers, "bin_can");
auto zones = srf_map::zones_at(markers, x, y);             // zones covering the current position
bool inside = srf_map::zone_contains(zone, x, y, z);       // 3D test (without z, projected onto the floor)
```

## What's included

Headers are under [`include/srf_engine/`](include/srf_engine/), implementations under [`src/`](src/) with the same layout.

| Directory | Contents | Docs |
|---|---|---|
| `include/srf_engine/` · `src/` | Core `srf_engine`: Node/Context, topics + QoS, executor, timers, parameters, services, actions, math, URDF, messages, PointCloud2 / PLY helpers (`cloud_io`), PeerNetwork | [Engine guide](docs/README.md) · [Peer networking](docs/peer-network.md) |
| [`nodes/`](include/srf_engine/nodes/) | diagnostic_aggregator | [Built-in nodes](docs/nodes/README.md) |

Hardware control, navigation and arm planning are separate libraries that build on `srf_engine::srf_engine` (headers under `srf_control/`, `srf_nav/` and `srf_manipulation/`):

| Repo | Provides | CMake target |
|---|---|---|
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | ros2_control-style hardware control: `Control` (hardware interface), `ControlManager` (read / write loop), `ControllerManagerNode`, joint state broadcaster, trajectory, forward command and diff drive controllers | `srf_control::srf_control` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | Nav2-style stack (`BtNavigatorNode`, `PlannerServerNode`, `ControllerServerNode`, `BehaviorServerNode`, `CostmapNode`, planner and controller plugins), `NavigatorNode`, `VelocitySmootherNode`, `CollisionMonitorNode`, `FrontierExplorerNode`, the nav2 messages and their wire codecs | `srf_nav::srf_nav` |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | MoveIt-style arm planning (`MoveGroupNode`, `MoveItPlannerNode`, `MoveItExecutorNode`, kinematics / planner / controller-manager plugins), `ArmServoNode`, `ArmChain`, the moveit messages and their wire codec | `srf_manipulation::srf_manipulation` |

Each library owns its messages (`srf_nav/msgs.hpp`, `srf_map/map_srv.hpp`, `srf_manipulation/msgs.hpp`) and registers their wire codecs with the engine's registry (`net::register_action_codec` / `net::register_rpc_codec`) itself, so the engine carries no navigation or arm types. The engine keeps the generic action plumbing, `control_msgs` (`follow_joint_trajectory`), `controller_manager_msgs` and `rcl_interfaces`.

### Extensions — bridges, recording

Pass a list of extensions to `srf_engine::App` and it calls `start` before the nodes, `ready` after the nodes are created, and `shutdown` before the nodes on exit. The engine knows only the `srf_engine::Extension` interface; external libraries appear only in the implementations, which live in other repos.

```cpp
srf_engine::App app(create_nodes, options,
             srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(),      // connect to ROS 2
                             std::make_unique<srf::bag::Recorder>(bag)));    // record
```

- ROS 2 bridge: [ros2-bridge-srf](https://github.com/dooboostore-robotics/ros2-bridge-srf#readme)
- Record & replay (`srf::bag`): [srf bag](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md)

### Extending

Algorithms plug in as **virtual base class + derived class + name→factory registration**. Plugins receive the parent `Node&` and use only its parameters, topics and TF, never server internals.

| Area | Base | Built-in implementations |
|---|---|---|
| Local controller ([srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | `NavControllerPlugin` | Pure Pursuit, DWB, MPPI, Rotation Shim |
| Global planner ([srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | `NavPlannerPlugin` | Navfn, Theta*, Smac 2D, Smac Hybrid |
| Hardware ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | `Control` | (implemented by your project) |
| Controller ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | `Controller` | Joint state, trajectory, forward command, diff drive |
| Arm kinematics / planning / execution ([srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)) | `MoveItKinematicsPlugin` / `MoveItPlannerPlugin` / `MoveItControllerManagerPlugin` | ArmChain / Cartesian·JointSpace / Simple |

Viewer panels plug in on the [srf-viz](https://github.com/dooboostore-robotics/srf-viz#readme) side: Qt via `VizPluginRegistry`, web via `VizWebPluginRegistry` + `www/plugins/*.js`.

### Hardware drivers

Device drivers live in their own repos. Each ships the device (behind an interface a simulator can implement), the srf sensor / control node that publishes it, unit tests and docs. Add one as a submodule next to srf-engine, `add_subdirectory` it after the engine, and link its target.

| Repo | Hardware | Provides |
|---|---|---|
| [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | Intel RealSense D400 (D435) | `RealSenseNode` · `RealSenseDevice` (librealsense2) · `RealSenseSensor` (color / depth `Image`, diagnostics) · depth→color alignment |
| [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) | ROBOTIS LDS-03 2D lidar | `Lds03Node` · `Lds03Device` · `Lds03Sensor` (`LaserScan`) |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) | ROBOTIS OpenCR 1.0 (TurtleBot3 + OpenMANIPULATOR-X) | `OpenCrNode` · `OpenCrSerial` · `OpenCrControl` (wheel + arm interfaces) · `OpenCrImu` (`Imu`) · board firmware |

Drivers share [`srf_engine/hardware/hardware.hpp`](include/srf_engine/hardware/hardware.hpp) (device lifecycle) and [`srf_engine/util/serial.hpp`](include/srf_engine/util/serial.hpp) (POSIX serial helpers, `srf_engine::serial`).


## Tests

Beyond `ctest` ([Getting started › 5](#5-test)):

```bash
cmake -S . -B build-tsan -DSRF_SANITIZE=thread && cmake --build build-tsan --target srf_engine_tests   # race detection (address,undefined also available)
SRF_TEST_FILTER=concurrency ./build/srf_engine_tests   # run only the tests whose name contains "concurrency" (TSan build recommended)
```

Tests run without a test framework, using a single [`tests/test_framework.hpp`](tests/test_framework.hpp). Coverage spans topics, QoS, strands, timers, parameters, URDF, services, actions, networking and the built-in nodes.

## Layout

```
include/srf_engine/   public headers (namespace srf_engine) — app, node, topic, qos, executor, msgs, net, nodes, util …
src/           implementation, mirroring include/srf_engine/
tests/         srf_engine_tests (test_framework.hpp, one test_*.cpp per area)
docs/          the engine guide, built-in nodes, peer networking
```

## Documentation

| Document | Contents |
|---|---|
| [Engine guide](docs/README.md) | Context · Node · Topics and QoS · Executor and per-node strands · Timers · Parameters · Services · Actions · math · URDF · Messages · Logging · Extensions · Utilities |
| [**Peer networking (PeerNetwork)**](docs/peer-network.md) | Robot to robot, process to process: discovery · connection lifecycle · security · byte-level message layout · send scheduling · fleet-wide flooding and loop prevention · services and actions · validation · comparison with ROS 2 |
| [**Clocks of several PCs**](docs/clock-sync.md) | How far apart the clocks of the PCs are, and setting them with chrony without Internet |

### Built-in nodes

| Area | Documents |
|---|---|
| Full list | [Built-in nodes at a glance](docs/nodes/README.md) |
| Localization · Maps | in [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer): [cartographer (SLAM)](https://github.com/dooboostore-robotics/srf-cartographer#readme) · in [srf-localization](https://github.com/dooboostore-robotics/srf-localization): [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf.md) · [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) · in [srf-map](https://github.com/dooboostore-robotics/srf-map): [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md) · [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver.md) · [map_catalog (persists last map and pose)](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) · [map_marker (markers and zones)](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md) · [map_io](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_io.md) |
| Exploration · Driving | [diagnostic_aggregator](docs/nodes/diagnostic_aggregator.md) · in [srf-mux](https://github.com/dooboostore-robotics/srf-mux): [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux.md) · in srf-nav: [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer.md) · [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator.md) · [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother.md) · [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor.md) |
| Navigation (Nav2, in [srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | [Overview](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) · [bt_navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/bt_navigator.md) · [planner_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/planner_server.md) · [controller_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/controller_server.md) · [behavior_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/behavior_server.md) · [costmap](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/costmap.md) · [Local controllers](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/controllers.md) · [Global planners](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/planners.md) |
| Arm (MoveIt, in [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)) | [Overview](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README.md) · [move_group](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/move_group.md) · [Planners](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/planners.md) · [Kinematics](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/kinematics.md) · [Controllers](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/controllers.md) |
| Hardware control ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | [Overview (Control · ControllerManagerNode)](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) · [joint_state_broadcaster](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/joint_state_broadcaster.md) · [Built-in controllers (trajectory · forward command · diff drive)](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md#built-in-controllers-builtin_controllers) |
| Robot model · TF (in [srf-tf](https://github.com/dooboostore-robotics/srf-tf)) | [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher.md) · [tf_echo](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/tf_echo.md) |
| Scheduling (in [srf-scheduler](https://github.com/dooboostore-robotics/srf-scheduler)) | [scheduler (crontab · persistence · per-run logs)](https://github.com/dooboostore-robotics/srf-scheduler#readme) |
| System (in [srf-system-agent](https://github.com/dooboostore-robotics/srf-system-agent)) | [system_agent (machine status · commands · terminal)](https://github.com/dooboostore-robotics/srf-system-agent#readme) |

## License

[MIT](LICENSE)
