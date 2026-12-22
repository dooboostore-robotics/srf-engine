# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `ServerGoalHandle::origin()`: the App that sent the goal (`net::message_origin().id` while `send_goal` is handled; `0` = sent inside this App). For a goal from another App it is the App on the connection that handed the request over, the same id as in `PeerNetwork::peers()`, so a server can drop goals whose sender went away.
- Link compression: `PeerNetworkOptions::compression_level` (default 5; 0 = off, 1–9 = zlib) and `compression_min_size`. On by default: measured on simulator topics level 5 and 9 shrink alike and 9 is slower; a 2D map goes to 10 %, a raw colour image to 48 %, a camera point cloud to 67 %, map_surface barely shrinks (frames that do not shrink go plain). Topic bodies are zlib-compressed on the wire (new frame type 9, QoS header left in clear) and restored byte-for-byte by the receiver (size and checksum verified, a failure drops the link). Negotiated through `pack=1` in the hello (a level-0 peer says `pack=0`), so peers that cannot unpack or have it off are sent plain frames; one compression is shared by every peer a frame fans out to.

- Read-only parameters (ROS 2 `ParameterDescriptor.read_only`): `Node::declare_parameter(name, default, descriptor, validator, on_change)` takes a `msgs::rcl_interfaces::ParameterDescriptor`. A read-only parameter is fixed once declared: `<node>/set_parameters` (and the node's own `set_parameter`) reject it with a reason, and `<node>/describe_parameters` now reports `read_only` and `description`. Use it for wiring set at startup (topic and frame names, plugin selectors, file paths); every other parameter should take effect when it is set.
- `msgs::PointCloud2` and `msgs::PointField` (`sensor_msgs/PointCloud2`), a wire topic type (Kind 21).
- Every `Node` publishes its own status on `diagnostics` (`node/<name>`: publishers, subscribers, services, clients, actions, parameter values) every `node_diagnostics_period` seconds (default 5, 0 = off); `Node::interfaces()`, `Node::diagnostic_status()`, `Node::record_interface()`. `ActionServer` / `ActionClient` take a `Node&` to show up there.
- `srf_engine::nodes::DiagnosticAggregator`: `diagnostics` → `diagnostics_agg` and `diagnostics_toplevel_state` (groups by name prefix, STALE after `stale_timeout`). `DiagnosticStatus` is a wire topic type (Kind 20).

### Removed

- `benchmarks/` (`srf_perf`, the ROS 2 comparison and its results), `docs/benchmarks.md` and the `SRF_BUILD_BENCH` option. Benchmarks come back once the engine is further along.

### Changed

- Built-in nodes apply parameter changes at runtime: the command muxes read `<input>.timeout` / `.priority` and `<lock>.timeout` / `.priority` when they decide; `controller_manager` `update_rate` and `diagnostic_aggregator` `period` rebuild their timers. Their topic lists, topic names, `hardware.*`, `controller_plugins`, `<controller>.type` / `.auto_activate`, and the controllers' joint lists, wheel joints, topic and action names are read-only.
- Passing a literal `{}` as the third argument of `declare_parameter` is now ambiguous (validator or descriptor); pass `nullptr` for "no validator".

- Node classes and their files end in `Node`: `TwistMux` → `TwistMuxNode`, `JointStateMux` → `JointStateMuxNode`, `Mux` → `MuxNode`, `DiagnosticAggregator` → `DiagnosticAggregatorNode`, `control::ControllerManager` → `control::ControllerManagerNode` (`nodes/twist_mux.hpp` → `nodes/twist_mux_node.hpp`, `control/controller_manager.hpp` → `control/controller_manager_node.hpp`, …). Node names, topics, services and parameters are unchanged.
- TF moved to [srf-tf](https://github.com/dooboostore-robotics/srf-tf) (`srf_tf::Buffer`, `TransformListener`, `TransformBroadcaster`, `StaticTransformBroadcaster`, `RobotStatePublisher`, `TfEcho`; were `srf_engine/tf/` and `srf_engine::nodes::`). `DiffDriveOdometry` and `Ekf` moved to [srf-localization](https://github.com/dooboostore-robotics/srf-localization). The math stays: `srf_engine/tf/math.hpp` → `srf_engine/math.hpp`, `srf_engine::tfmath` → `srf_engine::math`. `JOINT_STATES_TOPIC_NAME` and `ROBOT_DESCRIPTION_TOPIC_NAME` moved to `msgs.hpp`. `DiffDriveController` publishes its `tf` message directly. Topic names and wire formats are unchanged.
- `JointStateMux` has its own `src/nodes/joint_state_mux.cpp` (was inside `twist_mux.cpp`).
- The built-in service and action codecs moved from `src/msgs/` to `src/net/codecs/`, next to `topic_codec.cpp` (`codec_basic.cpp` → `basic.cpp`, …, `rpc_builtin.cpp` → `builtin.cpp`; `codec_util.hpp` keeps its name because srf-nav and srf-manipulation include it). Nothing in the API changes.
- Headers, namespace and CMake target renamed to `srf_engine`: `#include "srf_engine/..."`, `srf_engine::` (sub-namespaces `srf_engine::msgs`, `srf_engine::net`, `srf_engine::nodes`, ...) and `srf_engine::srf_engine` (were `srf/`, `srf::`, `srf::core`); the library target is `srf_engine` and the tests `srf_engine_tests` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Fixed

- `ResourceMonitor`: closing a terminal no longer deadlocks — the pty is closed before waiting for the shell (on macOS a dying shell blocks in exit until the pty's unread output drains, which stalled every timer and service). `terminal_idle_s` is now a node parameter. `serial.cpp` includes `<cstdint>` (failed to build with GCC).

### Added

- Which App sent it: `Context::id()` (random 64-bit, the topic frames' `origin`), `srf_engine::net::message_origin()` inside subscription callbacks and service handlers (`{id, name}`, 0 = this App), `PeerNetwork::peers()` (`{name, id, endpoint}`); hello now carries `id=`. `Context::Options::name` and `network.name` are one name (setting one sets the other). See docs/peer-network.md "Which App sent it".
- Core library split out of the srf repository as its own repository (`srf_core`, CMake target `srf::core`); depends only on the C++ standard library, pthread and zlib.
- ROS 2–style core API: `Context`, `App`, `Node`, topics with QoS, executor and strands, timers and simulated time, parameters, services, actions, TF, URDF, `srf::msgs`, logging and extensions.
- `Context::sensors()` and `Context::controls()`: every context owns a sensor manager and a ros2_control-style control manager that driver nodes register with.
- Peer networking: topics, services and parameters across processes and machines over TCP.
- POSIX serial port helpers (`srf_engine/util/serial.hpp`, `srf_engine::serial`) shared by the hardware drivers.
- Built-in nodes: Cartographer-style SLAM, map files (map_io) and map markers, EKF, diff-drive odometry, robot state publisher, twist mux, scheduler and resource monitor.
- Controllers: controller manager, diff-drive, forward command, joint state broadcaster and joint trajectory controllers.
- Unit tests (`srf_core_tests`) with a small test framework (`tests/test_framework.hpp`: `SRF_TEST`, `CHECK`, …) that the other srf repositories reuse.
- Benchmarks (`srf_perf`) with ROS 2 comparison scripts.

### Removed

- `ArmReset` and `Buzzer` services (`msgs::ArmResetRequest/Response`, `msgs::BuzzerRequest/Response`, wire names `srf_default_ws/srv/...` left over from an app): moved to srf-manipulation (`srf_manipulation::ArmResetRequest`, `srf_manipulation/srv/ArmReset_*`, registered by `srf_manipulation::register_codecs()`) and opencr-srf (`opencr_srf/buzzer.hpp`, `opencr_srf/srv/Buzzer_*`, `opencr_srf::register_buzzer_codecs()`). Old and new binaries cannot call these two services on each other.
- `ResourceMonitor` moved out to [srf-system-agent](https://github.com/dooboostore-robotics/srf-system-agent) and renamed `srf_system_agent::SystemAgent` (node `system_agent`, was `resource_monitor`; header `srf_system_agent/nodes/system_agent.hpp`), with its tests and doc. `ResourceSample` and `parse_resources` went with it (`srf_system_agent/resources.hpp`), and the viewer panels (Qt, web with the terminal, TUI) moved from srf-viz into its `viz/`. `system/*` services and topics are unchanged.
- Maps moved out to [srf-map](https://github.com/dooboostore-robotics/srf-map) (`srf_map::srf_map`): map_io (`load_map`, `save_map`, `MapIoError`) and the `MapMarker` node with its marker / zone helpers (now `srf_map::`, headers `srf_map/map_io.hpp` · `map_marker.hpp`), `test_map_io`, `test_map_marker` and their docs. The messages (`OccupancyGrid`, `MapMarker`, `MapZone`, `MapMarkers`) and their codecs stay here.
- SLAM moved out to [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer) (`srf_cartographer::srf_cartographer`): `Cartographer`, `ProbabilityGrid`, `ScanMatcher` and `Pose2` (now `srf_cartographer::`, headers `srf_cartographer/nodes/cartographer.hpp` · `probability_grid.hpp` · `scan_matcher.hpp`), `test_cartographer` and the cartographer doc. Node name, parameters, topics and TF are unchanged.
- The scheduler node moved out to [srf-scheduler](https://github.com/dooboostore-robotics/srf-scheduler) (`srf_scheduler::srf_scheduler`): `Scheduler` and `Cron` (now `srf_scheduler::`, headers `srf_scheduler/nodes/scheduler.hpp` · `cron.hpp`), `test_scheduler` and the scheduler doc. Service, topic and file formats are unchanged.
- Navigation moved out to [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (`srf::nav`): the Nav2-style stack (planner, controller, behavior and BT navigator servers, costmaps and their plugins), `Navigator`, `VelocitySmoother`, `CollisionMonitor`, their tests and docs, and the `srf_nav2_bench` benchmark.
- Arm planning moved out to [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) (`srf::manipulation`): the MoveIt-style nodes and plugins, `ArmServo` and `ArmChain`, their tests and docs.
- The nav2 messages (`srf/msgs/nav2_msgs.hpp`, `srf/msgs/nav2_srv.hpp`) and their wire codecs (navigate / compute-path actions, LoadMap / SaveMap / DeleteMap services) moved to srf-nav, and the moveit messages (`srf/msgs/moveit_msgs.hpp`) with the `move_action` codec to srf-manipulation; each library registers its codecs through `net::register_action_codec` / `net::register_rpc_codec`. Names and byte layout are unchanged, so older peers still talk to newer ones. `control_msgs` and `rcl_interfaces` stay in the engine.
- The map nodes `MapServer`, `MapSaver`, `MapCatalog` and the frontier explorer (`FrontierExplorer`, `explore` action) moved to srf-nav with their tests (`test_map_nodes`, `test_explore`, the map_catalog cases of `test_map_marker`) and docs. `map_io`, `MapMarker` and the generic messages (`OccupancyGrid`, `Path`, `MapMarkers`, …) stay in the engine.
