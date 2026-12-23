# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `write_ply` / `read_ply` hold faces next to the points (`PlyMesh`, filled faces marked), and `keyframe_cloud_io.hpp` reads and writes `keyframe_clouds.bin`, the clouds and sensor poses of a map's keyframes. `ply_has_faces` reads only the header. Constant `MAP_MESH_LOADED_TOPIC_NAME`, `msgs::nvblox_msgs::split_mesh`.
- Giving a number or bool to a text parameter now says how to fix it: `… — 글이니 따옴표로 감싼다: '0.15'` (quote it in yaml).
- Every topic a node publishes can be switched off and on while it runs, with a bool parameter of that node (`enable_<topic>`, `publish_tf`) through the standard `<node>/set_parameters`. `Node::switch_topic` sets its name, first value and behaviour, `Node::publishes` lets a node skip work, and `topic_detail` reports the parameter and state.
- An App with a token handles only what is confirmed with that token, end to end: topics, subscriptions, services, actions and parameters, also through Apps in the middle, which can no longer change, forge or repeat them. Apps that talk to it get its token with `add_server` or, behind other Apps, `add_app(name, token)` / `network.apps`. Not covered yet: forged `Image` and `PointCloud2`; nothing is encrypted ([docs/peer-network.md](docs/peer-network.md#5-security)).
- Each server has its own token: `add_server(host, port, token)`. `AppConfig` reads a `network` section with `token_file` and `servers`, and `net::read_token_file` / `net::token_argument` read tokens from files.
- `Publisher::get_subscription_count()`: subscriptions in this App plus the other Apps that subscribe, so a node can skip costly work nobody receives.
- `nvblox_msgs::Mesh` (a colored mesh in blocks, as in isaac_ros_nvblox, plus `seq`), a wire topic type (Kind 24), and `nvblox_msgs::make_mesh`, which splits a whole mesh into blocks. `msgs::Point32`, `msgs::ColorRGBA`.
- `msgs::CameraInfo` and `msgs::RegionOfInterest` (`sensor_msgs`, fields as in ROS 2), a wire topic type (Kind 23).
- `msgs::NavSatFix` and `msgs::NavSatStatus` (`sensor_msgs`, fields and constants as in ROS 2), a wire topic type (Kind 22). An unknown altitude is NaN, and `null` in JSON.
- `GoalStatus::Unknown`: a client waiting for an action result is released when the App that took the goal is no longer reachable, instead of waiting forever; send a new goal after the reconnect. `SendGoalResponse` carries the server's App id. `TopicRegistry::on_origin_gone` tells when an App is gone.
- `net::message_origin()` works while an action goal is executed: `{id, name}` of the App that sent the goal. `ServerGoalHandle::origin()` is the same id, kept with the goal (`0` = sent inside this App).
- `PeerNetworkOptions::relay_filter`: with `relay` on, pass topics, subscriptions, services and actions on only when the sending or the receiving App is in the list (`{"viz"}`: robots reach the viewer but not each other). Judged by the first sender and the final receiver, so it also works through several relaying Apps. An entry between slashes is a regular expression for the whole App name (`"/robot.*/"`).
- One text for choosing an App — `name`, `name#id`, `#id` — read by `net::parse_app` and written by `net::app_tag`. An id that fits several Apps is refused with the candidates.
- Publishing to a chosen App reaches Apps behind a relay, not only direct peers.
- Topic details, the content of `ros2 topic info -v`: `net::topic_detail(context, topic)` lists every publisher and subscription of a topic in this App and all Apps it can reach, with node name, QoS and, for subscriptions, what that App counted (received, dropped by a full queue, dropped by lifespan, age, missed and incompatible deadlines). Each App is asked through its `srf/apps/<id>` service, only when called. `TopicRegistry::endpoints()` gives this App's own.
- `QOS_CMD_VEL`: the QoS of velocity commands (keep last 1, lifespan 0.3 s), so commands held up by a blocked Wi-Fi are not executed when it recovers.
- QoS `lifespan` and `deadline` (seconds, ROS 2 meaning, off by default): expired messages are not given to callbacks — the queue, the latched history and the network count, and the age is corrected by the measured clock offset — and a missed interval calls `on_deadline_missed` on the `Subscription` or `Publisher`. Offered / requested deadlines must match as in ROS 2, and the log says why when they don't. Counts and the age of the last message: `Subscription::stats()`, `TopicInfo::stats`, `qos/<topic>` in node diagnostics. Publishing and receiving a message costs about 35 ns more.
- Clock offsets between PCs: every link measures how far the other App's system clock is from this one (NTP's four times, best sample of the last minute), relayed Apps included: `PeerNetwork::clocks()`, `network/clock` on `diagnostics`, `clocks` in `srf/apps`. Warns beyond `PeerNetworkOptions::clock_warn_sec` (default 50 ms); it never sets a clock — [docs/clock-sync.md](docs/clock-sync.md) shows how with chrony. Peer protocol v10: build all Apps from the same version.
- Name remapping (ROS 2 `from:=to`): `Context::Options::remappings` (`{from, to, node}`) renames the topics, services and actions nodes use, for every node or for one. The first matching rule wins and is applied once; rules no node used are logged by `App` (`Context::unused_remappings()`). `Node::resolve_name(name)` gives the resolved name to code that goes around the node.
- Link compression, lossless and on by default: `PeerNetworkOptions::compression_level` (zstd level, default 1; 0 = off) and `compression_min_size`. Point clouds and raw images are rearranged first, so they get smaller than with zlib 5 (a real D435 cloud to 53 %, depth to 41 %, colour to 54 %) in a tenth of the time. JPEG images are left alone. One compression is shared by every peer a frame goes to, an App in the middle passes it on without unpacking, and a broken frame is dropped without closing the link ([format and measurements](docs/peer-network.md#62b-compressed-peer-topic-type-9)). **New dependency: zstd** (`libzstd-dev`, `brew install zstd`).

- Read-only parameters (ROS 2 `ParameterDescriptor.read_only`): `Node::declare_parameter(name, default, descriptor, validator, on_change)` takes a `msgs::rcl_interfaces::ParameterDescriptor`. A read-only parameter is fixed once declared: `<node>/set_parameters` (and the node's own `set_parameter`) reject it with a reason, and `<node>/describe_parameters` now reports `read_only` and `description`. Use it for wiring set at startup (topic and frame names, plugin selectors, file paths); every other parameter should take effect when it is set.
- `msgs::PointCloud2` and `msgs::PointField` (`sensor_msgs/PointCloud2`), a wire topic type (Kind 21).
- Every `Node` publishes its own status on `diagnostics` (`node/<name>`: publishers, subscribers, services, clients, actions, parameter values) every `node_diagnostics_period` seconds (default 5, 0 = off); `Node::interfaces()`, `Node::diagnostic_status()`, `Node::record_interface()`. `ActionServer` / `ActionClient` take a `Node&` to show up there.
- `srf_engine::nodes::DiagnosticAggregator`: `diagnostics` → `diagnostics_agg` and `diagnostics_toplevel_state` (groups by name prefix, STALE after `stale_timeout`). `DiagnosticStatus` is a wire topic type (Kind 20).

### Removed

- Hardware control moved out to [srf-control](https://github.com/dooboostore-robotics/srf-control) (`srf_control::srf_control`): `Control`, `ControlManager`, `ControllerManagerNode` and the built-in controllers (now `srf_control::`, headers `srf_control/`), their tests and docs. Node names, topics, services and parameters are unchanged. `Context::controls()` is gone: an app creates a `srf_control::ControlManager` and hands it to its hardware nodes. The controller manager's service messages stay here as `srf_engine::msgs::controller_manager_msgs` (`msgs/controller_manager_msgs.hpp`, were `srf_engine::control::`); the bytes on the wire are the same.
- The command muxes moved out to [srf-mux](https://github.com/dooboostore-robotics/srf-mux) (`srf_mux::srf_mux`): `TwistMuxNode`, `JointStateMuxNode` and their base `MuxNode` (now `srf_mux::`, headers `srf_mux/nodes/`), their tests and the twist_mux doc. Node names, topics and parameters are unchanged.
- `benchmarks/` (`srf_perf`, the ROS 2 comparison and its results), `docs/benchmarks.md` and the `SRF_BUILD_BENCH` option. Benchmarks come back once the engine is further along.

### Changed

- `PeerNetworkOptions::token` is this App's own. It is no longer used for servers this App connects to: give each its own.
- `DiffDriveController` publishes `odom` and `tf` through switches (`<controller>.enable_odom`, `<controller>.publish_tf`).
- `to_json` of the built-in message types follows the message definition: a byte array is `"data": "<921600 bytes>"` (was `data_bytes`), `Odometry` has `pose.pose` / `twist.twist` with their covariances, and `Imu` covariances, `PointCloud2` `fields`, `row_step`, `is_bigendian`, `is_dense` and `map_load_time` are no longer missing. `net::json_bytes(size)` writes a byte array for user types.
- `PeerNetworkOptions::relay` is off by default. An App that joins others (`srf app run router`, a viewer other Apps connect to) sets it.
- Tokens have at least 32 characters.
- Peer protocol v13: build all Apps from the same version. Beacons carry the App id, subscriptions name the subscribing App, requests name the calling App.
- `relay = false` now also stops services, actions and parameters between the Apps connected to this one (they used to pass). What tells Apps apart (`srf/apps`, `srf/apps/<id>`, names, clock offsets) always passes, now including the `srf/apps` topic.
- `message_origin()` in a service handler is the App that made the call, not the peer that forwarded it.
- An App name containing `#` is refused.
- Topics created after connecting are announced within 2 s, also beyond relaying Apps.
- Built-in nodes apply parameter changes at runtime: the command muxes read `<input>.timeout` / `.priority` and `<lock>.timeout` / `.priority` when they decide; `controller_manager` `update_rate` and `diagnostic_aggregator` `period` rebuild their timers. Their topic lists, topic names, `hardware.*`, `controller_plugins`, `<controller>.type` / `.auto_activate`, and the controllers' joint lists, wheel joints, topic and action names are read-only.
- Passing a literal `{}` as the third argument of `declare_parameter` is now ambiguous (validator or descriptor); pass `nullptr` for "no validator".

- Node classes and their files end in `Node`: `TwistMux` → `TwistMuxNode`, `JointStateMux` → `JointStateMuxNode`, `Mux` → `MuxNode`, `DiagnosticAggregator` → `DiagnosticAggregatorNode`, `control::ControllerManager` → `control::ControllerManagerNode` (`nodes/twist_mux.hpp` → `nodes/twist_mux_node.hpp`, `control/controller_manager.hpp` → `control/controller_manager_node.hpp`, …). Node names, topics, services and parameters are unchanged.
- TF moved to [srf-tf](https://github.com/dooboostore-robotics/srf-tf) (`srf_tf::Buffer`, `TransformListener`, `TransformBroadcaster`, `StaticTransformBroadcaster`, `RobotStatePublisher`, `TfEcho`; were `srf_engine/tf/` and `srf_engine::nodes::`). `DiffDriveOdometry` and `Ekf` moved to [srf-localization](https://github.com/dooboostore-robotics/srf-localization). The math stays: `srf_engine/tf/math.hpp` → `srf_engine/math.hpp`, `srf_engine::tfmath` → `srf_engine::math`. `JOINT_STATES_TOPIC_NAME` and `ROBOT_DESCRIPTION_TOPIC_NAME` moved to `msgs.hpp`. `DiffDriveController` publishes its `tf` message directly. Topic names and wire formats are unchanged.
- `JointStateMux` has its own `src/nodes/joint_state_mux.cpp` (was inside `twist_mux.cpp`).
- The built-in service and action codecs moved from `src/msgs/` to `src/net/codecs/`, next to `topic_codec.cpp` (`codec_basic.cpp` → `basic.cpp`, …, `rpc_builtin.cpp` → `builtin.cpp`; `codec_util.hpp` keeps its name because srf-nav and srf-manipulation include it). Nothing in the API changes.
- Headers, namespace and CMake target renamed to `srf_engine`: `#include "srf_engine/..."`, `srf_engine::` (sub-namespaces `srf_engine::msgs`, `srf_engine::net`, `srf_engine::nodes`, ...) and `srf_engine::srf_engine` (were `srf/`, `srf::`, `srf::core`); the library target is `srf_engine` and the tests `srf_engine_tests` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Fixed

- Peer links: the hello is queued before the read thread starts. On a busy machine the read thread could answer the peer's hello first, so another frame went out ahead of ours and the peer refused the link ("no protocol version") — it reconnected a second later.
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
