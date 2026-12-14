# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Changed

- Headers, namespace and CMake target renamed to `srf_engine`: `#include "srf_engine/..."`, `srf_engine::` (sub-namespaces `srf_engine::msgs`, `srf_engine::net`, `srf_engine::nodes`, ...) and `srf_engine::srf_engine` (were `srf/`, `srf::`, `srf::core`); the library target is `srf_engine` and the tests `srf_engine_tests` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Fixed

- `ResourceMonitor`: closing a terminal no longer deadlocks — the pty is closed before waiting for the shell (on macOS a dying shell blocks in exit until the pty's unread output drains, which stalled every timer and service). `terminal_idle_s` is now a node parameter. `serial.cpp` includes `<cstdint>` (failed to build with GCC).

### Added

- Core library split out of the srf repository as its own repository (`srf_core`, CMake target `srf::core`); depends only on the C++ standard library, pthread and zlib.
- ROS 2–style core API: `Context`, `App`, `Node`, topics with QoS, executor and strands, timers and simulated time, parameters, services, actions, TF, URDF, `srf::msgs`, logging and extensions.
- `Context::sensors()` and `Context::controls()`: every context owns a sensor manager and a ros2_control-style control manager that driver nodes register with.
- Peer networking: topics, services and parameters across processes and machines over TCP.
- POSIX serial port helpers (`srf/hardware/serial.hpp`) shared by the hardware drivers.
- Built-in nodes: Cartographer-style SLAM, map files (map_io) and map markers, EKF, diff-drive odometry, robot state publisher, twist mux, scheduler and resource monitor.
- Controllers: controller manager, diff-drive, forward command, joint state broadcaster and joint trajectory controllers.
- Unit tests (`srf_core_tests`) with a small test framework (`tests/test_framework.hpp`: `SRF_TEST`, `CHECK`, …) that the other srf repositories reuse.
- Benchmarks (`srf_perf`) with ROS 2 comparison scripts.

### Removed

- Navigation moved out to [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (`srf::nav`): the Nav2-style stack (planner, controller, behavior and BT navigator servers, costmaps and their plugins), `Navigator`, `VelocitySmoother`, `CollisionMonitor`, their tests and docs, and the `srf_nav2_bench` benchmark.
- Arm planning moved out to [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) (`srf::manipulation`): the MoveIt-style nodes and plugins, `ArmServo` and `ArmChain`, their tests and docs.
- The nav2 messages (`srf/msgs/nav2_msgs.hpp`, `srf/msgs/nav2_srv.hpp`) and their wire codecs (navigate / compute-path actions, LoadMap / SaveMap / DeleteMap services) moved to srf-nav, and the moveit messages (`srf/msgs/moveit_msgs.hpp`) with the `move_action` codec to srf-manipulation; each library registers its codecs through `net::register_action_codec` / `net::register_rpc_codec`. Names and byte layout are unchanged, so older peers still talk to newer ones. `control_msgs` and `rcl_interfaces` stay in the engine.
- The map nodes `MapServer`, `MapSaver`, `MapCatalog` and the frontier explorer (`FrontierExplorer`, `explore` action) moved to srf-nav with their tests (`test_map_nodes`, `test_explore`, the map_catalog cases of `test_map_marker`) and docs. `map_io`, `MapMarker` and the generic messages (`OccupancyGrid`, `Path`, `MapMarkers`, …) stay in the engine.
