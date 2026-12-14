# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Core library split out of the srf repository as its own repository (`srf_core`, CMake target `srf::core`); depends only on the C++ standard library, pthread and zlib.
- ROS 2–style core API: `Context`, `App`, `Node`, topics with QoS, executor and strands, timers and simulated time, parameters, services, actions, TF, URDF, `srf::msgs`, logging and extensions.
- `Context::sensors()` and `Context::controls()`: every context owns a sensor manager and a ros2_control-style control manager that driver nodes register with.
- Peer networking: topics, services and parameters across processes and machines over TCP.
- POSIX serial port helpers (`srf/hardware/serial.hpp`) shared by the hardware drivers.
- Built-in nodes: Cartographer-style SLAM, map server / saver / markers, Nav2-style navigation (planner, controller, behavior and BT navigator servers, costmaps), EKF, diff-drive odometry, robot state publisher, twist mux, velocity smoother, collision monitor, frontier exploration, MoveIt-style arm planning, arm servo, scheduler and resource monitor.
- Controllers: controller manager, diff-drive, forward command, joint state broadcaster and joint trajectory controllers.
- Unit tests (`srf_core_tests`) with a small test framework (`tests/test_framework.hpp`: `SRF_TEST`, `CHECK`, …) that the other srf repositories reuse.
- Benchmarks (`srf_perf`, `srf_nav2_bench`) with ROS 2 comparison scripts.
