cmake_minimum_required(VERSION 3.25)
project(srf_engine VERSION 0.1.0 LANGUAGES CXX)

if(PROJECT_IS_TOP_LEVEL)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  # GCC 15 + libstdc++ variant -O2 inlining false positives (inside the standard library).
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wno-free-nonheap-object -Wno-psabi)
  endif()
  # Checked build: -DSRF_SANITIZE=thread | address | undefined
  set(SRF_SANITIZE "" CACHE STRING "Sanitizer: thread, address, undefined (empty = off)")
  if(SRF_SANITIZE)
    add_compile_options(-fsanitize=${SRF_SANITIZE} -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=${SRF_SANITIZE})
  endif()
  include(CTest)
endif()

# A parent project may preset these (e.g. an app turns tests off before add_subdirectory).
option(SRF_BUILD_TESTS "Build srf engine tests" ${PROJECT_IS_TOP_LEVEL})
option(SRF_BUILD_BENCH "Build srf engine benchmarks" ${PROJECT_IS_TOP_LEVEL})

find_package(Threads REQUIRED)
find_package(ZLIB REQUIRED)  # topic_codec: depth(16UC1) 이미지를 선 위에서 압축

add_library(srf_core STATIC
  src/context.cpp
  src/executor.cpp
  src/app.cpp
  src/log/log.cpp
  src/net/topic_codec.cpp
  src/net/net_protocol.cpp
  src/net/net_peer.cpp
  src/net/rpc.cpp
  src/msgs/rpc_builtin.cpp
  src/msgs/codec_basic.cpp
  src/msgs/codec_nav2.cpp
  src/msgs/codec_parameters.cpp
  src/msgs/codec_control.cpp
  src/msgs/codec_actions.cpp
  src/msgs/codec_arm.cpp
  src/node.cpp
  src/parameter.cpp
  src/service.cpp
  src/time/time.cpp
  src/time/timer.cpp
  src/topic.cpp
  src/tf/tf.cpp
  src/tf/tf_ros.cpp
  src/urdf.cpp
  src/nodes/explore/frontier_explorer.cpp
  src/util/args.cpp
  src/util/base64.cpp
  src/util/env.cpp
  src/util/hash.cpp
  src/util/http.cpp
  src/util/json.cpp
  src/util/strings.cpp
  src/util/yaml.cpp
  src/manipulation/arm_chain.cpp
  src/sensor/sensor_manager.cpp
  src/hardware/serial.cpp
  src/control/control_manager.cpp
  src/nodes/cartographer.cpp
  src/nodes/collision_monitor.cpp
  src/nodes/velocity_smoother.cpp
  src/nodes/arm_servo.cpp
  src/nodes/resource_monitor.cpp
  src/nodes/navigator.cpp
  src/nodes/map/map_catalog.cpp
  src/nodes/scheduler/cron.cpp
  src/nodes/scheduler/scheduler.cpp
  src/nodes/map/map_saver.cpp
  src/nodes/map/map_server.cpp
  src/nodes/map/map_marker.cpp
  src/nodes/map/map_io.cpp
  src/nodes/diff_drive_odometry.cpp
  src/nodes/ekf.cpp
  src/nodes/robot_state_publisher.cpp
  src/nodes/tf_echo.cpp
  src/nodes/twist_mux.cpp
  src/nodes/nav2/behavior_server.cpp
  src/nodes/nav2/bt_navigator.cpp
  src/nodes/nav2/controllers/controller_plugins.cpp
  src/nodes/nav2/controller_server.cpp
  src/nodes/nav2/controllers/dwb_local_planner.cpp
  src/nodes/nav2/controllers/mppi_controller.cpp
  src/nodes/nav2/controllers/regulated_pure_pursuit_controller.cpp
  src/nodes/nav2/controllers/rotation_shim_controller.cpp
  src/nodes/nav2/costmap/costmap.cpp
  src/nodes/nav2/costmap/costmap_2d_ros.cpp
  src/nodes/nav2/planners/navfn_planner.cpp
  src/nodes/nav2/planners/planner_plugins.cpp
  src/nodes/nav2/planner_server.cpp
  src/nodes/nav2/planners/smac_planner_2d.cpp
  src/nodes/nav2/planners/smac_planner_hybrid.cpp
  src/nodes/nav2/planners/theta_star_planner.cpp
  src/control/controller_manager.cpp
  src/control/diff_drive_controller.cpp
  src/control/forward_command_controller.cpp
  src/control/joint_state_broadcaster.cpp
  src/control/joint_trajectory_controller.cpp
  src/nodes/moveit/kinematics/arm_chain_kinematics.cpp
  src/nodes/moveit/planners/cartesian_planner.cpp
  src/nodes/moveit/controllers/controller_manager_plugins.cpp
  src/nodes/moveit/planners/joint_space_planner.cpp
  src/nodes/moveit/kinematics/kinematics_plugins.cpp
  src/nodes/moveit/move_group.cpp
  src/nodes/moveit/moveit_planner.cpp
  src/nodes/moveit/moveit_executor.cpp
  src/nodes/moveit/planners/planner_manager.cpp
  src/nodes/moveit/planners/planner_plugins.cpp
  src/nodes/moveit/controllers/simple_controller_manager.cpp
)

add_library(srf::core ALIAS srf_core)

target_include_directories(srf_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(srf_core PUBLIC Threads::Threads PRIVATE ZLIB::ZLIB)
target_compile_features(srf_core PUBLIC cxx_std_20)
target_compile_options(srf_core PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_BUILD_TESTS)
  add_executable(srf_core_tests
    tests/test_main.cpp
    tests/test_topics.cpp
    tests/test_timers.cpp
    tests/test_parameters.cpp
    tests/test_tf.cpp
    tests/test_urdf.cpp
    tests/test_nodes.cpp
    tests/test_cartographer.cpp
    tests/test_map_io.cpp
    tests/test_map_nodes.cpp
    tests/test_map_marker.cpp
    tests/test_util.cpp
    tests/test_explore.cpp
    tests/test_scheduler.cpp
    tests/test_net.cpp
    tests/test_nav2.cpp
    tests/test_control.cpp
    tests/test_managers.cpp
    tests/test_action.cpp
    tests/test_concurrency.cpp
  )
  target_link_libraries(srf_core_tests PRIVATE srf::core)
  target_compile_options(srf_core_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_core_tests COMMAND srf_core_tests)
endif()

if(SRF_BUILD_BENCH)
  # 성능 스위트 (benchmarks/ros2/ros2_perf.cpp와 같은 시나리오 이름)
  add_executable(srf_perf benchmarks/perf.cpp)
  target_link_libraries(srf_perf PRIVATE srf::core Threads::Threads)
  add_executable(srf_nav2_bench benchmarks/nav2_bench.cpp)
  target_link_libraries(srf_nav2_bench PRIVATE srf::core)
endif()

install(TARGETS srf_core ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
