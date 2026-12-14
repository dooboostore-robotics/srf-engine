find_package(Threads REQUIRED)
find_package(ZLIB REQUIRED)  # topic_codec: depth(16UC1) 이미지를 선 위에서 압축

add_library(srf_core STATIC
  core/context.cpp
  core/executor.cpp
  core/app.cpp
  core/log/log.cpp
  core/net/topic_codec.cpp
  core/net/net_protocol.cpp
  core/net/net_peer.cpp
  core/net/rpc.cpp
  core/msgs/rpc_builtin.cpp
  core/msgs/codec_basic.cpp
  core/msgs/codec_nav2.cpp
  core/msgs/codec_parameters.cpp
  core/msgs/codec_control.cpp
  core/msgs/codec_actions.cpp
  core/msgs/codec_arm.cpp
  core/node.cpp
  core/parameter.cpp
  core/service.cpp
  core/time/time.cpp
  core/time/timer.cpp
  core/topic.cpp
  core/tf/tf.cpp
  core/tf/tf_ros.cpp
  core/urdf.cpp
  core/nodes/explore/frontier_explorer.cpp
  core/util/args.cpp
  core/util/base64.cpp
  core/util/env.cpp
  core/util/hash.cpp
  core/util/http.cpp
  core/util/json.cpp
  core/util/strings.cpp
  core/util/yaml.cpp
  core/manipulation/arm_chain.cpp
  core/sensor/sensor_manager.cpp
  core/hardware/serial.cpp
  core/control/control_manager.cpp
  core/nodes/cartographer.cpp
  core/nodes/collision_monitor.cpp
  core/nodes/velocity_smoother.cpp
  core/nodes/arm_servo.cpp
  core/nodes/resource_monitor.cpp
  core/nodes/navigator.cpp
  core/nodes/map/map_catalog.cpp
  core/nodes/scheduler/cron.cpp
  core/nodes/scheduler/scheduler.cpp
  core/nodes/map/map_saver.cpp
  core/nodes/map/map_server.cpp
  core/nodes/map/map_marker.cpp
  core/nodes/map/map_io.cpp
  core/nodes/diff_drive_odometry.cpp
  core/nodes/ekf.cpp
  core/nodes/robot_state_publisher.cpp
  core/nodes/tf_echo.cpp
  core/nodes/twist_mux.cpp
  core/nodes/nav2/behavior_server.cpp
  core/nodes/nav2/bt_navigator.cpp
  core/nodes/nav2/controllers/controller_plugins.cpp
  core/nodes/nav2/controller_server.cpp
  core/nodes/nav2/controllers/dwb_local_planner.cpp
  core/nodes/nav2/controllers/mppi_controller.cpp
  core/nodes/nav2/controllers/regulated_pure_pursuit_controller.cpp
  core/nodes/nav2/controllers/rotation_shim_controller.cpp
  core/nodes/nav2/costmap/costmap.cpp
  core/nodes/nav2/costmap/costmap_2d_ros.cpp
  core/nodes/nav2/planners/navfn_planner.cpp
  core/nodes/nav2/planners/planner_plugins.cpp
  core/nodes/nav2/planner_server.cpp
  core/nodes/nav2/planners/smac_planner_2d.cpp
  core/nodes/nav2/planners/smac_planner_hybrid.cpp
  core/nodes/nav2/planners/theta_star_planner.cpp
  core/control/controller_manager.cpp
  core/control/diff_drive_controller.cpp
  core/control/forward_command_controller.cpp
  core/control/joint_state_broadcaster.cpp
  core/control/joint_trajectory_controller.cpp
  core/nodes/moveit/kinematics/arm_chain_kinematics.cpp
  core/nodes/moveit/planners/cartesian_planner.cpp
  core/nodes/moveit/controllers/controller_manager_plugins.cpp
  core/nodes/moveit/planners/joint_space_planner.cpp
  core/nodes/moveit/kinematics/kinematics_plugins.cpp
  core/nodes/moveit/move_group.cpp
  core/nodes/moveit/moveit_planner.cpp
  core/nodes/moveit/moveit_executor.cpp
  core/nodes/moveit/planners/planner_manager.cpp
  core/nodes/moveit/planners/planner_plugins.cpp
  core/nodes/moveit/controllers/simple_controller_manager.cpp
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
