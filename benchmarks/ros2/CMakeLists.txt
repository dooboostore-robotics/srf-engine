cmake_minimum_required(VERSION 3.25)
project(srf_ros2_perf LANGUAGES CXX)

# srf_perf와 같은 시나리오를 ROS 2(rclcpp)로 재는 비교용 프로그램. ROS 2 환경에서만 빌드한다.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(ros2_perf ros2_perf.cpp)
target_link_libraries(ros2_perf PRIVATE rclcpp::rclcpp ${std_msgs_TARGETS} ${geometry_msgs_TARGETS}
                                        ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})
