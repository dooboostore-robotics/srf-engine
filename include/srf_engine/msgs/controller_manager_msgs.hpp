#pragma once

#include <cstdint>
#include <string>
#include <vector>

// controller_manager_msgs 의 서비스 타입 (축소판). 서비스를 여는 노드는 srf-control 의 ControllerManagerNode.
namespace srf_engine::msgs::controller_manager_msgs {

struct ListControllersRequest {};
struct ListControllersResponse {
  std::vector<std::string> name;
  std::vector<std::string> type;
  std::vector<std::string> state;
};

// ROS2 와 같이 등록된 타입과 그 base class 를 나란히 준다.
struct ListControllerTypesRequest {};
struct ListControllerTypesResponse {
  std::vector<std::string> types;
  std::vector<std::string> base_classes;
};

struct LoadControllerRequest {
  std::string name;
};
struct LoadControllerResponse {
  bool ok = false;
  std::string message;
};

struct ConfigureControllerRequest {
  std::string name;
};
struct ConfigureControllerResponse {
  bool ok = false;
  std::string message;
};

struct SwitchControllerRequest {
  std::vector<std::string> start_controllers;
  std::vector<std::string> stop_controllers;
  std::int64_t strictness = 0;  // 0 = best effort, 1 = strict
  bool start_asap = false;
  double timeout = 0.0;
};
struct SwitchControllerResponse {
  bool ok = false;
  std::string message;
};

}  // namespace srf_engine::msgs::controller_manager_msgs
