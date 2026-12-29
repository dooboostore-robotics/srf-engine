#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

// lifecycle_msgs (ROS 2 rcl_interfaces): 이름 · 번호 · 칸은 원본대로. 노드는 lifecycle_node.hpp.
namespace srf_engine::msgs::lifecycle_msgs {

struct State {
  static constexpr std::uint8_t PRIMARY_STATE_UNKNOWN = 0;
  static constexpr std::uint8_t PRIMARY_STATE_UNCONFIGURED = 1;
  static constexpr std::uint8_t PRIMARY_STATE_INACTIVE = 2;
  static constexpr std::uint8_t PRIMARY_STATE_ACTIVE = 3;
  static constexpr std::uint8_t PRIMARY_STATE_FINALIZED = 4;
  static constexpr std::uint8_t TRANSITION_STATE_CONFIGURING = 10;
  static constexpr std::uint8_t TRANSITION_STATE_CLEANINGUP = 11;
  static constexpr std::uint8_t TRANSITION_STATE_SHUTTINGDOWN = 12;
  static constexpr std::uint8_t TRANSITION_STATE_ACTIVATING = 13;
  static constexpr std::uint8_t TRANSITION_STATE_DEACTIVATING = 14;
  static constexpr std::uint8_t TRANSITION_STATE_ERRORPROCESSING = 15;

  std::uint8_t id = PRIMARY_STATE_UNKNOWN;
  std::string label;
};

struct Transition {
  static constexpr std::uint8_t TRANSITION_CREATE = 0;
  static constexpr std::uint8_t TRANSITION_CONFIGURE = 1;
  static constexpr std::uint8_t TRANSITION_CLEANUP = 2;
  static constexpr std::uint8_t TRANSITION_ACTIVATE = 3;
  static constexpr std::uint8_t TRANSITION_DEACTIVATE = 4;
  static constexpr std::uint8_t TRANSITION_UNCONFIGURED_SHUTDOWN = 5;
  static constexpr std::uint8_t TRANSITION_INACTIVE_SHUTDOWN = 6;
  static constexpr std::uint8_t TRANSITION_ACTIVE_SHUTDOWN = 7;
  static constexpr std::uint8_t TRANSITION_DESTROY = 8;
  // 콜백이 끝난 뒤의 전이: 하는 일마다 10 씩, +0 SUCCESS · +1 FAILURE · +2 ERROR (10 configure · 20 cleanup · 30 activate · 40 deactivate · 50 shutdown · 60 error)
  static constexpr std::uint8_t TRANSITION_ON_CONFIGURE_SUCCESS = 10;
  static constexpr std::uint8_t TRANSITION_ON_CLEANUP_SUCCESS = 20;
  static constexpr std::uint8_t TRANSITION_ON_ACTIVATE_SUCCESS = 30;
  static constexpr std::uint8_t TRANSITION_ON_DEACTIVATE_SUCCESS = 40;
  static constexpr std::uint8_t TRANSITION_ON_SHUTDOWN_SUCCESS = 50;
  static constexpr std::uint8_t TRANSITION_ON_ERROR_SUCCESS = 60;
  static constexpr std::uint8_t TRANSITION_CALLBACK_SUCCESS = 97;
  static constexpr std::uint8_t TRANSITION_CALLBACK_FAILURE = 98;
  static constexpr std::uint8_t TRANSITION_CALLBACK_ERROR = 99;

  std::uint8_t id = TRANSITION_CREATE;
  std::string label;
};

struct TransitionDescription {
  Transition transition;
  State start_state;
  State goal_state;
};

struct TransitionEvent {
  double stamp = 0.0;
  Transition transition;
  State start_state;
  State goal_state;
  std::string reason;  // 원본에 없는 칸: 왜 바뀌었나 (장치가 빠졌다 · 누가 껐다). 비어도 된다
};

// id 가 0 이면 label 로 찾는다 ("shutdown" 은 지금 상태에 맞는 것으로) — rclcpp_lifecycle 과 같다
struct ChangeStateRequest {
  Transition transition;
};
struct ChangeStateResponse {
  bool success = false;
};

struct GetStateRequest {};
struct GetStateResponse {
  State current_state;
};

struct GetAvailableStatesRequest {};
struct GetAvailableStatesResponse {
  std::vector<State> available_states;
};

// get_available_transitions: 지금 상태에서 할 수 있는 것 · get_transition_graph: 모두
struct GetAvailableTransitionsRequest {};
struct GetAvailableTransitionsResponse {
  std::vector<TransitionDescription> available_transitions;
};

}  // namespace srf_engine::msgs::lifecycle_msgs

SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::TransitionEvent, "lifecycle_msgs/TransitionEvent")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::ChangeStateRequest, "lifecycle_msgs/srv/ChangeState_Request")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::ChangeStateResponse, "lifecycle_msgs/srv/ChangeState_Response")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetStateRequest, "lifecycle_msgs/srv/GetState_Request")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetStateResponse, "lifecycle_msgs/srv/GetState_Response")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetAvailableStatesRequest, "lifecycle_msgs/srv/GetAvailableStates_Request")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetAvailableStatesResponse, "lifecycle_msgs/srv/GetAvailableStates_Response")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetAvailableTransitionsRequest, "lifecycle_msgs/srv/GetAvailableTransitions_Request")
SRF_MESSAGE_NAME(srf_engine::msgs::lifecycle_msgs::GetAvailableTransitionsResponse, "lifecycle_msgs/srv/GetAvailableTransitions_Response")
