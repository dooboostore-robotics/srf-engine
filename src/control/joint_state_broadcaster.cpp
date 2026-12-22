#include "srf_engine/control/joint_state_broadcaster.hpp"

#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"

#include <limits>

namespace srf_engine::control {

bool JointStateBroadcaster::on_init(ControllerContext& context) {
  if (!Controller::on_init(context)) {
    return false;
  }
  context.node->switch_topic("joint_states", {.parameter = context.name + ".enable_joint_states", .warning = "관절 자세를 쓰는 tf · 팔 계획 · 바퀴 위치가 멎는다"});
  joints_parameter_ = context.node->declare_parameter<std::vector<std::string>>(
      context.name + ".joints", std::vector<std::string>{}, msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const auto configured = joints_parameter_.value();
  if (!configured.empty()) {
    for (const auto& joint : configured) {
      auto state = context.state(joint + "/position");
      if (!state) {
        context.node->logger().error("joint_state_broadcaster: state interface가 없다: %s/position",
                                     joint.c_str());
        return false;
      }
      joints_.emplace_back(joint, std::move(state));
    }
    return true;
  }
  // joints를 비우면 하드웨어가 내보낸 모든 position interface를 발행한다 (JSB 기본 동작과 같다).
  for (const auto& [interface_name, state] : context.state_interfaces) {
    const std::string suffix = "/position";
    if (interface_name.size() <= suffix.size() ||
        interface_name.compare(interface_name.size() - suffix.size(), suffix.size(), suffix) != 0) {
      continue;
    }
    joints_.emplace_back(interface_name.substr(0, interface_name.size() - suffix.size()), state);
  }
  return !joints_.empty();
}

bool JointStateBroadcaster::on_activate() {
  velocities_.clear();
  efforts_.clear();
  bool any_velocity = false;
  bool any_effort = false;
  for (const auto& [joint, state] : joints_) {
    (void)state;
    velocities_.push_back(context().state(joint + "/velocity"));
    efforts_.push_back(context().state(joint + "/effort"));
    any_velocity = any_velocity || velocities_.back() != nullptr;
    any_effort = any_effort || efforts_.back() != nullptr;
  }
  if (!any_velocity) velocities_.clear();
  if (!any_effort) efforts_.clear();
  return !joints_.empty();
}

void JointStateBroadcaster::update(double time, double period) {
  (void)period;
  if (joints_.empty() || !context().node->publishes("joint_states")) {
    return;
  }
  msgs::JointState message;
  message.header.stamp = time;
  message.name.reserve(joints_.size());
  message.position.reserve(joints_.size());
  for (const auto& [joint, state] : joints_) {
    message.name.push_back(joint);
    message.position.push_back(state->get());
  }
  const auto fill = [](const std::vector<std::shared_ptr<StateInterface>>& states, std::vector<double>& out) {
    out.reserve(states.size());
    for (const auto& state : states) {
      out.push_back(state ? state->get() : std::numeric_limits<double>::quiet_NaN());
    }
  };
  fill(velocities_, message.velocity);
  fill(efforts_, message.effort);
  context().node->publish("joint_states", std::move(message), QOS_DEFAULT);
}

}  // namespace srf_engine::control
