#include "srf_engine/nodes/twist_mux.hpp"
#include "srf_engine/nodes/joint_state_mux.hpp"

#include <utility>

namespace srf_engine::nodes {

TwistMux::TwistMux(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Mux(context, std::move(name), std::move(parameters), "cmd_vel_out", "cmd_vel_out", {"navigation", "teleop"},
          {{"navigation", {"cmd_vel_nav", 0.5, 10}}, {"teleop", {"cmd_vel_teleop", 0.5, 100}}}) {}

JointStateMux::JointStateMux(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Mux(context, std::move(name), std::move(parameters), "out_topic", "arm_joint_command", {"moveit", "servo", "mission", "teleop"},
          {{"moveit", {"arm_joint_command_moveit", 0.5, 10}},
           {"servo", {"arm_joint_command_servo", 0.5, 40}},
           {"mission", {"arm_joint_command_mission", 0.5, 50}},
           {"teleop", {"arm_joint_command_teleop", 0.5, 100}}}) {}

}  // namespace srf_engine::nodes
