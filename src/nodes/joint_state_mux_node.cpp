#include "srf_engine/nodes/joint_state_mux_node.hpp"

#include <utility>

namespace srf_engine::nodes {

JointStateMuxNode::JointStateMuxNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : MuxNode(context, std::move(name), std::move(parameters), "out_topic", "arm_joint_command", {"moveit", "servo", "mission", "teleop"},
          {{"moveit", {"arm_joint_command_moveit", 0.5, 10}},
           {"servo", {"arm_joint_command_servo", 0.5, 40}},
           {"mission", {"arm_joint_command_mission", 0.5, 50}},
           {"teleop", {"arm_joint_command_teleop", 0.5, 100}}}) {}

}  // namespace srf_engine::nodes
