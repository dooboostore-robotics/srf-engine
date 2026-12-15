#pragma once

#include <map>
#include <string>

#include "srf_engine/nodes/mux_node.hpp"

namespace srf_engine::nodes {

// 팔 관절 명령 mux (TwistMuxNode 의 JointState 판): 여러 관절 명령 (JointState position) 중 우선순위가 가장 높고 살아 있는 것 하나만
// out_topic (forward_command_controller 가 듣는 토픽) 으로 낸다. 기본 입력: moveit (joint_trajectory_controller 의 토픽 출력, 10) · servo (arm_servo, 40) · mission (미션이 직접 — lock on 고개, 50) · teleop (100).
//   → 컨트롤러를 바꿔 끼우지 않고 손 조작이 MoveIt 을 잠깐 이긴다 (손을 떼면 timeout 뒤 MoveIt 이 이어 쓴다).
class JointStateMuxNode final : public MuxNode<msgs::JointState> {
 public:
  explicit JointStateMuxNode(Context& context, std::string name = "joint_state_mux", std::map<std::string, ParamValue> parameters = {});
};

}  // namespace srf_engine::nodes
