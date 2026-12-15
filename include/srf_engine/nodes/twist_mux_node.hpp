#pragma once

#include <map>
#include <string>

#include "srf_engine/nodes/mux_node.hpp"

namespace srf_engine::nodes {

// ROS twist_mux 흉내: 여러 속도 명령 중 우선순위가 가장 높고 살아 있는(timeout 안에 받은) 것 하나만
// cmd_vel_out으로 낸다. lock(std_msgs/Bool)이 켜져 있으면 그 priority 이하 입력은 막힌다.
class TwistMuxNode final : public MuxNode<msgs::Twist> {
 public:
  explicit TwistMuxNode(Context& context, std::string name = "twist_mux", std::map<std::string, ParamValue> parameters = {});

  [[nodiscard]] std::string cmd_vel_out() const { return out_topic(); }
};

}  // namespace srf_engine::nodes
