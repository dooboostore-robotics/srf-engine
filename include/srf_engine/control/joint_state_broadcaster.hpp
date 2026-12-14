#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/control/controller.hpp"

namespace srf_engine::control {

// control joint_state_broadcaster 흉내: state interface의 position을 모아 sensor_msgs/JointState로 낸다.
class JointStateBroadcaster final : public Controller {
 public:
  bool on_init(ControllerContext& context) override;
  bool on_activate() override;
  void update(double time, double period) override;

  [[nodiscard]] std::string type() const override {
    return "joint_state_broadcaster/JointStateBroadcaster";
  }

 private:
  std::vector<std::pair<std::string, std::shared_ptr<StateInterface>>> joints_;
  // ROS 2 JSB 처럼 <joint>/velocity, <joint>/effort 가 있으면 같이 낸다 (없는 관절은 NaN)
  std::vector<std::shared_ptr<StateInterface>> velocities_;
  std::vector<std::shared_ptr<StateInterface>> efforts_;
  Parameter<std::vector<std::string>> joints_parameter_;
};

}  // namespace srf_engine::control
