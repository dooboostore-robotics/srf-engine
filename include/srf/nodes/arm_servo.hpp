#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/manipulation/arm_chain.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/parameter.hpp"
#include "srf/time/timer.hpp"
#include "srf/topic.hpp"

namespace srf::nodes {

// 관절 하나의 위치·속도 (ArmServo 의 한 축).
struct ServoAxis {
  double position = 0.0;
  double velocity = 0.0;
};

// 사다리꼴 한 걸음: 속도 max_velocity · 가속 max_accel 을 넘지 않고 target 으로 간다.
// 남은 거리에서 설 수 있는 속도까지만 내서 넘어가지 않는다 — 걸음마다 a·dt 씩 줄 때 서는 거리 v²/2a + v·dt/2 = d 의 해.
// 지나칠 만큼 느리면 target 에 붙여 선다.
inline ServoAxis servo_step(ServoAxis axis, double target, double dt, double max_velocity, double max_accel) {
  const double error = target - axis.position;
  const double dv = max_accel * dt;
  const double want = std::copysign(std::min(max_velocity, -0.5 * dv + std::sqrt(0.25 * dv * dv + 2.0 * max_accel * std::abs(error))), error);
  axis.velocity = std::clamp(want, axis.velocity - dv, axis.velocity + dv);
  const double next = axis.position + axis.velocity * dt;
  if ((target - next) * error <= 0.0 && std::abs(axis.velocity) <= 2.0 * dv) return {target, 0.0};
  axis.position = next;
  return axis;
}

// MoveIt Servo 의 최소 버전: 바뀌는 목표를 궤적 재계획 없이 부드럽게 따라간다 (추적 · lock on).
//   arm_servo/target (String JSON {"x","y","z","pitch"} — base_link 기준 끝점, pitch = 접근축 하향 rad) → IK
//   arm_servo/joint_target (JointState — 이름 또는 순서로 joint1~4) → 그대로
//   → 관절마다 속도·가속 한계로 → command_topic (joint_state_mux 입력). 그리퍼는 마지막 명령값을 그대로 낸다.
//   입력이 input_timeout 동안 없으면 감속해 서고 내기를 멈춘다 (mux 가 MoveIt 으로 돌아간다).
class ArmServo final : public Node {
 public:
  ~ArmServo() override;
  explicit ArmServo(Context& context, std::string name = "arm_servo", std::map<std::string, ParamValue> parameters = {});

 private:
  void on_robot_description(const msgs::String& message);
  void on_joint_states(const msgs::JointState& message);
  void on_gripper_command(const msgs::JointState& message);
  void on_target(const msgs::String& message);
  void on_joint_target(const msgs::JointState& message);
  void set_goal_locked(const std::array<double, 4>& goal);
  [[nodiscard]] std::array<double, 4> seed_locked() const;
  void warn_throttled(const char* format, const std::string& text);
  void tick();

  Parameter<std::string> base_link_;
  Parameter<std::string> tip_link_;
  Parameter<std::vector<std::string>> joint_names_;
  Parameter<std::string> gripper_joint_;
  Parameter<std::vector<double>> lower_limits_;
  Parameter<std::vector<double>> upper_limits_;
  Parameter<double> max_joint_speed_;
  Parameter<double> max_joint_accel_;
  Parameter<double> frequency_;
  Parameter<double> input_timeout_;
  Parameter<std::string> target_topic_;
  Parameter<std::string> joint_target_topic_;
  Parameter<std::string> joint_states_topic_;
  Parameter<std::string> gripper_command_topic_;
  Parameter<std::string> command_topic_;

  std::mutex mutex_;
  std::optional<manipulation::ArmChain> chain_;
  std::string robot_description_;
  std::array<double, 4> lower_{};
  std::array<double, 4> upper_{};
  std::optional<std::array<double, 4>> measured_;
  std::optional<double> gripper_;
  std::array<ServoAxis, 4> output_{};
  std::array<double, 4> goal_{};
  bool active_ = false;    // 내는 중 (measured 에서 시작했다)
  bool stopping_ = false;  // 입력이 끊겨 서는 중
  double last_input_ = -1e18;
  double last_tick_ = -1.0;
  double last_warn_ = -1e18;
  Subscription<msgs::String> robot_description_subscription_;
  Subscription<msgs::JointState> joint_states_subscription_;
  Subscription<msgs::JointState> gripper_command_subscription_;
  Subscription<msgs::String> target_subscription_;
  Subscription<msgs::JointState> joint_target_subscription_;
  Timer timer_;
};

}  // namespace srf::nodes
