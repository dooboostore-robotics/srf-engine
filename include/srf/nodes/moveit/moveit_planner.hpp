#pragma once

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/manipulation/arm_chain.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/node.hpp"

#include "srf/nodes/moveit/kinematics/kinematics_base.hpp"
#include "srf/nodes/moveit/planners/planner_manager.hpp"

namespace srf::moveit {

// Nav2 planner_server에 대응하는 MoveIt planning 노드.
//   moveit/plan action: (목표 자세, 시작 관절) → 관절 궤적.
//   컨트롤러/실행 상태를 전혀 모른다. IK 실패와 컨트롤러 거부가 섞이지 않는다.
class MoveItPlanner final : public Node {
 public:
  using PlanHandle = ServerGoalHandle<msgs::moveit::PlanGoal, msgs::moveit::PlanFeedback>;

  explicit MoveItPlanner(Context& context, std::string name = "moveit_planner",
                         std::map<std::string, ParamValue> parameters = {},
                         KinematicsRegistry kinematics = builtin_kinematics(),
                         PlannerRegistry planners = builtin_planners());
  ~MoveItPlanner() override;

  MoveItPlanner(const MoveItPlanner&) = delete;
  MoveItPlanner& operator=(const MoveItPlanner&) = delete;

 private:
  void on_robot_description(const msgs::String& message);
  [[nodiscard]] bool rebuild_chain(std::string& error);
  [[nodiscard]] bool solve_ik_locked(const msgs::Vector3& target, double pitch,
                                     const std::array<double, 4>& seed,
                                     std::array<double, 4>& goal, std::string& error) const;
  [[nodiscard]] bool goal_from_request_locked(const msgs::moveit::PlanGoal& goal,
                                              std::array<double, 4>& joints,
                                              std::string& error) const;
  [[nodiscard]] bool nearest_pitch_hint_locked(const msgs::moveit::PlanGoal& goal,
                                               double requested_pitch, std::string& hint) const;
  [[nodiscard]] msgs::moveit::PlanResult plan(const msgs::moveit::PlanGoal& goal,
                                              PlanHandle* handle);

  Parameter<std::string> base_link_;
  Parameter<std::string> tip_link_;
  Parameter<std::vector<std::string>> joint_names_;
  Parameter<std::vector<double>> lower_limits_;
  Parameter<std::vector<double>> upper_limits_;
  Parameter<std::vector<double>> gripper_limits_;  // [하한, 상한] m
  Parameter<double> max_joint_speed_;
  Parameter<double> max_joint_accel_;
  Parameter<double> cartesian_speed_;
  Parameter<double> cartesian_accel_;
  Parameter<double> sample_time_;
  Parameter<double> min_tcp_z_;
  Parameter<std::string> kinematics_plugin_;
  Parameter<std::string> planner_plugin_;
  // 이름 붙은 자세 (preset): 파라미터 pose_names + poses.<이름> = [joint1~4]. 로봇 값은 그 로봇 쪽 설정이 넘긴다
  std::map<std::string, std::array<double, 4>> poses_;

  KinematicsRegistry kinematics_registry_;
  PlannerRegistry planner_registry_;
  manipulation::PlanOptions options_;
  std::unique_ptr<MoveItKinematicsPlugin> kinematics_;
  std::unique_ptr<MoveItPlannerPlugin> planner_;

  mutable std::mutex mutex_;
  std::string robot_description_;
  manipulation::ArmChain chain_;
  bool chain_ready_ = false;

  Subscription<msgs::String> robot_description_subscription_;
  std::unique_ptr<ActionServer<msgs::moveit::PlanGoal, msgs::moveit::PlanFeedback,
                               msgs::moveit::PlanResult>>
      action_;
};

}  // namespace srf::moveit
