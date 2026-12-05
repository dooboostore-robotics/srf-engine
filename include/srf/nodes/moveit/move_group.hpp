#pragma once

#include <algorithm>

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/manipulation/arm_chain.hpp"
#include "srf/msgs/control_msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/node.hpp"
#include "srf/time/timer.hpp"

namespace srf::moveit {

// MoveIt move_group의 축소판 (오케스트레이터).
//   move_action(nav2식 action) + Viz용 moveit_* 토픽/서비스를 제공한다.
//   planning은 MoveItPlanner, controller 실행은 MoveItExecutor 노드가 맡는다.
//   여기서는 IK/플래너/컨트롤러를 직접 건드리지 않는다.
class MoveGroup final : public Node {
 public:
  using MoveHandle = ServerGoalHandle<msgs::moveit::MoveGroupGoal, msgs::moveit::MoveGroupFeedback>;
  using PlanClient = ActionClient<msgs::moveit::PlanGoal, msgs::moveit::PlanFeedback,
                                  msgs::moveit::PlanResult>;
  using PlanHandle = ClientGoalHandle<msgs::moveit::PlanGoal, msgs::moveit::PlanFeedback,
                                      msgs::moveit::PlanResult>;
  using ExecuteClient = ActionClient<msgs::moveit::ExecuteGoal, msgs::moveit::ExecuteFeedback,
                                     msgs::moveit::ExecuteResult>;
  using ExecuteHandle = ClientGoalHandle<msgs::moveit::ExecuteGoal, msgs::moveit::ExecuteFeedback,
                                         msgs::moveit::ExecuteResult>;

  explicit MoveGroup(Context& context, std::string name = "move_group",
                     std::map<std::string, ParamValue> parameters = {});
  ~MoveGroup() override;

  MoveGroup(const MoveGroup&) = delete;
  MoveGroup& operator=(const MoveGroup&) = delete;

 private:
  struct Target {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double pitch = 0.0;
    double grip = 0.0;
    bool cartesian = true;
    bool preview = false;
  };

  void on_robot_description(const msgs::String& message);
  void on_joint_states(const msgs::JointState& message);
  void on_arm_status(const msgs::String& message);
  void on_target(const msgs::String& message);
  void on_preset(const msgs::String& message);
  void on_plan(const msgs::Empty& message);
  void on_execute(const msgs::Empty& message);
  void on_cancel(const msgs::Empty& message);
  bool on_scrub(const msgs::String& message);
  void tick();
  void heartbeat();

  [[nodiscard]] bool rebuild_chain(std::string& error);
  [[nodiscard]] bool current_joints(std::array<double, 4>& joints) const;
  [[nodiscard]] bool parse_target(const std::string& text, Target& target, std::string& error) const;
  [[nodiscard]] bool has_arm_error_locked() const;
  [[nodiscard]] std::array<int, 5> arm_errors_locked() const;

  // planning 노드에 보낼 goal을 현재 상태에서 만든다 (mutex 보유 상태에서 호출).
  void sync_request_locked(const msgs::moveit::MoveGroupGoal& request);
  [[nodiscard]] bool build_plan_goal_locked(const msgs::moveit::MoveGroupGoal& request,
                                            bool preview, msgs::moveit::PlanGoal& goal,
                                            std::string& error) const;
  // planning action 호출. mutex를 잡지 않는다.
  [[nodiscard]] msgs::moveit::PlanResult plan_request(const msgs::moveit::MoveGroupGoal& request,
                                                      bool preview);
  // 현재 target_/joint_goal_ 기준으로 계획하고 preview/상태를 갱신한다.
  [[nodiscard]] bool plan_current(bool preview, std::string& error);
  void apply_plan_locked(const msgs::moveit::PlanResult& plan);

  // 실행 action 호출. 성공하면 execute_handle_/executing_를 세팅한다.
  [[nodiscard]] bool send_execute(const msgs::control::JointTrajectory& trajectory,
                                  const std::string& controller, bool action_owned,
                                  std::string& error);
  void on_execute_feedback(const msgs::moveit::ExecuteFeedback& feedback);
  void finish_execution_locked(const msgs::moveit::ExecuteResult& result);
  void publish_status_locked(const std::string& text);
  void publish_state_locked();
  void publish_preview_locked(int index, bool include_planned_path = true);
  void publish_target_pose_locked();
  void publish_path_locked(const std::string& topic,
                           const std::vector<std::pair<std::string, msgs::Transform>>& links);
  [[nodiscard]] msgs::moveit::MoveGroupResult execute_move(
      const msgs::moveit::MoveGroupGoal& request, MoveHandle* handle);

  Parameter<std::string> base_link_;
  Parameter<std::string> tip_link_;
  Parameter<std::vector<std::string>> joint_names_;
  Parameter<std::vector<double>> lower_limits_;
  Parameter<std::vector<double>> upper_limits_;
  Parameter<std::vector<double>> gripper_limits_;  // [하한, 상한] m
  [[nodiscard]] double grip_lower() const { return gripper_limits_.value().size() == 2 ? gripper_limits_.value()[0] : 0.0; }
  [[nodiscard]] double clamp_grip(double grip) const {
    const auto& range = gripper_limits_.value();
    return range.size() == 2 ? std::clamp(grip, range[0], range[1]) : std::clamp(grip, 0.0, 0.03);
  }
  Parameter<double> min_tcp_z_;
  Parameter<std::string> arm_stop_topic_;

  mutable std::mutex mutex_;
  std::string robot_description_;
  manipulation::ArmChain chain_;
  bool chain_ready_ = false;
  std::optional<std::array<double, 4>> current_;
  double gripper_ = 0.0;  // joint_states 로 잰 그리퍼 (쥔 물체가 있으면 그 폭)
  // 마지막으로 명령한 그리퍼 목표. "그대로" (하한보다 작은 grip) 는 이것을 쓴다 — 잰 값을 쓰면 쥔 물체 폭이 목표가 되어
  //   쥐는 힘이 0 이 되고 들다가 놓친다
  mutable std::optional<double> commanded_grip_;
  [[nodiscard]] double keep_grip() const { return commanded_grip_.value_or(gripper_); }
  double grip_of(double requested) const {
    if (requested >= grip_lower()) commanded_grip_ = clamp_grip(requested);
    return keep_grip();
  }
  std::optional<Target> target_;
  std::optional<std::array<double, 4>> joint_goal_;
  std::string preset_;
  std::optional<std::array<double, 4>> goal_;
  std::optional<manipulation::Trajectory> trajectory_;
  std::optional<msgs::control::JointTrajectory> plan_message_;
  std::vector<msgs::Vector3> preview_path_;
  std::array<int, 5> arm_errors_{{0, 0, 0, 0, 0}};
  bool executing_ = false;
  bool action_owned_ = false;
  int preview_index_ = 0;
  double execute_progress_ = 0.0;
  double last_state_ = -1e18;
  double last_status_ = -1e18;
  double last_preview_ = -1e18;
  std::string status_text_ = "MoveIt: waiting for robot_description/joint_states";

  std::unique_ptr<PlanClient> plan_client_;
  std::unique_ptr<ExecuteClient> execute_client_;
  std::shared_ptr<ExecuteHandle> execute_handle_;

  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_requested_{false};

  Subscription<msgs::String> robot_description_subscription_;
  Subscription<msgs::JointState> joint_states_subscription_;
  Subscription<msgs::String> arm_status_subscription_;
  std::unique_ptr<ActionServer<msgs::moveit::MoveGroupGoal, msgs::moveit::MoveGroupFeedback,
                               msgs::moveit::MoveGroupResult>>
      action_;
  Timer tick_timer_;
  Timer status_timer_;
};

}  // namespace srf::moveit
