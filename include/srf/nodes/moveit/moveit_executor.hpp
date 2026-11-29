#pragma once

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs/control_msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/node.hpp"

#include "srf/nodes/moveit/controllers/controller_manager.hpp"

namespace srf::moveit {

// Nav2 controller_server에 대응하는 MoveIt 실행 노드.
//   moveit/execute action: 완성된 궤적을 joint_trajectory_controller로 보낸다.
//   IK/planning은 하지 않는다. controller 전환과 goal 거부는 여기서만 일어난다.
class MoveItExecutor final : public Node {
 public:
  using ExecuteHandle =
      ServerGoalHandle<msgs::moveit::ExecuteGoal, msgs::moveit::ExecuteFeedback>;

  explicit MoveItExecutor(Context& context, std::string name = "moveit_executor",
                          std::map<std::string, ParamValue> parameters = {},
                          ControllerManagerRegistry controllers = builtin_controller_managers());
  ~MoveItExecutor() override;

  MoveItExecutor(const MoveItExecutor&) = delete;
  MoveItExecutor& operator=(const MoveItExecutor&) = delete;

 private:
  void on_joint_states(const msgs::JointState& message);
  void on_arm_status(const msgs::String& message);
  void ensure_trajectory_controller();
  [[nodiscard]] msgs::moveit::ExecuteResult execute(const msgs::moveit::ExecuteGoal& goal,
                                                    ExecuteHandle* handle);

  Parameter<std::vector<std::string>> joint_names_;
  Parameter<std::string> controller_manager_plugin_;
  Parameter<std::string> switch_service_;
  Parameter<std::string> trajectory_controller_;
  Parameter<std::string> manual_controller_;

  ControllerManagerRegistry controller_registry_;
  std::unique_ptr<MoveItControllerManagerPlugin> controller_manager_;

  mutable std::mutex mutex_;
  std::optional<std::array<double, 4>> current_;
  bool arm_error_ = false;
  std::shared_ptr<FollowJointTrajectoryHandle> follow_;

  Subscription<msgs::JointState> joint_states_subscription_;
  Subscription<msgs::String> arm_status_subscription_;
  std::unique_ptr<ActionServer<msgs::moveit::ExecuteGoal, msgs::moveit::ExecuteFeedback,
                               msgs::moveit::ExecuteResult>>
      action_;

  std::atomic<bool> busy_{false};
};

}  // namespace srf::moveit
