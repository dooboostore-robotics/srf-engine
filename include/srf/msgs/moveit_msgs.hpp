#pragma once

#include <array>
#include <string>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/msgs/control_msgs.hpp"

// moveit_msgs/action/MoveGroup의 축소판. MoveIt의 실제 메시지는 MotionPlanRequest 전체를 담지만,
// srf에서는 target_pose / joint_goal / planner_id / controller / plan_only만 쓴다.
namespace srf::msgs::moveit {

struct MoveGroupGoal {
  PoseStamped target_pose;
  std::vector<double> joint_goal;
  std::string planner_id;
  std::string controller;
  bool cartesian = true;
  bool plan_only = false;
  // <0이면 현재 그리퍼 위치 유지. 단위 m (0~0.03).
  double grip = -1.0;
  // 계획 속도 배율 (1.0=기본). 0.1~4.0으로 제한한다.
  double speed = 1.0;
  // 자세 이름 (moveit_planner 파라미터 pose_names · poses.<이름>) | 빈 문자열. preset이 있으면 target_pose/joint_goal보다 우선한다.
  std::string preset;
};

struct MoveGroupFeedback {
  double progress = 0.0;
  std::string state;
};

struct MoveGroupResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 1;
  static constexpr int INVALID_GOAL = 2;
  static constexpr int PLANNING_FAILED = 3;
  static constexpr int CONTROLLER_FAILED = 4;
  static constexpr int CANCELLED = 5;

  int error_code = NONE;
  std::string error_msg;
  control::JointTrajectory trajectory;
};

inline constexpr const char* MOVE_ACTION = "move_action";

//---------------------------------------------------------------------------
// planning / execution 분리 (nav2의 planner_server / controller_server 대응)
//   moveit/plan    : 목표 자세 → 관절 궤적. 컨트롤러를 건드리지 않는다.
//   moveit/execute : 완성된 궤적 → joint_trajectory_controller. IK/planning을 하지 않는다.
//---------------------------------------------------------------------------

struct PlanGoal {
  MoveGroupGoal request;
  std::array<double, 4> start{};
  bool has_start = false;
  // 궤적에 넣을 그리퍼 위치 [m]. MoveGroup이 현재 값을 채워 보낸다.
  double grip = 0.0;
  // true면 IK 해만 돌려주고 궤적은 만들지 않는다 (드래그 미리보기).
  bool preview = false;
};

struct PlanFeedback {
  std::string state;
};

struct PlanResult {
  static constexpr int NONE = 0;
  static constexpr int INVALID_GOAL = 1;
  static constexpr int PLANNING_FAILED = 2;
  static constexpr int UNKNOWN = 3;

  int error_code = NONE;
  std::string error_msg;
  control::JointTrajectory trajectory;
  std::array<double, 4> goal_joints{};
  bool cartesian = false;
  bool fallback = false;
  std::string planner_type;
};

inline constexpr const char* PLAN_ACTION = "moveit/plan";

struct ExecuteGoal {
  control::JointTrajectory trajectory;
  // controller_manager 플러그인 타입. 비우면 실행 노드 기본값.
  std::string controller;
};

struct ExecuteFeedback {
  double progress = 0.0;
  int index = 0;
  std::string state;
};

struct ExecuteResult {
  static constexpr int NONE = 0;
  static constexpr int INVALID_TRAJECTORY = 1;
  static constexpr int CONTROLLER_FAILED = 2;
  static constexpr int CANCELLED = 3;

  int error_code = NONE;
  std::string error_msg;
};

inline constexpr const char* EXECUTE_ACTION = "moveit/execute";

}  // namespace srf::msgs::moveit
