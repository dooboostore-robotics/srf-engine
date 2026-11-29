#include "srf/nodes/moveit/moveit_planner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/urdf.hpp"
#include "srf/util/strings.hpp"

namespace srf::moveit {

namespace {

std::optional<std::array<double, 4>> preset_goal(const std::string& text) {
  std::string mode = srf::strings::trim(text);
  for (char& character : mode) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  if (mode == "home") {
    // all-zero는 바닥을 향하고, STOW와 구분되는 안전한 기본 자세.
    // 공식 OpenMANIPULATOR-X 리밋(joint2 >= -1.7907) 안쪽 값이어야 한다.
    return std::array<double, 4>{0.5000, -1.7500, 1.3500, 0.8000};
  }
  if (mode == "stow") {
    return std::array<double, 4>{0.0, -1.7500, 1.3440, 0.9023};
  }
  return std::nullopt;
}

}  // namespace

MoveItPlanner::MoveItPlanner(Context& context, std::string name,
                             std::map<std::string, ParamValue> parameters,
                             KinematicsRegistry kinematics, PlannerRegistry planners)
    : Node(context, std::move(name), std::move(parameters)),
      base_link_(declare_parameter<std::string>("base_link", "base_link")),
      tip_link_(declare_parameter<std::string>("tip_link", "end_effector_link")),
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"})),
      lower_limits_(declare_parameter<std::vector<double>>(
          "lower_limits", std::vector<double>{-3.141592653589793, -2.20, -2.00, -2.00})),
      upper_limits_(declare_parameter<std::vector<double>>(
          "upper_limits", std::vector<double>{3.141592653589793, 2.20, 2.00, 2.20})),
      max_joint_speed_(declare_parameter<double>("max_joint_speed", 0.35,
                                                 [](double value) { return value > 0.0; })),
      max_joint_accel_(declare_parameter<double>("max_joint_accel", 1.0,
                                                 [](double value) { return value > 0.0; })),
      cartesian_speed_(declare_parameter<double>("cartesian_speed", 0.08,
                                                 [](double value) { return value > 0.0; })),
      cartesian_accel_(declare_parameter<double>("cartesian_accel", 0.25,
                                                 [](double value) { return value > 0.0; })),
      sample_time_(declare_parameter<double>(
          "sample_time", 0.05, [](double value) { return value > 0.0; })),
      min_tcp_z_(declare_parameter<double>("min_tcp_z", 0.02)),
      kinematics_plugin_(declare_parameter<std::string>("kinematics.plugin",
                                                        "srf_moveit/ArmChainKinematics")),
      planner_plugin_(declare_parameter<std::string>("planner.plugin",
                                                     "srf_moveit/CartesianPlanner")),
      kinematics_registry_(std::move(kinematics)),
      planner_registry_(std::move(planners)) {
  if (joint_names_.value().size() != 4 || lower_limits_.value().size() != 4 ||
      upper_limits_.value().size() != 4) {
    logger().error("MoveItPlanner: joint_names/lower_limits/upper_limits는 4개여야 한다");
  }
  robot_description_subscription_ = subscribe<msgs::String>(
      "robot_description",
      [this](const msgs::String& message) { on_robot_description(message); }, QOS_LATCHED);
  action_ = std::make_unique<ActionServer<msgs::moveit::PlanGoal, msgs::moveit::PlanFeedback,
                                          msgs::moveit::PlanResult>>(
      context, msgs::moveit::PLAN_ACTION,
      [this](PlanHandle& handle) { return plan(handle.goal(), &handle); });
  logger().info("MoveItPlanner: base=%s tip=%s joints=%zu kinematics=%s planner=%s",
                base_link_.value().c_str(), tip_link_.value().c_str(),
                joint_names_.value().size(), kinematics_plugin_.value().c_str(),
                planner_plugin_.value().c_str());
}

MoveItPlanner::~MoveItPlanner() {
  if (action_) {
    action_->shutdown();
  }
}

void MoveItPlanner::on_robot_description(const msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) {
    return;
  }
  robot_description_ = message.data;
  std::string error;
  if (!rebuild_chain(error)) {
    chain_ready_ = false;
    logger().error("MoveItPlanner: %s", error.c_str());
  }
}

bool MoveItPlanner::rebuild_chain(std::string& error) {
  chain_ready_ = false;
  try {
    const UrdfRobot robot = parse_urdf(robot_description_);
    auto chain = manipulation::ArmChain::from_urdf(robot, base_link_.value(), tip_link_.value(),
                                                   joint_names_.value(), error);
    if (!chain) {
      return false;
    }
    for (std::size_t i = 0; i < 4; ++i) {
      if (lower_limits_.value().size() == 4) {
        chain->lower[i] = lower_limits_.value()[i];
      }
      if (upper_limits_.value().size() == 4) {
        chain->upper[i] = upper_limits_.value()[i];
      }
    }
    chain_ = std::move(*chain);
    kinematics_ = kinematics_registry_.create(kinematics_plugin_.value());
    planner_ = planner_registry_.create(planner_plugin_.value());
    if (!kinematics_ || !planner_) {
      error = "MoveIt 플러그인을 찾을 수 없다: kinematics=" + kinematics_plugin_.value() +
              " planner=" + planner_plugin_.value();
      return false;
    }
    manipulation::PlanOptions options;
    options.max_joint_speed = max_joint_speed_.value();
    options.max_joint_accel = max_joint_accel_.value();
    options.sample_time = sample_time_.value();
    options.cartesian_speed = cartesian_speed_.value();
    options.cartesian_accel = cartesian_accel_.value();
    kinematics_->initialize(*this, "kinematics", chain_);
    planner_->initialize(*this, "planner", chain_, options);
    chain_ready_ = true;
    logger().info("MoveItPlanner: URDF 체인 준비 (segments=%zu)", chain_.segments.size());
    return true;
  } catch (const std::exception& exception) {
    error = std::string("URDF: ") + exception.what();
    return false;
  }
}

bool MoveItPlanner::solve_ik_locked(const msgs::Vector3& target, double pitch,
                                    const std::array<double, 4>& seed,
                                    std::array<double, 4>& goal, std::string& error) const {
  if (!kinematics_) {
    error = "kinematics 플러그인이 없다";
    return false;
  }
  KinematicsQuery query;
  query.target = target;
  query.pitch_down = pitch;
  query.seed = seed;
  query.fast = false;
  const auto result = kinematics_->search_position_ik(query);
  if (!result.success) {
    error = result.error;
    return false;
  }
  goal = result.solution;
  return true;
}

bool MoveItPlanner::goal_from_request_locked(const msgs::moveit::PlanGoal& goal,
                                             std::array<double, 4>& joints,
                                             std::string& error) const {
  const auto& request = goal.request;
  if (const auto preset = preset_goal(request.preset)) {
    joints = *preset;
    return true;
  }
  if (request.joint_goal.size() == 4) {
    for (std::size_t i = 0; i < 4; ++i) {
      if (request.joint_goal[i] < chain_.lower[i] - 1e-6 ||
          request.joint_goal[i] > chain_.upper[i] + 1e-6) {
        error = "joint_goal이 관절 한계를 벗어난다";
        return false;
      }
      joints[i] = request.joint_goal[i];
    }
    return true;
  }
  const double z = request.target_pose.pose.position.z;
  if (z < min_tcp_z_.value()) {
    error = "target z가 바닥/작업영역보다 낮다";
    return false;
  }
  const auto rpy = tfmath::to_rpy(request.target_pose.pose.orientation);
  const double pitch = -rpy.pitch;
  const msgs::Vector3 target{request.target_pose.pose.position.x,
                             request.target_pose.pose.position.y, z};
  return solve_ik_locked(target, pitch, goal.start, joints, error);
}

msgs::moveit::PlanResult MoveItPlanner::plan(const msgs::moveit::PlanGoal& goal,
                                             PlanHandle* handle) {
  (void)handle;
  msgs::moveit::PlanResult result;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!chain_ready_) {
    result.error_code = msgs::moveit::PlanResult::UNKNOWN;
    result.error_msg = "URDF 체인 대기 중";
    return result;
  }
  if (!goal.has_start) {
    result.error_code = msgs::moveit::PlanResult::INVALID_GOAL;
    result.error_msg = "시작 관절값이 없다";
    return result;
  }
  std::array<double, 4> joints{};
  if (!goal_from_request_locked(goal, joints, result.error_msg)) {
    result.error_code = msgs::moveit::PlanResult::INVALID_GOAL;
    return result;
  }
  result.goal_joints = joints;
  if (goal.preview) {
    return result;
  }
  if (!planner_) {
    result.error_code = msgs::moveit::PlanResult::UNKNOWN;
    result.error_msg = "planner 플러그인이 없다";
    return result;
  }
  PlanningRequest request;
  request.start = goal.start;
  request.goal = joints;
  request.cartesian = goal.request.cartesian;
  request.max_joint_speed = max_joint_speed_.value();
  request.max_joint_accel = max_joint_accel_.value();
  request.sample_time = sample_time_.value();
  request.cartesian_speed = cartesian_speed_.value();
  request.cartesian_accel = cartesian_accel_.value();
  auto planned = planner_->plan(request);
  if (!planned.success) {
    result.error_code = msgs::moveit::PlanResult::PLANNING_FAILED;
    result.error_msg = planned.error;
    return result;
  }
  result.cartesian = planned.trajectory.cartesian;
  result.fallback = planned.trajectory.fallback;
  result.planner_type = planner_->type();
  result.trajectory.header = msgs::Header{now(), base_link_.value()};
  result.trajectory.joint_names = joint_names_.value();
  result.trajectory.joint_names.push_back("gripper_left_joint");
  const double grip = std::clamp(goal.grip, 0.0, 0.03);
  result.trajectory.points.reserve(planned.trajectory.points.size());
  for (const auto& point : planned.trajectory.points) {
    msgs::control::JointTrajectoryPoint target;
    target.positions.assign(point.position.begin(), point.position.end());
    target.positions.push_back(grip);
    target.time_from_start = point.time;
    result.trajectory.points.push_back(std::move(target));
  }
  if (result.trajectory.points.empty()) {
    result.error_code = msgs::moveit::PlanResult::PLANNING_FAILED;
    result.error_msg = "빈 궤적";
  }
  return result;
}

}  // namespace srf::moveit
