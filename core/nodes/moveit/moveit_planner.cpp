#include "srf/nodes/moveit/moveit_planner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/urdf.hpp"
#include "srf/util/strings.hpp"

namespace srf::moveit {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string preset_key(const std::string& text) {
  std::string mode = srf::strings::trim(text);
  for (char& character : mode) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  return mode;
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
      // 그리퍼 관절 범위 [하한, 상한] (m). 하한보다 작은 grip 요청은 "지금 그대로" (기본 -1)
      gripper_limits_(declare_parameter<std::vector<double>>("gripper_limits", std::vector<double>{0.0, 0.03})),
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
  for (const auto& pose : declare_parameter<std::vector<std::string>>("pose_names", {}).value()) {
    const auto joints = declare_parameter<std::vector<double>>("poses." + pose, {}).value();
    if (joints.size() != 4) {
      logger().error("MoveItPlanner: poses.%s 는 관절 4개여야 한다 (%zu개)", pose.c_str(), joints.size());
      continue;
    }
    poses_[preset_key(pose)] = {joints[0], joints[1], joints[2], joints[3]};
  }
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
  {
    std::string list;
    for (const auto& item : planner_registry_.names()) {
      if (!list.empty()) list += ",";
      list += item;
    }
    publish("moveit/planner_list", msgs::String{list}, QOS_LATCHED);
  }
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
    options_.max_joint_speed = max_joint_speed_.value();
    options_.max_joint_accel = max_joint_accel_.value();
    options_.sample_time = sample_time_.value();
    options_.cartesian_speed = cartesian_speed_.value();
    options_.cartesian_accel = cartesian_accel_.value();
    kinematics_->initialize(*this, "kinematics", chain_);
    planner_->initialize(*this, "planner", chain_, options_);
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
  if (!srf::strings::trim(request.preset).empty()) {
    if (const auto it = poses_.find(preset_key(request.preset)); it != poses_.end()) {
      joints = it->second;
      return true;
    }
    std::string have;
    for (const auto& [name, q] : poses_) have += (have.empty() ? "" : ", ") + name;
    error = "자세 없음: " + srf::strings::trim(request.preset) + " (있는 것: " + (have.empty() ? "없음" : have) + ")";
    return false;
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
  // pitch_down 규약: +가 아래. orientation의 rpy.pitch와 같은 부호다.
  const double pitch = rpy.pitch;
  const double yaw = rpy.yaw;
  const msgs::Vector3 target{request.target_pose.pose.position.x,
                             request.target_pose.pose.position.y, z};
  const auto yaw_error = [this, yaw](const std::array<double, 4>& solution) {
    double difference = chain_.tool_yaw(solution) - yaw;
    while (difference > kPi) difference -= 2.0 * kPi;
    while (difference < -kPi) difference += 2.0 * kPi;
    return difference;
  };
  if (solve_ik_locked(target, pitch, goal.start, joints, error)) {
    if (std::abs(yaw_error(joints)) <= 0.12) {
      return true;
    }
    // seed가 반대쪽 팔꿈치/베이스를 골랐을 수 있다. 목표 yaw를 seed로 한 번 더.
    if (yaw >= chain_.lower[0] && yaw <= chain_.upper[0]) {
      std::array<double, 4> retry_seed = goal.start;
      retry_seed[0] = yaw;
      std::array<double, 4> retry{};
      std::string retry_error;
      if (solve_ik_locked(target, pitch, retry_seed, retry, retry_error) &&
          std::abs(yaw_error(retry)) <= 0.12) {
        joints = retry;
        return true;
      }
    }
    char message[192];
    std::snprintf(message, sizeof(message),
                  "IK 도달 불가 (tool yaw %.0f° ≠ 목표 %.0f° — 베이스/접근 방향 한계)",
                  chain_.tool_yaw(joints) * 180.0 / kPi, yaw * 180.0 / kPi);
    error = message;
    return false;
  }
  std::string hint;
  if (nearest_pitch_hint_locked(goal, pitch, hint)) {
    error += " — " + hint;
  }
  return false;
}

bool MoveItPlanner::nearest_pitch_hint_locked(const msgs::moveit::PlanGoal& goal,
                                              double requested_pitch,
                                              std::string& hint) const {
  const auto& position = goal.request.target_pose.pose.position;
  const msgs::Vector3 target{position.x, position.y, position.z};
  const double yaw = tfmath::to_rpy(goal.request.target_pose.pose.orientation).yaw;
  const double base = std::clamp(requested_pitch, -1.5, 1.5);
  const auto reachable = [this, &target, &yaw, &goal](double candidate) {
    std::array<double, 4> solution{};
    std::string ignored;
    if (!solve_ik_locked(target, candidate, goal.start, solution, ignored)) {
      return false;
    }
    double difference = chain_.tool_yaw(solution) - yaw;
    while (difference > kPi) difference -= 2.0 * kPi;
    while (difference < -kPi) difference += 2.0 * kPi;
    return std::abs(difference) <= 0.12;
  };
  double nearest = std::numeric_limits<double>::quiet_NaN();
  for (int step = 1; step <= 85 && !std::isfinite(nearest); ++step) {
    for (const double sign : {-1.0, 1.0}) {
      const double candidate = std::clamp(base + sign * step * kPi / 180.0, -1.5, 1.5);
      if (std::abs(candidate - base) < 1e-9) {
        continue;
      }
      if (reachable(candidate)) {
        nearest = candidate;
        break;
      }
    }
  }
  if (!std::isfinite(nearest)) {
    return false;
  }
  // 반대 부호도 가능하면 같이 알려준다. (아래/위를 반대로 잡은 경우)
  double mirror = -base;
  bool have_mirror = false;
  if (std::abs(mirror - base) > 0.02 && std::abs(mirror - nearest) > 0.02 &&
      reachable(mirror)) {
    have_mirror = true;
  }
  char message[128];
  if (have_mirror) {
    std::snprintf(message, sizeof(message), "Pitch %.0f° 또는 %.0f°로 조정하면 가능",
                  nearest * 180.0 / kPi, mirror * 180.0 / kPi);
  } else {
    std::snprintf(message, sizeof(message), "Pitch %.0f°로 조정하면 가능",
                  nearest * 180.0 / kPi);
  }
  hint = message;
  return true;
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
  MoveItPlannerPlugin* selected = planner_.get();
  std::unique_ptr<MoveItPlannerPlugin> selected_owned;
  if (!goal.request.planner_id.empty() && goal.request.planner_id != planner_plugin_.value()) {
    selected_owned = planner_registry_.create(goal.request.planner_id);
    if (!selected_owned) {
      result.error_code = msgs::moveit::PlanResult::INVALID_GOAL;
      result.error_msg = "planner를 찾을 수 없다: " + goal.request.planner_id;
      return result;
    }
    selected_owned->initialize(*this, "planner", chain_, options_);
    selected = selected_owned.get();
  }
  PlanningRequest request;
  request.start = goal.start;
  request.goal = joints;
  request.cartesian = goal.request.cartesian;
  // 사용자가 UI에서 지정한 속도 배율. 1.0=기본, 2.0=두 배.
  const double speed = std::clamp(goal.request.speed, 0.1, 4.0);
  request.max_joint_speed = max_joint_speed_.value() * speed;
  request.max_joint_accel = max_joint_accel_.value() * speed;
  request.sample_time = sample_time_.value();
  request.cartesian_speed = cartesian_speed_.value() * speed;
  request.cartesian_accel = cartesian_accel_.value() * speed;
  auto planned = selected->plan(request);
  if (!planned.success) {
    result.error_code = msgs::moveit::PlanResult::PLANNING_FAILED;
    result.error_msg = planned.error;
    return result;
  }
  result.cartesian = planned.trajectory.cartesian;
  result.fallback = planned.trajectory.fallback;
  result.planner_type = selected->type();
  result.trajectory.header = msgs::Header{now(), base_link_.value()};
  result.trajectory.joint_names = joint_names_.value();
  result.trajectory.joint_names.push_back("gripper_left_joint");
  const auto& range = gripper_limits_.value();
  const double grip = range.size() == 2 ? std::clamp(goal.grip, range[0], range[1]) : std::clamp(goal.grip, 0.0, 0.03);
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
