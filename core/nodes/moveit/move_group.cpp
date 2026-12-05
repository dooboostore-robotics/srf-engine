#include "srf/nodes/moveit/move_group.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <thread>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/urdf.hpp"
#include "srf/util/strings.hpp"

namespace srf::moveit {

namespace {

constexpr double kPi = 3.14159265358979323846;

bool is_preset_name(const std::string& text) {
  std::string mode = srf::strings::trim(text);
  for (char& character : mode) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  return mode == "home" || mode == "stow";
}

bool parse_double(const std::string& text, double& value) {
  try {
    std::size_t used = 0;
    const double parsed = std::stod(srf::strings::trim(text), &used);
    if (!std::isfinite(parsed)) {
      return false;
    }
    value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

msgs::PoseStamped make_pose(const std::string& frame, const msgs::Transform& transform, double stamp) {
  msgs::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = frame;
  pose.pose.position = {transform.translation.x, transform.translation.y, transform.translation.z};
  pose.pose.orientation = transform.rotation;
  return pose;
}

msgs::Path make_path(const std::string& frame,
                     const std::vector<std::pair<std::string, msgs::Transform>>& transforms,
                     double stamp) {
  msgs::Path path;
  path.header.stamp = stamp;
  path.header.frame_id = frame;
  path.poses.reserve(transforms.size());
  for (const auto& item : transforms) {
    path.poses.push_back(make_pose(frame, item.second, stamp));
  }
  return path;
}

int move_error_from_plan(int code) {
  switch (code) {
    case msgs::moveit::PlanResult::NONE:
      return msgs::moveit::MoveGroupResult::NONE;
    case msgs::moveit::PlanResult::INVALID_GOAL:
      return msgs::moveit::MoveGroupResult::INVALID_GOAL;
    case msgs::moveit::PlanResult::PLANNING_FAILED:
      return msgs::moveit::MoveGroupResult::PLANNING_FAILED;
    default:
      return msgs::moveit::MoveGroupResult::UNKNOWN;
  }
}

}  // namespace

MoveGroup::MoveGroup(Context& context, std::string name,
                     std::map<std::string, ParamValue> parameters)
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
      min_tcp_z_(declare_parameter<double>("min_tcp_z", 0.02)),
      arm_stop_topic_(declare_parameter<std::string>("arm_stop_topic", "arm_stop")) {
  if (joint_names_.value().size() != 4 || lower_limits_.value().size() != 4 ||
      upper_limits_.value().size() != 4) {
    logger().error("MoveGroup: joint_names/lower_limits/upper_limits는 4개여야 한다");
  }
  plan_client_ = std::make_unique<PlanClient>(context, msgs::moveit::PLAN_ACTION);
  execute_client_ = std::make_unique<ExecuteClient>(context, msgs::moveit::EXECUTE_ACTION);
  robot_description_subscription_ = subscribe<msgs::String>(
      "robot_description", [this](const msgs::String& message) { on_robot_description(message); },
      QOS_LATCHED);
  joint_states_subscription_ = subscribe<msgs::JointState>(
      "joint_states", [this](const msgs::JointState& message) { on_joint_states(message); },
      QOS_DEFAULT);
  arm_status_subscription_ = subscribe<msgs::String>(
      "arm_status", [this](const msgs::String& message) { on_arm_status(message); }, QOS_DEFAULT);
  create_service<msgs::String, msgs::Bool>(
      Node::name() + "/scrub",
      [this](const msgs::String& message) { return msgs::Bool{on_scrub(message)}; });
  action_ = std::make_unique<ActionServer<msgs::moveit::MoveGroupGoal,
                                          msgs::moveit::MoveGroupFeedback,
                                          msgs::moveit::MoveGroupResult>>(
      context, msgs::moveit::MOVE_ACTION,
      [this](MoveHandle& handle) { return execute_move(handle.goal(), &handle); },
      [this](const msgs::moveit::MoveGroupGoal&) { return !busy_.load(); });
  tick_timer_ = create_timer(0.05, [this] { tick(); });
  status_timer_ = create_timer(1.0, [this] { heartbeat(); });
  logger().info("MoveGroup: base=%s tip=%s joints=%zu planner=%s executor=%s",
                base_link_.value().c_str(), tip_link_.value().c_str(),
                joint_names_.value().size(), msgs::moveit::PLAN_ACTION,
                msgs::moveit::EXECUTE_ACTION);
}

MoveGroup::~MoveGroup() {
  shutdown();  // 타이머 콜백이 멤버를 만지기 전에 멈춘다
  cancel_requested_.store(true);
  if (action_) {
    action_->shutdown();
  }
  std::shared_ptr<ExecuteHandle> execute;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    execute = execute_handle_;
    execute_handle_.reset();
  }
  if (execute) {
    execute->cancel();
  }
}

void MoveGroup::on_robot_description(const msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) {
    return;
  }
  robot_description_ = message.data;
  std::string error;
  if (!rebuild_chain(error)) {
    logger().error("MoveGroup: %s", error.c_str());
    status_text_ = "MoveGroup: " + error;
  } else {
    status_text_ = "MoveIt: planner/executor ready";
  }
  publish_state_locked();
}

bool MoveGroup::rebuild_chain(std::string& error) {
  chain_ready_ = false;
  try {
    const UrdfRobot robot = parse_urdf(robot_description_);
    auto chain = manipulation::ArmChain::from_urdf(robot, base_link_.value(), tip_link_.value(),
                                                   joint_names_.value(), error);
    if (!chain) {
      return false;
    }
    if (lower_limits_.value().size() == 4) {
      for (std::size_t i = 0; i < 4; ++i) {
        chain->lower[i] = lower_limits_.value()[i];
      }
    }
    if (upper_limits_.value().size() == 4) {
      for (std::size_t i = 0; i < 4; ++i) {
        chain->upper[i] = upper_limits_.value()[i];
      }
    }
    chain_ = std::move(*chain);
    chain_ready_ = true;
    logger().info("MoveGroup: URDF 체인 준비 (segments=%zu)", chain_.segments.size());
    return true;
  } catch (const std::exception& exception) {
    error = std::string("URDF: ") + exception.what();
    return false;
  }
}

void MoveGroup::on_joint_states(const msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, double> values;
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    values[message.name[i]] = message.position[i];
  }
  std::array<double, 4> joints{};
  for (std::size_t i = 0; i < 4; ++i) {
    const auto found = values.find(joint_names_.value()[i]);
    if (found == values.end()) {
      current_.reset();
      return;
    }
    joints[i] = found->second;
  }
  current_ = joints;
  const auto gripper = values.find("gripper_left_joint");
  if (gripper != values.end()) {
    gripper_ = gripper->second;
  }
}

void MoveGroup::on_arm_status(const msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string& text = message.data;
  const std::size_t start = text.find("err=");
  if (start == std::string::npos) {
    return;
  }
  const std::size_t end = text.find(';', start);
  const std::string list =
      text.substr(start + 4, end == std::string::npos ? std::string::npos : end - start - 4);
  std::stringstream stream(list);
  std::string token;
  std::array<int, 5> errors{{-1, -1, -1, -1, -1}};
  std::size_t index = 0;
  while (std::getline(stream, token, ',') && index < errors.size()) {
    token = srf::strings::trim(token);
    if (token == "x" || token.empty()) {
      errors[index] = -1;
    } else {
      try {
        errors[index] = std::stoi(token);
      } catch (...) {
        errors[index] = -1;
      }
    }
    ++index;
  }
  arm_errors_ = errors;
}

bool MoveGroup::parse_target(const std::string& text, Target& target, std::string& error) const {
  std::vector<std::string> fields;
  std::stringstream stream(text);
  std::string token;
  while (std::getline(stream, token, ',')) {
    fields.push_back(srf::strings::trim(token));
  }
  if (fields.size() < 5) {
    error = "moveit_target 형식: x,y,z,pitch_deg,grip_mm[,cartesian]";
    return false;
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch_deg = 0.0;
  double grip_mm = 0.0;
  if (!parse_double(fields[0], x) || !parse_double(fields[1], y) || !parse_double(fields[2], z) ||
      !parse_double(fields[3], pitch_deg) || !parse_double(fields[4], grip_mm)) {
    error = "moveit_target 숫자를 읽을 수 없다";
    return false;
  }
  target.x = x;
  target.y = y;
  target.z = z;
  target.pitch = pitch_deg * kPi / 180.0;
  target.grip = clamp_grip(grip_mm / 1000.0);
  target.cartesian = true;
  if (fields.size() >= 6) {
    target.cartesian = fields[5] != "0" && fields[5] != "false";
  }
  target.preview = false;
  if (fields.size() >= 7) {
    target.preview = fields[6] != "0" && fields[6] != "false";
  }
  return true;
}

bool MoveGroup::current_joints(std::array<double, 4>& joints) const {
  if (!current_) {
    return false;
  }
  joints = *current_;
  return true;
}

bool MoveGroup::has_arm_error_locked() const {
  for (int error : arm_errors_) {
    if (error > 0) {
      return true;
    }
  }
  return false;
}

std::array<int, 5> MoveGroup::arm_errors_locked() const { return arm_errors_; }

void MoveGroup::sync_request_locked(const msgs::moveit::MoveGroupGoal& request) {
  // move_action은 moveit_target 토픽을 거치지 않는다. goal을 UI 목표 상태로 옮겨야
  // Plan 실패 후 target 마커가 옛 위치/자세로 되돌아가지 않는다.
  target_.reset();
  joint_goal_.reset();
  preset_.clear();
  if (!request.preset.empty()) {
    preset_ = request.preset;
    return;
  }
  if (request.joint_goal.size() == 4) {
    joint_goal_ = std::array<double, 4>{request.joint_goal[0], request.joint_goal[1],
                                        request.joint_goal[2], request.joint_goal[3]};
    return;
  }
  const auto& position = request.target_pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
    return;
  }
  Target target;
  target.x = position.x;
  target.y = position.y;
  target.z = position.z;
  target.pitch = tfmath::to_rpy(request.target_pose.pose.orientation).pitch;
  target.grip = request.grip >= grip_lower() ? clamp_grip(request.grip) : gripper_;
  target.cartesian = request.cartesian;
  target.preview = false;
  target_ = target;
}

bool MoveGroup::build_plan_goal_locked(const msgs::moveit::MoveGroupGoal& request, bool preview,
                                       msgs::moveit::PlanGoal& goal, std::string& error) const {
  if (!current_) {
    error = "joint_states가 없다";
    return false;
  }
  goal.request = request;
  goal.start = *current_;
  goal.has_start = true;
  goal.preview = preview;
  goal.grip = request.grip >= grip_lower() ? clamp_grip(request.grip) : gripper_;
  return true;
}

msgs::moveit::PlanResult MoveGroup::plan_request(const msgs::moveit::MoveGroupGoal& request,
                                                 bool preview) {
  msgs::moveit::PlanResult result;
  msgs::moveit::PlanGoal goal;
  std::string error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!build_plan_goal_locked(request, preview, goal, error)) {
      result.error_code = msgs::moveit::PlanResult::INVALID_GOAL;
      result.error_msg = error;
      return result;
    }
  }
  try {
    auto handle = plan_client_->send_goal(goal);
    if (!handle || handle->status() == GoalStatus::Rejected) {
      result.error_code = msgs::moveit::PlanResult::UNKNOWN;
      result.error_msg = "planner가 goal을 거부했다";
      return result;
    }
    const ActionResult action = handle->result(10.0);
    if (!action.result.has_value()) {
      result.error_code = action.status == GoalStatus::Succeeded
                              ? msgs::moveit::PlanResult::UNKNOWN
                              : msgs::moveit::PlanResult::PLANNING_FAILED;
      result.error_msg = "planner 응답이 없다";
      return result;
    }
    const auto planned = std::any_cast<msgs::moveit::PlanResult>(action.result);
    return planned;
  } catch (const std::exception& exception) {
    result.error_code = msgs::moveit::PlanResult::UNKNOWN;
    result.error_msg = std::string("planner 호출 실패: ") + exception.what();
    return result;
  }
}

bool MoveGroup::plan_current(bool preview, std::string& error) {
  msgs::moveit::MoveGroupGoal request;
  bool preview_flag = preview;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!preset_.empty()) {
      request.preset = preset_;
    } else if (target_) {
      request.cartesian = target_->cartesian;
      request.grip = target_->grip;
      const msgs::Vector3 point{target_->x, target_->y, target_->z};
      const msgs::Vector3 proximal =
          tfmath::apply(tfmath::inverse(chain_.base_to_proximal), point);
      const double yaw =
          std::atan2(proximal.y, proximal.x - chain_.proximal_joint_origin.translation.x);
      request.target_pose.header = msgs::Header{now(), base_link_.value()};
      request.target_pose.pose.position = {target_->x, target_->y, target_->z};
      request.target_pose.pose.orientation =
          tfmath::from_rpy(0.0, target_->pitch, yaw);
    } else if (joint_goal_) {
      request.joint_goal.assign(joint_goal_->begin(), joint_goal_->end());
      request.cartesian = false;
      preview_flag = false;
    } else {
      publish_status_locked("Plan 실패: moveit_target/moveit_preset이 없다");
      publish_state_locked();
      error = "moveit_target/moveit_preset이 없다";
      return false;
    }
    if (!target_ && preset_.empty() && !joint_goal_) {
      publish_status_locked("Plan 실패: 목표가 없다");
      publish_state_locked();
      error = "목표가 없다";
      return false;
    }
  }
  const auto plan = plan_request(request, preview_flag);
  if (plan.error_code != msgs::moveit::PlanResult::NONE) {
    std::lock_guard<std::mutex> lock(mutex_);
    trajectory_.reset();
    plan_message_.reset();
    goal_.reset();
    preview_path_.clear();
    preview_index_ = 0;
    error = plan.error_msg;
    publish_path_locked("moveit_path", {});  // 실패한 목표에 옛 궤적이 남지 않게
    publish_status_locked("Plan 실패: " + error);
    publish_target_pose_locked();
    publish_state_locked();
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  apply_plan_locked(plan);
  return true;
}

void MoveGroup::apply_plan_locked(const msgs::moveit::PlanResult& plan) {
  goal_ = plan.goal_joints;
  if (plan.trajectory.points.empty()) {
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    if (chain_ready_ && current_) {
      const msgs::Vector3 start_tcp = chain_.tcp(*current_);
      const msgs::Vector3 goal_tcp = chain_.tcp(plan.goal_joints);
      constexpr int kPreviewPoints = 16;
      for (int i = 0; i <= kPreviewPoints; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kPreviewPoints);
        preview_path_.push_back({start_tcp.x + (goal_tcp.x - start_tcp.x) * t,
                                 start_tcp.y + (goal_tcp.y - start_tcp.y) * t,
                                 start_tcp.z + (goal_tcp.z - start_tcp.z) * t});
      }
    }
    preview_index_ = 0;
    publish_preview_locked(0, false);
    publish_state_locked();
    publish_status_locked("Preview: IK ok — Plan을 누르면 궤적을 계산한다");
    return;
  }
  plan_message_ = plan.trajectory;
  manipulation::Trajectory trajectory;
  trajectory.cartesian = plan.cartesian;
  trajectory.fallback = plan.fallback;
  trajectory.points.reserve(plan.trajectory.points.size());
  for (const auto& point : plan.trajectory.points) {
    manipulation::TrajectoryPoint target;
    for (std::size_t i = 0; i < 4; ++i) {
      target.position[i] = point.positions[i];
    }
    target.time = point.time_from_start;
    trajectory.tcp_path.push_back(chain_.tcp(target.position));
    trajectory.points.push_back(target);
  }
  trajectory.duration = trajectory.points.empty() ? 0.0 : trajectory.points.back().time;
  trajectory_ = std::move(trajectory);
  preview_path_.clear();
  preview_index_ = static_cast<int>(trajectory_->points.size()) - 1;
  publish_preview_locked(preview_index_);
  publish_state_locked();
  std::ostringstream status;
  status << "Plan OK: " << trajectory_->points.size() << " pts, " << std::fixed;
  status.precision(2);
  status << trajectory_->duration << " s, "
         << (trajectory_->cartesian ? "Cartesian" : "joint-space");
  if (trajectory_->fallback) {
    status << "\nCartesian 실패 → joint-space 대체";
  }
  if (!plan.planner_type.empty()) {
    status << " [" << plan.planner_type << "]";
  }
  publish_status_locked(status.str());
}

void MoveGroup::publish_status_locked(const std::string& text) {
  status_text_ = text;
  publish("moveit_status", msgs::String{text}, QOS_DEFAULT);
}

void MoveGroup::publish_state_locked() {
  std::ostringstream stream;
  stream.precision(4);
  stream << std::fixed;
  if (chain_ready_ && current_) {
    const msgs::Vector3 tcp = chain_.tcp(*current_);
    stream << "tcp=" << tcp.x << "," << tcp.y << "," << tcp.z;
    stream << ";pitch=" << chain_.pitch_down(*current_) * 180.0 / kPi;
  } else {
    stream << "tcp=nan,nan,nan;pitch=nan";
  }
  stream << ";grip=" << gripper_ * 1000.0;
  const std::size_t points = trajectory_ ? trajectory_->points.size() : 0;
  const double duration = trajectory_ ? trajectory_->duration : 0.0;
  stream << ";points=" << points << ";duration=" << duration << ";index=" << preview_index_;
  stream << ";executing=" << (executing_ ? 1 : 0)
         << ";has_plan=" << (trajectory_.has_value() ? 1 : 0);
  stream << ";err=" << (has_arm_error_locked() ? 1 : 0);
  publish("moveit_state", msgs::String{stream.str()}, QOS_DEFAULT);
  last_state_ = now();
}

void MoveGroup::publish_target_pose_locked() {
  if (!chain_ready_ || !target_) {
    return;
  }
  msgs::Transform transform{};
  if (goal_) {
    transform = chain_.fk(*goal_);
  } else {
    const msgs::Vector3 point{target_->x, target_->y, target_->z};
    const msgs::Vector3 proximal = tfmath::apply(tfmath::inverse(chain_.base_to_proximal), point);
    const double yaw =
        std::atan2(proximal.y, proximal.x - chain_.proximal_joint_origin.translation.x);
    transform = {{target_->x, target_->y, target_->z},
                 tfmath::from_rpy(0.0, target_->pitch, yaw)};
  }
  publish("moveit_target_pose", make_pose(base_link_.value(), transform, now()), QOS_DEFAULT);
}

void MoveGroup::publish_path_locked(
    const std::string& topic,
    const std::vector<std::pair<std::string, msgs::Transform>>& links) {
  publish(topic, make_path(base_link_.value(), links, now()), QOS_DEFAULT);
}

void MoveGroup::publish_preview_locked(int index, bool include_planned_path) {
  if (!chain_ready_) {
    return;
  }
  std::array<double, 4> joints{};
  bool have = false;
  if (trajectory_ && !trajectory_->points.empty()) {
    index = std::clamp(index, 0, static_cast<int>(trajectory_->points.size()) - 1);
    joints = trajectory_->points[static_cast<std::size_t>(index)].position;
    have = true;
  } else if (goal_) {
    joints = *goal_;
    have = true;
  } else if (current_) {
    joints = *current_;
    have = true;
  }
  if (have) {
    publish_path_locked("moveit_arm", chain_.link_transforms(joints));
  }
  if (trajectory_ && !trajectory_->tcp_path.empty()) {
    if (include_planned_path) {
      std::vector<std::pair<std::string, msgs::Transform>> points;
      points.reserve(trajectory_->tcp_path.size());
      for (const auto& point : trajectory_->tcp_path) {
        points.emplace_back("tcp", msgs::Transform{point, {}});
      }
      publish_path_locked("moveit_path", points);
    }
  } else if (!preview_path_.empty()) {
    std::vector<std::pair<std::string, msgs::Transform>> points;
    points.reserve(preview_path_.size());
    for (const auto& point : preview_path_) {
      points.emplace_back("tcp", msgs::Transform{point, {}});
    }
    publish_path_locked("moveit_path", points);
  }
  publish_target_pose_locked();
}

void MoveGroup::on_target(const msgs::String& message) {
  Target target;
  std::string error;
  if (!parse_target(message.data, target, error)) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Target 오류: " + error);
    return;
  }
  if (target.z < min_tcp_z_.value()) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Target 거부: 바닥/작업영역보다 낮다 (z=" +
                          std::to_string(target.z) + ")");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Target 거부: Execute 중이다");
      return;
    }
    target_ = target;
    joint_goal_.reset();
    preset_.clear();
    goal_.reset();
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    preview_index_ = 0;
  }
  (void)plan_current(target.preview, error);
}

void MoveGroup::on_preset(const msgs::String& message) {
  if (!is_preset_name(message.data)) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Preset 오류: home|stow");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Preset 거부: Execute 중이다");
      return;
    }
    std::string mode = srf::strings::trim(message.data);
    for (char& character : mode) {
      character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
    }
    preset_ = std::move(mode);
    target_.reset();
    joint_goal_.reset();
    goal_.reset();
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    preview_index_ = 0;
  }
  std::string error;
  (void)plan_current(false, error);
}

void MoveGroup::on_plan(const msgs::Empty&) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Plan 거부: Execute 중이다");
      return;
    }
    if (target_) {
      target_->preview = false;
    }
  }
  std::string error;
  (void)plan_current(false, error);
}

bool MoveGroup::send_execute(const msgs::control::JointTrajectory& trajectory,
                             const std::string& controller, bool action_owned,
                             std::string& error) {
  try {
    auto handle = execute_client_->send_goal(
        msgs::moveit::ExecuteGoal{trajectory, controller},
        [this](const msgs::moveit::ExecuteFeedback& feedback) { on_execute_feedback(feedback); });
    if (!handle || handle->status() == GoalStatus::Rejected) {
      error = "executor가 goal을 거부했다";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    execute_handle_ = handle;
    executing_ = true;
    action_owned_ = action_owned;
    execute_progress_ = 0.0;
    preview_index_ = 0;
    publish_status_locked("Execute 시작");
    publish_state_locked();
    return true;
  } catch (const std::exception& exception) {
    error = std::string("executor 호출 실패: ") + exception.what();
    return false;
  }
}

void MoveGroup::on_execute_feedback(const msgs::moveit::ExecuteFeedback& feedback) {
  std::lock_guard<std::mutex> lock(mutex_);
  execute_progress_ = feedback.progress;
  preview_index_ = feedback.index;
  publish_preview_locked(feedback.index, false);
  if (now() - last_state_ >= 0.2) {
    publish_state_locked();
  }
  if (now() - last_status_ >= 0.2) {
    std::ostringstream status;
    status << "Execute: " << std::fixed;
    status.precision(0);
    status << (feedback.progress * 100.0) << "%";
    publish_status_locked(status.str());
    last_status_ = now();
  }
}

void MoveGroup::finish_execution_locked(const msgs::moveit::ExecuteResult& result) {
  executing_ = false;
  execute_handle_.reset();
  busy_.store(false);
  if (result.error_code == msgs::moveit::ExecuteResult::NONE) {
    publish_status_locked("Execute 완료");
  } else if (result.error_code == msgs::moveit::ExecuteResult::CANCELLED) {
    publish_status_locked("Cancel: 정지, 다시 Plan 필요");
  } else {
    publish_status_locked("Execute 실패: " +
                          (result.error_msg.empty() ? std::string("controller 오류")
                                                    : result.error_msg));
  }
  publish_state_locked();
}

void MoveGroup::on_execute(const msgs::Empty&) {
  if (busy_.exchange(true)) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Execute: 이미 실행 중");
    return;
  }
  std::optional<msgs::control::JointTrajectory> message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_) {
      busy_.store(false);
      publish_status_locked("Execute: 이미 실행 중");
      return;
    }
    if (!plan_message_) {
      busy_.store(false);
      publish_status_locked("Execute 실패: 계획이 없다");
      return;
    }
    if (!current_) {
      busy_.store(false);
      publish_status_locked("Execute 실패: joint_states가 없다");
      return;
    }
    if (has_arm_error_locked()) {
      busy_.store(false);
      publish_status_locked("Execute 실패: ARM ERR — 먼저 Reset (AR)");
      return;
    }
    message = *plan_message_;
  }
  cancel_requested_.store(false);
  std::string error;
  if (!send_execute(*message, "", false, error)) {
    busy_.store(false);
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Execute 실패: " + error);
  }
}

void MoveGroup::on_cancel(const msgs::Empty&) {
  std::shared_ptr<ExecuteHandle> handle;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cancel_requested_.store(true);
    handle = execute_handle_;
    publish_status_locked(handle ? "Cancel 요청" : "Cancel: 실행 중이 아니다");
  }
  publish(arm_stop_topic_.value(), msgs::Empty{}, QOS_DEFAULT);
  if (handle) {
    (void)handle->cancel();
  }
}

bool MoveGroup::on_scrub(const msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (executing_ || busy_.load()) {
    publish_status_locked("Preview: Execute 중에는 scrub할 수 없다");
    return false;
  }
  if (!trajectory_ || trajectory_->points.empty()) {
    publish_status_locked("Preview: 계획이 없다");
    return false;
  }
  int index = 0;
  try {
    index = std::stoi(srf::strings::trim(message.data));
  } catch (...) {
    publish_status_locked("Preview: index를 읽을 수 없다");
    return false;
  }
  index = std::clamp(index, 0, static_cast<int>(trajectory_->points.size()) - 1);
  preview_index_ = index;
  publish_preview_locked(index);
  publish_state_locked();
  std::ostringstream status;
  status << "Preview " << (index + 1) << " / " << trajectory_->points.size() << "  t=";
  status.precision(2);
  status << std::fixed << trajectory_->points[static_cast<std::size_t>(index)].time << " s";
  publish_status_locked(status.str());
  return true;
}

void MoveGroup::tick() {
  std::shared_ptr<ExecuteHandle> finished;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!action_owned_ && execute_handle_ &&
        execute_handle_->status() != GoalStatus::Accepted) {
      finished = execute_handle_;
    } else if (executing_ && now() - last_state_ >= 0.5) {
      publish_state_locked();
    }
  }
  if (!finished) {
    return;
  }
  const ActionResult action = finished->result(1.0);
  msgs::moveit::ExecuteResult result;
  if (action.result.has_value()) {
    try {
      result = std::any_cast<msgs::moveit::ExecuteResult>(action.result);
    } catch (const std::bad_any_cast&) {
      result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
      result.error_msg = "executor 결과 형식 오류";
    }
  } else {
    result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = "executor 응답이 없다";
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (execute_handle_ == finished) {
    finish_execution_locked(result);
  }
}

void MoveGroup::heartbeat() {
  std::lock_guard<std::mutex> lock(mutex_);
  publish_state_locked();
  publish_status_locked(status_text_);
  last_status_ = now();
  last_preview_ = now();
  // 아직 목표가 없으면 현재 TCP로 목표 마커를 초기화한다.
  // (안 하면 moveit_target_pose가 발행되지 않아 Viz에서 TCP 원반이 없어 드래그를 시작할 수 없다)
  if (!target_ && !joint_goal_ && preset_.empty() && chain_ready_ && current_) {
    Target target;
    const msgs::Vector3 tcp = chain_.tcp(*current_);
    target.x = tcp.x;
    target.y = tcp.y;
    target.z = tcp.z;
    target.pitch = chain_.pitch_down(*current_);
    target.grip = gripper_;
    target.cartesian = true;
    target.preview = false;
    target_ = target;
  }
  if ((trajectory_ && !trajectory_->points.empty()) || goal_ || !preview_path_.empty()) {
    publish_preview_locked(preview_index_, false);
  } else {
    publish_target_pose_locked();
  }
}

msgs::moveit::MoveGroupResult MoveGroup::execute_move(const msgs::moveit::MoveGroupGoal& request,
                                                      MoveHandle* handle) {
  msgs::moveit::MoveGroupResult result;
  if (busy_.exchange(true)) {
    result.error_code = msgs::moveit::MoveGroupResult::CONTROLLER_FAILED;
    result.error_msg = "이미 실행 중이다";
    return result;
  }
  cancel_requested_.store(false);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!current_) {
      busy_.store(false);
      result.error_code = msgs::moveit::MoveGroupResult::UNKNOWN;
      result.error_msg = "joint_states 대기 중";
      publish_status_locked("Move: " + result.error_msg);
      return result;
    }
    if (has_arm_error_locked()) {
      busy_.store(false);
      result.error_code = msgs::moveit::MoveGroupResult::INVALID_GOAL;
      result.error_msg = "ARM ERR — 먼저 Reset (AR)";
      publish_status_locked("Move: " + result.error_msg);
      return result;
    }
    sync_request_locked(request);
  }
  const auto plan = plan_request(request, false);
  if (plan.error_code != msgs::moveit::PlanResult::NONE) {
    busy_.store(false);
    result.error_code = move_error_from_plan(plan.error_code);
    result.error_msg = plan.error_msg;
    std::lock_guard<std::mutex> lock(mutex_);
    trajectory_.reset();
    plan_message_.reset();
    goal_.reset();
    preview_path_.clear();
    preview_index_ = 0;
    publish_path_locked("moveit_path", {});
    publish_status_locked("Move 실패: " + result.error_msg);
    publish_target_pose_locked();
    publish_state_locked();
    return result;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    apply_plan_locked(plan);
    result.trajectory = plan.trajectory;
  }
  if (request.plan_only) {
    busy_.store(false);
    return result;
  }
  if (cancel_requested_.load()) {
    busy_.store(false);
    result.error_code = msgs::moveit::MoveGroupResult::CANCELLED;
    result.error_msg = "취소";
    return result;
  }
  std::string error;
  if (!send_execute(plan.trajectory, request.controller, true, error)) {
    busy_.store(false);
    result.error_code = msgs::moveit::MoveGroupResult::CONTROLLER_FAILED;
    result.error_msg = error;
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Move 실패: " + error);
    return result;
  }
  double last_feedback = -1e18;
  for (;;) {
    if (handle != nullptr && handle->is_cancel_requested()) {
      cancel_requested_.store(true);
    }
    if (cancel_requested_.load()) {
      std::shared_ptr<ExecuteHandle> executing;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        executing = execute_handle_;
      }
      if (executing) {
        (void)executing->cancel();
      }
    }
    std::shared_ptr<ExecuteHandle> executing;
    double progress = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      executing = execute_handle_;
      progress = execute_progress_;
    }
    if (!executing || executing->status() != GoalStatus::Accepted) {
      break;
    }
    if (handle != nullptr && now() - last_feedback >= 0.1) {
      last_feedback = now();
      msgs::moveit::MoveGroupFeedback feedback;
      feedback.state = "executing";
      feedback.progress = progress;
      handle->publish_feedback(feedback);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::shared_ptr<ExecuteHandle> executing;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    executing = execute_handle_;
  }
  msgs::moveit::ExecuteResult execute_result;
  if (executing) {
    const ActionResult action = executing->result(1.0);
    if (action.result.has_value()) {
      try {
        execute_result = std::any_cast<msgs::moveit::ExecuteResult>(action.result);
      } catch (const std::bad_any_cast&) {
        execute_result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
        execute_result.error_msg = "executor 결과 형식 오류";
      }
    } else {
      execute_result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
      execute_result.error_msg = "executor 응답이 없다";
    }
  } else {
    execute_result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
    execute_result.error_msg = "executor goal이 사라졌다";
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    finish_execution_locked(execute_result);
  }
  switch (execute_result.error_code) {
    case msgs::moveit::ExecuteResult::NONE:
      result.error_code = msgs::moveit::MoveGroupResult::NONE;
      break;
    case msgs::moveit::ExecuteResult::CANCELLED:
      result.error_code = msgs::moveit::MoveGroupResult::CANCELLED;
      result.error_msg = "취소";
      break;
    case msgs::moveit::ExecuteResult::INVALID_TRAJECTORY:
      result.error_code = msgs::moveit::MoveGroupResult::INVALID_GOAL;
      result.error_msg = execute_result.error_msg;
      break;
    default:
      result.error_code = msgs::moveit::MoveGroupResult::CONTROLLER_FAILED;
      result.error_msg = execute_result.error_msg;
      break;
  }
  return result;
}

}  // namespace srf::moveit
