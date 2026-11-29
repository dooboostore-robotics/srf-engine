#include "srf/nodes/moveit/moveit_executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>
#include <utility>

#include "srf/control/controller_manager.hpp"
#include "srf/qos.hpp"
#include "srf/util/strings.hpp"

namespace srf::moveit {

MoveItExecutor::MoveItExecutor(Context& context, std::string name,
                               std::map<std::string, ParamValue> parameters,
                               ControllerManagerRegistry controllers)
    : Node(context, std::move(name), std::move(parameters)),
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"})),
      controller_manager_plugin_(declare_parameter<std::string>(
          "controller_manager.plugin", "srf_moveit/SimpleControllerManager")),
      switch_service_(declare_parameter<std::string>(
          "controller_manager.switch_service", "controller_manager/switch_controller")),
      trajectory_controller_(declare_parameter<std::string>(
          "controller_manager.trajectory_controller", "joint_trajectory_controller")),
      manual_controller_(declare_parameter<std::string>(
          "controller_manager.manual_controller", "arm_command_controller")),
      controller_registry_(std::move(controllers)) {
  controller_manager_ = controller_registry_.create(controller_manager_plugin_.value());
  if (!controller_manager_) {
    logger().error("MoveItExecutor: controller_manager 플러그인을 찾을 수 없다: %s",
                   controller_manager_plugin_.value().c_str());
  } else {
    controller_manager_->initialize(*this, "controller_manager", joint_names_.value());
  }
  joint_states_subscription_ = subscribe<msgs::JointState>(
      "joint_states", [this](const msgs::JointState& message) { on_joint_states(message); },
      QOS_DEFAULT);
  arm_status_subscription_ = subscribe<msgs::String>(
      "arm_status", [this](const msgs::String& message) { on_arm_status(message); }, QOS_DEFAULT);
  {
    std::string list;
    for (const auto& item : controller_registry_.names()) {
      if (!list.empty()) list += ",";
      list += item;
    }
    publish("moveit/controller_list", msgs::String{list}, QOS_LATCHED);
  }
  action_ = std::make_unique<ActionServer<msgs::moveit::ExecuteGoal, msgs::moveit::ExecuteFeedback,
                                          msgs::moveit::ExecuteResult>>(
      context, msgs::moveit::EXECUTE_ACTION,
      [this](ExecuteHandle& handle) { return execute(handle.goal(), &handle); },
      [this](const msgs::moveit::ExecuteGoal&) { return !busy_.load(); });
  logger().info("MoveItExecutor: controller=%s switch=%s trajectory=%s",
                controller_manager_plugin_.value().c_str(), switch_service_.value().c_str(),
                trajectory_controller_.value().c_str());
}

MoveItExecutor::~MoveItExecutor() {
  if (action_) {
    action_->shutdown();
  }
  std::shared_ptr<FollowJointTrajectoryHandle> follow;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow = follow_;
    follow_.reset();
  }
  if (follow && controller_manager_) {
    (void)controller_manager_->cancel(follow);
  }
}

void MoveItExecutor::on_joint_states(const msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::array<double, 4> joints{};
  for (std::size_t i = 0; i < 4; ++i) {
    bool found = false;
    for (std::size_t j = 0; j < message.name.size() && j < message.position.size(); ++j) {
      if (message.name[j] == joint_names_.value()[i]) {
        joints[i] = message.position[j];
        found = true;
        break;
      }
    }
    if (!found) {
      current_.reset();
      return;
    }
  }
  current_ = joints;
}

void MoveItExecutor::on_arm_status(const msgs::String& message) {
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
  bool error = false;
  while (std::getline(stream, token, ',')) {
    token = srf::strings::trim(token);
    if (token.empty() || token == "x") {
      continue;
    }
    try {
      if (std::stoi(token) > 0) {
        error = true;
      }
    } catch (...) {
    }
  }
  arm_error_ = error;
}

void MoveItExecutor::ensure_trajectory_controller() {
  if (switch_service_.value().empty() || trajectory_controller_.value().empty()) {
    return;
  }
  srf::control::SwitchControllerRequest request;
  request.start_controllers.push_back(trajectory_controller_.value());
  if (!manual_controller_.value().empty()) {
    request.stop_controllers.push_back(manual_controller_.value());
  }
  request.strictness = 0;  // STOW/HOME 뒤 manual controller 가 없어도 실패하지 않게
  try {
    const auto response =
        call_service<srf::control::SwitchControllerRequest, srf::control::SwitchControllerResponse>(
            switch_service_.value(), request);
    if (!response.ok) {
      logger().warn("MoveItExecutor: %s 활성화 실패: %s", trajectory_controller_.value().c_str(),
                    response.message.c_str());
    }
  } catch (const std::exception& error) {
    logger().warn("MoveItExecutor: controller switch 실패: %s", error.what());
  }
}

msgs::moveit::ExecuteResult MoveItExecutor::execute(const msgs::moveit::ExecuteGoal& goal,
                                                    ExecuteHandle* handle) {
  msgs::moveit::ExecuteResult result;
  if (busy_.exchange(true)) {
    result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = "이미 실행 중이다";
    return result;
  }
  // controller_manager 서비스는 노드 mutex 밖에서 호출한다 (joint_states 발행과 락 순서 역전 방지).
  ensure_trajectory_controller();
  const auto& trajectory = goal.trajectory;
  std::array<double, 4> start{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!current_) {
      busy_.store(false);
      result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = "joint_states가 없다";
      return result;
    }
    if (arm_error_) {
      busy_.store(false);
      result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = "ARM ERR — 먼저 Reset (AR)";
      return result;
    }
    start = *current_;
  }
  if (trajectory.points.empty()) {
    busy_.store(false);
    result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = "빈 궤적";
    return result;
  }
  for (const auto& point : trajectory.points) {
    if (point.positions.size() < 4) {
      busy_.store(false);
      result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = "궤적에 관절값이 4개 미만이다";
      return result;
    }
  }
  double difference = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    difference = std::max(difference, std::abs(trajectory.points.front().positions[i] - start[i]));
  }
  if (difference > 0.08) {
    busy_.store(false);
    result.error_code = msgs::moveit::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = "현재 자세가 계획 시작과 다르다 (replan)";
    return result;
  }
  MoveItControllerManagerPlugin* manager = controller_manager_.get();
  std::unique_ptr<MoveItControllerManagerPlugin> selected_owned;
  if (!goal.controller.empty() && goal.controller != controller_manager_plugin_.value()) {
    selected_owned = controller_registry_.create(goal.controller);
    if (!selected_owned) {
      busy_.store(false);
      result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
      result.error_msg = "controller_manager 플러그인을 찾을 수 없다: " + goal.controller;
      return result;
    }
    selected_owned->initialize(*this, "controller_manager", joint_names_.value());
    manager = selected_owned.get();
  }
  if (!manager) {
    busy_.store(false);
    result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = "controller_manager 플러그인이 없다";
    return result;
  }
  auto follow = manager->send(trajectory);
  if (!follow || !follow->accepted()) {
    busy_.store(false);
    result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = "controller가 goal을 거부했다";
    return result;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow_ = follow;
  }
  const double started = now();
  const double duration = trajectory.points.back().time_from_start;
  double last_feedback = -1e18;
  for (;;) {
    if (handle != nullptr && handle->is_cancel_requested()) {
      (void)manager->cancel(follow);
      std::lock_guard<std::mutex> lock(mutex_);
      follow_.reset();
      busy_.store(false);
      result.error_code = msgs::moveit::ExecuteResult::CANCELLED;
      result.error_msg = "취소";
      return result;
    }
    if (follow->status() != GoalStatus::Accepted) {
      break;
    }
    if (handle != nullptr && now() - last_feedback >= 0.1) {
      last_feedback = now();
      const double elapsed = std::clamp(now() - started, 0.0, duration);
      std::size_t index = 0;
      while (index + 1 < trajectory.points.size() &&
             trajectory.points[index + 1].time_from_start <= elapsed) {
        ++index;
      }
      msgs::moveit::ExecuteFeedback feedback;
      feedback.progress =
          duration > 1e-9 ? std::clamp(elapsed / duration, 0.0, 1.0) : 1.0;
      feedback.index = static_cast<int>(index);
      feedback.state = "executing";
      handle->publish_feedback(feedback);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow_.reset();
    busy_.store(false);
  }
  const ActionResult action_result = follow->result(1.0);
  int code = msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
  std::string message;
  if (action_result.result.has_value()) {
    try {
      const auto controller_result =
          std::any_cast<msgs::control::FollowJointTrajectoryResult>(action_result.result);
      code = controller_result.error_code;
      message = controller_result.error_string;
    } catch (const std::bad_any_cast&) {
    }
  }
  if (code == msgs::control::FollowJointTrajectoryResult::SUCCESSFUL) {
    result.error_code = msgs::moveit::ExecuteResult::NONE;
  } else {
    result.error_code = msgs::moveit::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = message.empty() ? "controller 실패" : message;
  }
  return result;
}

}  // namespace srf::moveit
