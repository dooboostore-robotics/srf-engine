#include "srf_engine/control/diff_drive_controller.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine::control {

namespace {

constexpr double kStoppedVariance = 1e-6;

std::array<double, 36> covariance_matrix(const std::vector<double>& diagonal) {
  std::array<double, 36> matrix{};
  for (std::size_t i = 0; i < 6 && i < diagonal.size(); ++i) {
    matrix[i * 6 + i] = diagonal[i];
  }
  return matrix;
}

bool valid_diagonal(const std::vector<double>& value) {
  if (value.size() != 6) {
    return false;
  }
  for (double item : value) {
    if (item < 0.0) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool DiffDriveController::on_init(ControllerContext& context) {
  if (!Controller::on_init(context)) {
    return false;
  }
  left_wheel_ = context.node->declare_parameter<std::string>(context.name + ".left_wheel",
                                                             "wheel_left_joint", msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  right_wheel_ = context.node->declare_parameter<std::string>(context.name + ".right_wheel",
                                                              "wheel_right_joint", msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  cmd_vel_topic_ = context.node->declare_parameter<std::string>(context.name + ".cmd_vel_topic",
                                                                "cmd_vel", msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  odom_topic_ = context.node->declare_parameter<std::string>(context.name + ".odom_topic", "odom");
  odom_frame_ = context.node->declare_parameter<std::string>(context.name + ".odom_frame", "odom");
  base_frame_ = context.node->declare_parameter<std::string>(context.name + ".base_frame",
                                                             "base_footprint");
  wheel_separation_ = context.node->declare_parameter<double>(
      context.name + ".wheel_separation", 0.288, [](double value) { return value > 0.0; });
  wheel_radius_ = context.node->declare_parameter<double>(
      context.name + ".wheel_radius", 0.033, [](double value) { return value > 0.0; });
  command_timeout_ = context.node->declare_parameter<double>(
      context.name + ".command_timeout", 0.5, [](double value) { return value > 0.0; });
  jump_threshold_ = context.node->declare_parameter<double>(
      context.name + ".jump_threshold", 1.0, [](double value) { return value > 0.0; });
  odom_publish_rate_ = context.node->declare_parameter<double>(
      context.name + ".odom_publish_rate", 20.0, [](double value) { return value > 0.0; });
  context.node->switch_topic(odom_topic_.value(), {.parameter = context.name + ".enable_odom", .warning = "위치 추정 · 주행이 바퀴 위치를 못 받는다"});
  context.node->switch_topic("tf", {.parameter = context.name + ".publish_tf", .on = false, .warning = "odom → base 를 다른 노드가 내지 않으면 위치 · SLAM · 주행이 멎는다"});
  pose_covariance_ = context.node->declare_parameter<std::vector<double>>(
      context.name + ".pose_covariance_diagonal",
      std::vector<double>{0.001, 0.001, 1e6, 1e6, 1e6, 0.01}, valid_diagonal);
  twist_covariance_ = context.node->declare_parameter<std::vector<double>>(
      context.name + ".twist_covariance_diagonal",
      std::vector<double>{0.001, 0.001, 1e6, 1e6, 1e6, 0.01}, valid_diagonal);

  left_state_ = context.state(left_wheel_.value() + "/position");
  right_state_ = context.state(right_wheel_.value() + "/position");
  left_command_ = context.command(left_wheel_.value() + "/velocity");
  right_command_ = context.command(right_wheel_.value() + "/velocity");
  if (!left_state_ || !right_state_ || !left_command_ || !right_command_) {
    context.node->logger().error(
        "diff_drive_controller: 바퀴 state/velocity command 인터페이스가 없다 (%s, %s)",
        left_wheel_.value().c_str(), right_wheel_.value().c_str());
    return false;
  }
  command_subscription_ = context.node->subscribe<msgs::Twist>(
      cmd_vel_topic_.value(), [this](const msgs::Twist& message) { on_cmd_vel(message); },
      QOS_COMMAND);
  return true;
}

bool DiffDriveController::on_activate() {
  previous_left_ = left_state_->get();
  previous_right_ = right_state_->get();
  has_previous_ = true;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = msgs::Twist{};
    command_time_ = -1e18;
  }
  last_publish_ = -1e18;
  return true;
}

bool DiffDriveController::on_deactivate() {
  if (left_command_ && right_command_) {
    left_command_->set(0.0);
    right_command_->set(0.0);
  }
  return true;
}

void DiffDriveController::on_cmd_vel(const msgs::Twist& message) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = message;
  command_time_ = context().node->now();
}

std::vector<std::string> DiffDriveController::command_interface_names() const {
  return {left_wheel_.value() + "/velocity", right_wheel_.value() + "/velocity"};
}

void DiffDriveController::update(double time, double period) {
  const double left = left_state_->get();
  const double right = right_state_->get();
  double linear = 0.0;
  double angular = 0.0;
  if (!has_previous_) {
    previous_left_ = left;
    previous_right_ = right;
    has_previous_ = true;
  } else {
    const double delta_left = left - previous_left_;
    const double delta_right = right - previous_right_;
    if (std::abs(delta_left) <= jump_threshold_.value() &&
        std::abs(delta_right) <= jump_threshold_.value() && period > 1e-9) {
      const double radius = wheel_radius_.value();
      const double separation = wheel_separation_.value();
      const double distance = radius * (delta_left + delta_right) / 2.0;
      const double turn = radius * (delta_right - delta_left) / separation;
      x_ += distance * std::cos(yaw_ + turn / 2.0);
      y_ += distance * std::sin(yaw_ + turn / 2.0);
      yaw_ = std::atan2(std::sin(yaw_ + turn), std::cos(yaw_ + turn));
      // 속도 = 지난 변화 이후 거리 ÷ 지난 변화 이후 시간 (srf diff_drive_odometry 와 같다).
      //   바퀴 위치가 제어 주기보다 드물게 바뀌면 distance/period 는 0 과 몇 배 값을 오가 EKF 가 거리를 잘못 센다.
      acc_time_ += period;
      if (std::abs(delta_left) > 1e-12 || std::abs(delta_right) > 1e-12) {
        last_linear_ = distance / acc_time_;
        last_angular_ = turn / acc_time_;
        acc_time_ = 0.0;
      } else if (acc_time_ > 0.3) {
        last_linear_ = last_angular_ = 0.0;  // 0.3 s 동안 안 바뀌면 멈췄다
      }
      linear = last_linear_;
      angular = last_angular_;
    }
    previous_left_ = left;
    previous_right_ = right;
  }
  if (time - last_publish_ >= 1.0 / odom_publish_rate_.value()) {
    last_publish_ = time;
    publish_odometry(time, linear, angular);
  }

  msgs::Twist command;
  bool fresh = false;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command = command_;
    fresh = time - command_time_ <= command_timeout_.value();
  }
  if (!fresh) {
    command = msgs::Twist{};
  }
  const double half = wheel_separation_.value() / 2.0;
  const double radius = wheel_radius_.value();
  left_command_->set((command.linear.x - command.angular.z * half) / radius);
  right_command_->set((command.linear.x + command.angular.z * half) / radius);
}

void DiffDriveController::publish_odometry(double time, double linear, double angular) {
  if (context().node->publishes(odom_topic_.value())) {
    msgs::Odometry odometry;
    odometry.header.stamp = time;
    odometry.header.frame_id = odom_frame_.value();
    odometry.child_frame_id = base_frame_.value();
    odometry.pose.pose.position = {x_, y_, 0.0};
    odometry.pose.pose.orientation = math::from_yaw(yaw_);
    odometry.pose.covariance = covariance_matrix(pose_covariance_.value());
    std::vector<double> twist = twist_covariance_.value();
    if (linear == 0.0 && angular == 0.0 && twist.size() == 6) {
      twist[0] = kStoppedVariance;
      twist[1] = kStoppedVariance;
      twist[5] = kStoppedVariance;
    }
    odometry.twist.twist.linear.x = linear;
    odometry.twist.twist.angular.z = angular;
    odometry.twist.covariance = covariance_matrix(twist);
    context().node->publish(odom_topic_.value(), std::move(odometry), QOS_DEFAULT);
  }

  if (context().node->publishes("tf")) {
    // odom → base TF: tf 토픽에 바로 낸다 (srf-tf 의 TransformBroadcaster 와 같은 토픽 · QoS — 엔진은 srf-tf 에 의존하지 않는다)
    msgs::TransformStamped transform;
    transform.header.stamp = time;
    transform.header.frame_id = odom_frame_.value();
    transform.child_frame_id = base_frame_.value();
    transform.transform.translation = {x_, y_, 0.0};
    transform.transform.rotation = math::from_yaw(yaw_);
    msgs::TFMessage message;
    message.transforms.push_back(transform);
    context().node->publish("tf", std::move(message), QOS_TF);
  }
}

}  // namespace srf_engine::control
