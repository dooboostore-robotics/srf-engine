#include "srf/nodes/arm_servo.hpp"

#include <utility>

#include "srf/qos.hpp"
#include "srf/urdf.hpp"
#include "srf/util/json.hpp"

namespace srf::nodes {

namespace {
bool positive(double value) { return value > 0.0; }
}  // namespace

ArmServo::ArmServo(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      base_link_(declare_parameter<std::string>("base_link", "base_link")),
      tip_link_(declare_parameter<std::string>("tip_link", "end_effector_link")),
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"},
          [](const std::vector<std::string>& value) { return value.size() == 4; })),
      gripper_joint_(declare_parameter<std::string>("gripper_joint", "gripper_left_joint")),
      lower_limits_(declare_parameter<std::vector<double>>("lower_limits", std::vector<double>{})),  // 비면 URDF 체인 기본값
      upper_limits_(declare_parameter<std::vector<double>>("upper_limits", std::vector<double>{})),
      max_joint_speed_(declare_parameter<double>("max_joint_speed", 1.0, positive)),
      max_joint_accel_(declare_parameter<double>("max_joint_accel", 4.0, positive)),
      frequency_(declare_parameter<double>("frequency", 100.0, positive)),
      input_timeout_(declare_parameter<double>("input_timeout", 0.5, positive)),
      target_topic_(declare_parameter<std::string>("target_topic", "arm_servo/target")),
      joint_target_topic_(declare_parameter<std::string>("joint_target_topic", "arm_servo/joint_target")),
      joint_states_topic_(declare_parameter<std::string>("joint_states_topic", "joint_states")),
      gripper_command_topic_(declare_parameter<std::string>("gripper_command_topic", "arm_joint_command")),  // mux 출력: 그리퍼 마지막 명령값
      command_topic_(declare_parameter<std::string>("command_topic", "arm_joint_command_servo")) {
  const manipulation::ArmChain defaults;
  for (std::size_t i = 0; i < 4; ++i) {
    lower_[i] = lower_limits_.value().size() == 4 ? lower_limits_.value()[i] : defaults.lower[i];
    upper_[i] = upper_limits_.value().size() == 4 ? upper_limits_.value()[i] : defaults.upper[i];
  }
  robot_description_subscription_ = subscribe<msgs::String>(
      "robot_description", [this](const msgs::String& message) { on_robot_description(message); }, QOS_LATCHED);
  joint_states_subscription_ = subscribe<msgs::JointState>(
      joint_states_topic_.value(), [this](const msgs::JointState& message) { on_joint_states(message); });
  gripper_command_subscription_ = subscribe<msgs::JointState>(
      gripper_command_topic_.value(), [this](const msgs::JointState& message) { on_gripper_command(message); }, QOS_COMMAND);
  target_subscription_ = subscribe<msgs::String>(
      target_topic_.value(), [this](const msgs::String& message) { on_target(message); }, QOS_COMMAND);
  joint_target_subscription_ = subscribe<msgs::JointState>(
      joint_target_topic_.value(), [this](const msgs::JointState& message) { on_joint_target(message); }, QOS_COMMAND);
  timer_ = create_timer(1.0 / frequency_.value(), [this] { tick(); });
  logger().info("ArmServo: target=%s joint_target=%s out=%s speed=%.2f accel=%.2f", target_topic_.value().c_str(),
                joint_target_topic_.value().c_str(), command_topic_.value().c_str(), max_joint_speed_.value(),
                max_joint_accel_.value());
}

ArmServo::~ArmServo() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void ArmServo::on_robot_description(const msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) return;
  robot_description_ = message.data;
  std::string error;
  try {
    chain_ = manipulation::ArmChain::from_urdf(parse_urdf(robot_description_), base_link_.value(), tip_link_.value(),
                                               joint_names_.value(), error);
  } catch (const std::exception& exception) {
    chain_.reset();
    error = std::string("URDF: ") + exception.what();
  }
  if (!chain_) {
    logger().error("ArmServo: %s", error.c_str());
    return;
  }
  chain_->lower = lower_;
  chain_->upper = upper_;
}

void ArmServo::on_joint_states(const msgs::JointState& message) {
  std::array<double, 4> joints{};
  std::size_t found = 0;
  std::optional<double> gripper;
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    for (std::size_t j = 0; j < 4; ++j) {
      if (message.name[i] == joint_names_.value()[j]) joints[j] = message.position[i], ++found;
    }
    if (message.name[i] == gripper_joint_.value()) gripper = message.position[i];
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (found == 4) measured_ = joints;
  if (!gripper_ && gripper) gripper_ = gripper;  // 명령을 아직 못 봤으면 잰 값
}

void ArmServo::on_gripper_command(const msgs::JointState& message) {
  // 잰 값이 아니라 명령값을 지킨다 — 물건을 쥔 그리퍼는 덜 닫힌 채로 재여서 잰 값을 내면 놓친다
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    if (message.name[i] != gripper_joint_.value()) continue;
    std::lock_guard<std::mutex> lock(mutex_);
    gripper_ = message.position[i];
  }
}

std::array<double, 4> ArmServo::seed_locked() const {
  if (active_) return {output_[0].position, output_[1].position, output_[2].position, output_[3].position};
  return measured_ ? *measured_ : std::array<double, 4>{};
}

void ArmServo::set_goal_locked(const std::array<double, 4>& goal) {
  for (std::size_t i = 0; i < 4; ++i) goal_[i] = std::clamp(goal[i], lower_[i], upper_[i]);
  last_input_ = now();
  stopping_ = false;
}

void ArmServo::warn_throttled(const char* format, const std::string& text) {
  if (now() - last_warn_ < 1.0) return;
  last_warn_ = now();
  logger().warn(format, text.c_str());
}

void ArmServo::on_target(const msgs::String& message) {
  const auto json = Json::parse(message.data);
  if (!json || !json->is_object() || !json->contains("x") || !json->contains("y") || !json->contains("z")) {
    std::lock_guard<std::mutex> lock(mutex_);
    warn_throttled("ArmServo: target JSON 이 아니다 ({\"x\",\"y\",\"z\",\"pitch\"}): %s", message.data);
    return;
  }
  const msgs::Vector3 point{(*json)["x"].as_double(), (*json)["y"].as_double(), (*json)["z"].as_double()};
  const double pitch = (*json)["pitch"].as_double();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!measured_) return;  // joint_states 전에는 시작점을 모른다
  if (!chain_) {
    warn_throttled("ArmServo: %s", "URDF 체인이 아직 없다 (robot_description)");
    return;
  }
  const auto seed = seed_locked();
  std::array<double, 4> solution{};
  std::string why;
  if (!chain_->ik(point, pitch, seed, solution, why, true)) {
    warn_throttled("ArmServo: IK 실패 — 그 자리를 지킨다: %s", why);
    set_goal_locked(active_ ? goal_ : seed);  // 하던 목표 (처음이면 지금 자세) 를 지킨다
    return;
  }
  set_goal_locked(solution);
}

void ArmServo::on_joint_target(const msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!measured_) return;
  std::array<double, 4> goal = seed_locked();
  std::size_t found = 0;
  for (std::size_t i = 0; i < message.position.size(); ++i) {
    if (message.name.empty()) {
      if (i < 4) goal[i] = message.position[i], ++found;
      continue;
    }
    for (std::size_t j = 0; j < 4 && i < message.name.size(); ++j) {
      if (message.name[i] == joint_names_.value()[j]) goal[j] = message.position[i], ++found;
    }
  }
  if (found == 0) return;
  set_goal_locked(goal);
}

void ArmServo::tick() {
  const double current = now();
  double dt = last_tick_ < 0.0 ? 1.0 / frequency_.value() : current - last_tick_;
  last_tick_ = current;
  dt = std::clamp(dt, 0.0, 0.2);

  std::lock_guard<std::mutex> lock(mutex_);
  const bool fresh = current - last_input_ <= input_timeout_.value();
  if (!active_) {
    if (!fresh || !measured_) return;
    for (std::size_t i = 0; i < 4; ++i) output_[i] = {std::clamp((*measured_)[i], lower_[i], upper_[i]), 0.0};  // 잰 자세에서 시작 — 튀지 않게
    active_ = true;
  }
  const double accel = max_joint_accel_.value();
  if (!fresh && !stopping_) {
    // 끊겼다: 지금 속도로 설 수 있는 곳 (v·|v| / 2a) 을 목표로 감속
    for (std::size_t i = 0; i < 4; ++i) {
      const double v = output_[i].velocity;
      goal_[i] = std::clamp(output_[i].position + v * std::abs(v) / (2.0 * accel), lower_[i], upper_[i]);
    }
    stopping_ = true;
  }
  bool moving = false;
  msgs::JointState command;
  command.header.stamp = current;
  for (std::size_t i = 0; i < 4; ++i) {
    output_[i] = servo_step(output_[i], goal_[i], dt, max_joint_speed_.value(), accel);
    if (output_[i].position < lower_[i] || output_[i].position > upper_[i]) {
      output_[i] = {std::clamp(output_[i].position, lower_[i], upper_[i]), 0.0};
    }
    moving = moving || output_[i].velocity != 0.0 || output_[i].position != goal_[i];
    command.name.push_back(joint_names_.value()[i]);
    command.position.push_back(output_[i].position);
  }
  if (gripper_) {
    command.name.push_back(gripper_joint_.value());
    command.position.push_back(*gripper_);
  }
  publish(command_topic_.value(), command, QOS_COMMAND);
  if (stopping_ && !moving) active_ = stopping_ = false;  // 섰다 — 내기를 멈춰 mux 가 아래 (MoveIt) 로 넘긴다
}

}  // namespace srf::nodes
