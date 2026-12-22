#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/control/controller_manager_node.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"

#include "test_framework.hpp"

namespace {

const std::vector<std::string>& arm_joints() {
  static const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4",
                                               "gripper_left_joint"};
  return joints;
}

class MockArmSystem final : public srf_engine::control::Control {
 public:
  MockArmSystem() {
    for (const auto& joint : arm_joints()) {
      state_[joint] = std::make_shared<srf_engine::control::StateInterface>(joint + "/position");
      command_[joint] = std::make_shared<srf_engine::control::CommandInterface>(joint + "/position");
    }
    wheel_left_ = std::make_shared<srf_engine::control::StateInterface>("wheel_left_joint/position");
    wheel_right_ = std::make_shared<srf_engine::control::StateInterface>("wheel_right_joint/position");
    wheel_left_velocity_ =
        std::make_shared<srf_engine::control::StateInterface>("wheel_left_joint/velocity");
    wheel_right_velocity_ =
        std::make_shared<srf_engine::control::StateInterface>("wheel_right_joint/velocity");
    wheel_left_command_ =
        std::make_shared<srf_engine::control::CommandInterface>("wheel_left_joint/velocity");
    wheel_right_command_ =
        std::make_shared<srf_engine::control::CommandInterface>("wheel_right_joint/velocity");
  }

  std::vector<std::shared_ptr<srf_engine::control::StateInterface>> export_state_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::control::StateInterface>> result;
    for (const auto& [joint, state] : state_) {
      (void)joint;
      result.push_back(state);
    }
    result.push_back(wheel_left_);
    result.push_back(wheel_right_);
    result.push_back(wheel_left_velocity_);
    result.push_back(wheel_right_velocity_);
    return result;
  }

  std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> export_command_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> result;
    for (const auto& [joint, command] : command_) {
      (void)joint;
      result.push_back(command);
    }
    result.push_back(wheel_left_command_);
    result.push_back(wheel_right_command_);
    return result;
  }

  bool read(double time, double period) override {
    (void)time;
    left_angle_ += wheel_left_command_->get() * period;
    right_angle_ += wheel_right_command_->get() * period;
    // 실기 엔코더처럼 바퀴 위치가 제어 주기보다 드물게 바뀔 수 있다 (encoder_every 주기마다)
    if (++reads_ % encoder_every.load() == 0) {
      wheel_left_->set(left_angle_);
      wheel_right_->set(right_angle_);
    }
    wheel_left_velocity_->set(wheel_left_command_->get());
    wheel_right_velocity_->set(wheel_right_command_->get());
    for (const auto& [joint, command] : command_) {
      state_[joint]->set(command->get());
    }
    return true;
  }

  bool write(double time, double period) override {
    (void)time;
    (void)period;
    return true;
  }

  [[nodiscard]] double command(const std::string& joint) const {
    const auto it = command_.find(joint);
    return it == command_.end() ? 0.0 : it->second->get();
  }
  [[nodiscard]] double wheel_command(const std::string& joint) const {
    if (joint == "left") return wheel_left_command_->get();
    if (joint == "right") return wheel_right_command_->get();
    return 0.0;
  }

 private:
  std::map<std::string, std::shared_ptr<srf_engine::control::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<srf_engine::control::CommandInterface>> command_;
  std::shared_ptr<srf_engine::control::StateInterface> wheel_left_;
  std::shared_ptr<srf_engine::control::StateInterface> wheel_right_;
  std::shared_ptr<srf_engine::control::StateInterface> wheel_left_velocity_;
  std::shared_ptr<srf_engine::control::StateInterface> wheel_right_velocity_;
  std::shared_ptr<srf_engine::control::CommandInterface> wheel_left_command_;
  std::shared_ptr<srf_engine::control::CommandInterface> wheel_right_command_;
  double left_angle_ = 0.0;
  double right_angle_ = 0.0;
  long reads_ = 0;

 public:
  std::atomic<int> encoder_every{1};

 private:
};

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                            std::chrono::duration<double>(seconds));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

}  // namespace

SRF_TEST(control_manager_jsb_jtc_and_switch) {
  srf_engine::Context context;
  MockArmSystem* hardware = nullptr;
  srf_engine::control::ControlRegistry hardware_registry;
  hardware_registry.add("test/MockArmSystem", [&hardware] {
    auto system = std::make_unique<MockArmSystem>();
    hardware = system.get();
    return system;
  });

  srf_engine::control::ControllerManagerNode manager(
      context, "controller_manager",
      {{"update_rate", 50.0},
       {"hardware.plugin", std::string("test/MockArmSystem")},
       {"controller_plugins",
        std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller",
                                 "diff_drive_controller", "arm_command_controller"}},
       {"joint_state_broadcaster.type",
        std::string("joint_state_broadcaster/JointStateBroadcaster")},
       {"joint_trajectory_controller.type",
        std::string("joint_trajectory_controller/JointTrajectoryController")},
       {"joint_trajectory_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
       {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
       {"diff_drive_controller.wheel_separation", 0.2},
       {"diff_drive_controller.wheel_radius", 0.05},
       {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
       {"diff_drive_controller.odom_topic", std::string("odom")},
       {"diff_drive_controller.publish_tf", false},
       {"arm_command_controller.type",
        std::string("forward_command_controller/ForwardCommandController")},
       {"arm_command_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
       {"arm_command_controller.command_topic", std::string("arm_joint_command")},
       {"arm_command_controller.auto_activate", false}},
      hardware_registry);
  CHECK(hardware != nullptr);
  CHECK(manager.state_of("joint_state_broadcaster") ==
        srf_engine::control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("joint_trajectory_controller") ==
        srf_engine::control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("diff_drive_controller") ==
        srf_engine::control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("arm_command_controller") ==
        srf_engine::control::ControllerManagerNode::State::Inactive);

  srf_engine::Node monitor(context, "monitor");
  std::atomic<int> joint_states{0};
  monitor.subscribe<srf_engine::msgs::JointState>(
      "joint_states",
      [&](const srf_engine::msgs::JointState& message) { joint_states.store(static_cast<int>(message.name.size())); });
  CHECK(wait_until([&] { return joint_states.load() >= 6; }, 2.0));
  std::atomic<double> odom_x{0.0};  // 구독 콜백(실행기 스레드)이 쓰고 이 스레드가 읽는다
  monitor.subscribe<srf_engine::msgs::Odometry>(
      "odom", [&](const srf_engine::msgs::Odometry& message) { odom_x = message.pose.pose.position.x; });
  srf_engine::msgs::Twist drive;
  drive.linear.x = 0.2;
  monitor.publish("cmd_vel", drive, srf_engine::QOS_COMMAND);
  CHECK(wait_until(
      [&] {
        return std::abs(hardware->wheel_command("left") - 4.0) < 1e-6 &&
               std::abs(hardware->wheel_command("right") - 4.0) < 1e-6;
      },
      2.0));
  CHECK(wait_until([&] { return odom_x.load() > 0.01; }, 2.0));
  // 엔코더가 3 주기마다 바뀌어도 odom 속도는 실제 0.2 m/s 근처 (예전엔 0 과 0.6 을 오갔다 → EKF 가 거리를 잘못 셌다)
  hardware->encoder_every = 3;
  std::atomic<double> v_min{1e9}, v_max{-1e9};
  std::atomic<int> v_count{0};
  auto speed = monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) {
    const double v = message.twist.twist.linear.x;
    if (v_count.fetch_add(1) < 3) return;  // 바꾼 직후 몇 개는 건너뛴다
    if (v < v_min.load()) v_min = v;
    if (v > v_max.load()) v_max = v;
  });
  for (int i = 0; i < 16; ++i) {  // 명령 시간 제한에 걸려 멈추지 않게 계속 보낸다
    monitor.publish("cmd_vel", drive, srf_engine::QOS_COMMAND);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  CHECK(v_count.load() > 5);
  if (!(v_min.load() > 0.15 && v_max.load() < 0.25)) std::fprintf(stderr, "odom v %.3f..%.3f (%d)\n", v_min.load(), v_max.load(), v_count.load());
  CHECK(v_min.load() > 0.15 && v_max.load() < 0.25);
  hardware->encoder_every = 1;

  const auto list = context.services().call<srf_engine::control::ListControllersRequest,
                                             srf_engine::control::ListControllersResponse>(
      "controller_manager/list_controllers", {});
  CHECK_EQ(4u, list.name.size());
  CHECK_EQ(4u, list.type.size());
  CHECK_EQ(4u, list.state.size());

  // 등록된 내장 컨트롤러 타입이 모두 나오고 base class 가 한 칸씩 붙는다
  const auto types = context.services().call<srf_engine::control::ListControllerTypesRequest,
                                              srf_engine::control::ListControllerTypesResponse>(
      "controller_manager/list_controller_types", {});
  CHECK_EQ(types.types.size(), types.base_classes.size());
  for (const char* type : {"joint_state_broadcaster/JointStateBroadcaster",
                           "joint_trajectory_controller/JointTrajectoryController",
                           "forward_command_controller/ForwardCommandController",
                           "diff_drive_controller/DiffDriveController"}) {
    CHECK(std::find(types.types.begin(), types.types.end(), type) != types.types.end());
  }
  for (const auto& base : types.base_classes) CHECK_EQ(std::string("controller_interface::ControllerInterface"), base);

  srf_engine::ActionClient<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                              srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                              srf_engine::msgs::control::FollowJointTrajectoryResult>
      client(context, "joint_trajectory_controller/follow_joint_trajectory");
  srf_engine::msgs::control::FollowJointTrajectoryGoal goal;
  goal.trajectory.header = srf_engine::msgs::Header{context.now(), "base_link"};
  goal.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  for (int index = 0; index <= 4; ++index) {
    srf_engine::msgs::control::JointTrajectoryPoint point;
    const double t = static_cast<double>(index) / 4.0;
    point.positions = {0.4 * t, 0.2 * t, -0.2 * t, 0.1 * t, 0.0};
    point.time_from_start = 0.2 * t;
    goal.trajectory.points.push_back(point);
  }
  goal.goal_time_tolerance = 0.2;
  const auto handle = client.send_goal(goal);
  const auto result = handle->result(5.0);
  CHECK(result.status == srf_engine::GoalStatus::Succeeded);
  CHECK(result.result.has_value());
  CHECK_EQ(srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL,
           std::any_cast<srf_engine::msgs::control::FollowJointTrajectoryResult>(result.result).error_code);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.4) < 1e-6; }, 2.0));

  // 첫 점이 0 초가 아닌 궤적: 그 전까지는 관절마다 자기 첫 점이다 (예전에는 1 번 관절의 점들을 관절 순서로 냈다 → joint2 가 0.35)
  {
    srf_engine::msgs::control::FollowJointTrajectoryGoal late;
    late.trajectory.header = srf_engine::msgs::Header{context.now(), "base_link"};
    late.trajectory.joint_names = goal.trajectory.joint_names;
    late.trajectory.points.resize(2);
    late.trajectory.points[0].positions = {0.3, -0.5, 0.2, 0.1, 0.0};
    late.trajectory.points[0].time_from_start = 0.4;
    late.trajectory.points[1].positions = {0.35, -0.5, 0.2, 0.1, 0.0};
    late.trajectory.points[1].time_from_start = 0.5;
    late.goal_time_tolerance = 0.2;
    const auto late_handle = client.send_goal(late);
    CHECK(!wait_until([&] { return std::abs(hardware->command("joint2") - 0.35) < 1e-6; }, 0.3));
    CHECK(late_handle->result(5.0).status == srf_engine::GoalStatus::Succeeded);
    CHECK(std::abs(hardware->command("joint2") + 0.5) < 1e-6);
  }

  // JTC가 command interface를 잡고 있는 동안 forward controller를 켜면 충돌한다.
  CHECK(!manager.switch_controller({"arm_command_controller"}, {}, 1));
  CHECK(manager.state_of("arm_command_controller") ==
        srf_engine::control::ControllerManagerNode::State::Inactive);

  // JTC를 내리고 forward controller를 켜면 수동 토픽이 하드웨어로 간다.
  CHECK(manager.switch_controller({"arm_command_controller"}, {"joint_trajectory_controller"}, 1));
  srf_engine::msgs::JointState command;
  command.name = {"joint1", "joint2", "joint3", "joint4"};
  command.position = {0.11, 0.22, 0.33, 0.44};
  monitor.publish("arm_joint_command", command);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.11) < 1e-6; }, 2.0));
  CHECK(wait_until([&] { return std::abs(hardware->command("joint4") - 0.44) < 1e-6; }, 2.0));
}
