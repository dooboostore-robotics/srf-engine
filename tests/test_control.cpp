#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "srf/action.hpp"
#include "srf/context.hpp"
#include "srf/nodes/moveit/move_group.hpp"
#include "srf/nodes/moveit/moveit_executor.hpp"
#include "srf/nodes/moveit/moveit_planner.hpp"
#include "srf/nodes/arm_servo.hpp"
#include "srf/msgs/control_msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/node.hpp"
#include "srf/qos.hpp"
#include "srf/time/time.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/urdf.hpp"

#include "test_framework.hpp"

namespace {

using srf::ParamValue;

const char* kArmUrdf = R"(
<robot name="test_arm">
  <link name="base_link"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link1"/>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.1 0 0" rpy="0 1.5707963 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link2"/>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 0.1" rpy="0 -1.5707963 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link3"/>
  <joint name="joint4" type="revolute">
    <parent link="link3"/><child link="end_effector_link"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="end_effector_link"/>
</robot>
)";

const std::vector<std::string>& arm_joints() {
  static const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4",
                                               "gripper_left_joint"};
  return joints;
}

class MockArmSystem final : public srf::control::Control {
 public:
  MockArmSystem() {
    for (const auto& joint : arm_joints()) {
      state_[joint] = std::make_shared<srf::control::StateInterface>(joint + "/position");
      command_[joint] = std::make_shared<srf::control::CommandInterface>(joint + "/position");
    }
    wheel_left_ = std::make_shared<srf::control::StateInterface>("wheel_left_joint/position");
    wheel_right_ = std::make_shared<srf::control::StateInterface>("wheel_right_joint/position");
    wheel_left_velocity_ =
        std::make_shared<srf::control::StateInterface>("wheel_left_joint/velocity");
    wheel_right_velocity_ =
        std::make_shared<srf::control::StateInterface>("wheel_right_joint/velocity");
    wheel_left_command_ =
        std::make_shared<srf::control::CommandInterface>("wheel_left_joint/velocity");
    wheel_right_command_ =
        std::make_shared<srf::control::CommandInterface>("wheel_right_joint/velocity");
  }

  std::vector<std::shared_ptr<srf::control::StateInterface>> export_state_interfaces() override {
    std::vector<std::shared_ptr<srf::control::StateInterface>> result;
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

  std::vector<std::shared_ptr<srf::control::CommandInterface>> export_command_interfaces() override {
    std::vector<std::shared_ptr<srf::control::CommandInterface>> result;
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
  std::map<std::string, std::shared_ptr<srf::control::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<srf::control::CommandInterface>> command_;
  std::shared_ptr<srf::control::StateInterface> wheel_left_;
  std::shared_ptr<srf::control::StateInterface> wheel_right_;
  std::shared_ptr<srf::control::StateInterface> wheel_left_velocity_;
  std::shared_ptr<srf::control::StateInterface> wheel_right_velocity_;
  std::shared_ptr<srf::control::CommandInterface> wheel_left_command_;
  std::shared_ptr<srf::control::CommandInterface> wheel_right_command_;
  double left_angle_ = 0.0;
  double right_angle_ = 0.0;
  long reads_ = 0;

 public:
  std::atomic<int> encoder_every{1};

 private:
};

class FakeKinematics final : public srf::moveit::MoveItKinematicsPlugin {
 public:
  srf::moveit::KinematicsResult search_position_ik(
      const srf::moveit::KinematicsQuery& query) const override {
    (void)query;
    srf::moveit::KinematicsResult result;
    result.success = true;
    result.solution = {0.1, 0.2, 0.3, 0.4};
    return result;
  }
  srf::msgs::Vector3 get_position_fk(const std::array<double, 4>& joints) const override {
    (void)joints;
    return {};
  }
  [[nodiscard]] std::string type() const override { return "test/FakeKinematics"; }
};

class FakePlanner final : public srf::moveit::MoveItPlannerPlugin {
 public:
  srf::moveit::PlanningResult plan(const srf::moveit::PlanningRequest& request) override {
    srf::moveit::PlanningResult result;
    result.success = true;
    constexpr int kPoints = 5;
    for (int index = 0; index < kPoints; ++index) {
      const double t = static_cast<double>(index) / (kPoints - 1);
      srf::manipulation::TrajectoryPoint point;
      for (std::size_t joint = 0; joint < 4; ++joint) {
        point.position[joint] = request.start[joint] + (request.goal[joint] - request.start[joint]) * t;
      }
      point.time = 0.2 * t;
      result.trajectory.points.push_back(point);
    }
    result.trajectory.duration = 0.2;
    return result;
  }
  [[nodiscard]] std::string type() const override { return "test/FakePlanner"; }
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
  srf::Context context;
  MockArmSystem* hardware = nullptr;
  srf::control::ControlRegistry hardware_registry;
  hardware_registry.add("test/MockArmSystem", [&hardware] {
    auto system = std::make_unique<MockArmSystem>();
    hardware = system.get();
    return system;
  });

  srf::control::ControllerManager manager(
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
        srf::control::ControllerManager::State::Active);
  CHECK(manager.state_of("joint_trajectory_controller") ==
        srf::control::ControllerManager::State::Active);
  CHECK(manager.state_of("diff_drive_controller") ==
        srf::control::ControllerManager::State::Active);
  CHECK(manager.state_of("arm_command_controller") ==
        srf::control::ControllerManager::State::Inactive);

  srf::Node monitor(context, "monitor");
  std::atomic<int> joint_states{0};
  monitor.subscribe<srf::msgs::JointState>(
      "joint_states",
      [&](const srf::msgs::JointState& message) { joint_states.store(static_cast<int>(message.name.size())); });
  CHECK(wait_until([&] { return joint_states.load() >= 6; }, 2.0));
  std::atomic<double> odom_x{0.0};  // 구독 콜백(실행기 스레드)이 쓰고 이 스레드가 읽는다
  monitor.subscribe<srf::msgs::Odometry>(
      "odom", [&](const srf::msgs::Odometry& message) { odom_x = message.pose.pose.position.x; });
  srf::msgs::Twist drive;
  drive.linear.x = 0.2;
  monitor.publish("cmd_vel", drive, srf::QOS_COMMAND);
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
  auto speed = monitor.subscribe<srf::msgs::Odometry>("odom", [&](const srf::msgs::Odometry& message) {
    const double v = message.twist.twist.linear.x;
    if (v_count.fetch_add(1) < 3) return;  // 바꾼 직후 몇 개는 건너뛴다
    if (v < v_min.load()) v_min = v;
    if (v > v_max.load()) v_max = v;
  });
  for (int i = 0; i < 16; ++i) {  // 명령 시간 제한에 걸려 멈추지 않게 계속 보낸다
    monitor.publish("cmd_vel", drive, srf::QOS_COMMAND);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  CHECK(v_count.load() > 5);
  if (!(v_min.load() > 0.15 && v_max.load() < 0.25)) std::fprintf(stderr, "odom v %.3f..%.3f (%d)\n", v_min.load(), v_max.load(), v_count.load());
  CHECK(v_min.load() > 0.15 && v_max.load() < 0.25);
  hardware->encoder_every = 1;

  const auto list = context.services().call<srf::control::ListControllersRequest,
                                             srf::control::ListControllersResponse>(
      "controller_manager/list_controllers", {});
  CHECK_EQ(4u, list.name.size());
  CHECK_EQ(4u, list.type.size());
  CHECK_EQ(4u, list.state.size());

  srf::ActionClient<srf::msgs::control::FollowJointTrajectoryGoal,
                              srf::msgs::control::FollowJointTrajectoryFeedback,
                              srf::msgs::control::FollowJointTrajectoryResult>
      client(context, "joint_trajectory_controller/follow_joint_trajectory");
  srf::msgs::control::FollowJointTrajectoryGoal goal;
  goal.trajectory.header = srf::msgs::Header{context.now(), "base_link"};
  goal.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  for (int index = 0; index <= 4; ++index) {
    srf::msgs::control::JointTrajectoryPoint point;
    const double t = static_cast<double>(index) / 4.0;
    point.positions = {0.4 * t, 0.2 * t, -0.2 * t, 0.1 * t, 0.0};
    point.time_from_start = 0.2 * t;
    goal.trajectory.points.push_back(point);
  }
  goal.goal_time_tolerance = 0.2;
  const auto handle = client.send_goal(goal);
  const auto result = handle->result(5.0);
  CHECK(result.status == srf::GoalStatus::Succeeded);
  CHECK(result.result.has_value());
  CHECK_EQ(srf::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL,
           std::any_cast<srf::msgs::control::FollowJointTrajectoryResult>(result.result).error_code);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.4) < 1e-6; }, 2.0));

  // JTC가 command interface를 잡고 있는 동안 forward controller를 켜면 충돌한다.
  CHECK(!manager.switch_controller({"arm_command_controller"}, {}, 1));
  CHECK(manager.state_of("arm_command_controller") ==
        srf::control::ControllerManager::State::Inactive);

  // JTC를 내리고 forward controller를 켜면 수동 토픽이 하드웨어로 간다.
  CHECK(manager.switch_controller({"arm_command_controller"}, {"joint_trajectory_controller"}, 1));
  srf::msgs::JointState command;
  command.name = {"joint1", "joint2", "joint3", "joint4"};
  command.position = {0.11, 0.22, 0.33, 0.44};
  monitor.publish("arm_joint_command", command);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.11) < 1e-6; }, 2.0));
  CHECK(wait_until([&] { return std::abs(hardware->command("joint4") - 0.44) < 1e-6; }, 2.0));
}

SRF_TEST(moveit_move_group_action_with_plugins) {
  srf::Context context;
  MockArmSystem* hardware = nullptr;
  srf::control::ControlRegistry hardware_registry;
  hardware_registry.add("test/MockArmSystem", [&hardware] {
    auto system = std::make_unique<MockArmSystem>();
    hardware = system.get();
    return system;
  });
  srf::control::ControllerManager manager(
      context, "controller_manager",
      {{"update_rate", 50.0},
       {"hardware.plugin", std::string("test/MockArmSystem")},
       {"controller_plugins",
        std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller"}},
       {"joint_state_broadcaster.type",
        std::string("joint_state_broadcaster/JointStateBroadcaster")},
       {"joint_trajectory_controller.type",
        std::string("joint_trajectory_controller/JointTrajectoryController")},
       {"joint_trajectory_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}}},
      hardware_registry);

  srf::moveit::KinematicsRegistry kinematics;
  kinematics.add("test/FakeKinematics", [] { return std::make_unique<FakeKinematics>(); });
  srf::moveit::PlannerRegistry planners;
  planners.add("test/FakePlanner", [] { return std::make_unique<FakePlanner>(); });
  const std::map<std::string, ParamValue> moveit_parameters{
      {"base_link", std::string("base_link")},
      {"tip_link", std::string("end_effector_link")},
      {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
      {"lower_limits", std::vector<double>{-3.14, -3.14, -3.14, -3.14}},
      {"upper_limits", std::vector<double>{3.14, 3.14, 3.14, 3.14}},
      {"kinematics.plugin", std::string("test/FakeKinematics")},
      {"planner.plugin", std::string("test/FakePlanner")},
      {"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
      {"controller_manager.action",
       std::string("joint_trajectory_controller/follow_joint_trajectory")}};
  srf::moveit::MoveItPlanner planner(context, "moveit_planner", moveit_parameters, kinematics,
                                     planners);
  srf::moveit::MoveItExecutor executor(context, "moveit_executor", moveit_parameters);
  srf::moveit::MoveGroup move(context, "move_group", moveit_parameters);

  srf::Node sim(context, "sim");
  std::atomic<int> state_messages{0};
  std::atomic<int> joint_states{0};
  sim.subscribe<srf::msgs::String>(
      "moveit_state", [&](const srf::msgs::String&) { state_messages.fetch_add(1); });
  sim.subscribe<srf::msgs::JointState>(
      "joint_states", [&](const srf::msgs::JointState& message) {
        joint_states.store(static_cast<int>(message.name.size()));
      });
  sim.publish("robot_description", srf::msgs::String{kArmUrdf}, srf::QOS_LATCHED);
  CHECK(wait_until([&] { return state_messages.load() > 0 && joint_states.load() >= 4; }, 2.0));

  srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                      srf::msgs::moveit::MoveGroupResult>
      client(context, srf::msgs::moveit::MOVE_ACTION);
  srf::msgs::moveit::MoveGroupGoal goal;
  goal.joint_goal = {0.1, 0.2, 0.3, 0.4};
  goal.cartesian = false;
  const auto handle = client.send_goal(goal);
  const auto action_result = handle->result(5.0);
  CHECK(action_result.status == srf::GoalStatus::Succeeded);
  CHECK(action_result.result.has_value());
  const auto move_result = std::any_cast<srf::msgs::moveit::MoveGroupResult>(action_result.result);
  CHECK_EQ(srf::msgs::moveit::MoveGroupResult::NONE, move_result.error_code);
  CHECK_EQ(5u, move_result.trajectory.points.size());
  CHECK(wait_until([&] { return std::abs(hardware->command("joint4") - 0.4) < 1e-6; }, 2.0));

  // plan_only는 컨트롤러를 움직이지 않고 궤적만 돌려준다.
  srf::msgs::moveit::MoveGroupGoal plan_only;
  plan_only.joint_goal = {0.0, 0.0, 0.0, 0.0};
  plan_only.plan_only = true;
  const auto plan_handle = client.send_goal(plan_only);
  const auto plan_result = plan_handle->result(5.0);
  CHECK(plan_result.status == srf::GoalStatus::Succeeded);
  CHECK_EQ(srf::msgs::moveit::MoveGroupResult::NONE,
           std::any_cast<srf::msgs::moveit::MoveGroupResult>(plan_result.result).error_code);
}

namespace {

// OpenMANIPULATOR-X (turtlebot3_manipulation)의 실제 체인과 같은 기하.
const char* kOpenManipulatorUrdf = R"(
<robot name="open_manipulator_x_test">
  <link name="base_link"/>
  <joint name="base_fixed" type="fixed">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="-0.092 0 0.091" rpy="0 0 0"/>
  </joint>
  <link name="link1"/>
  <joint name="joint1" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.012 0 0.017" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2.827433388230814" upper="2.827433388230814" effort="1" velocity="4.8"/>
  </joint>
  <link name="link2"/>
  <joint name="joint2" type="revolute">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 0.0595" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.790707812546182" upper="1.5707963267948966" effort="1" velocity="4.8"/>
  </joint>
  <link name="link3"/>
  <joint name="joint3" type="revolute">
    <parent link="link3"/><child link="link4"/>
    <origin xyz="0.024 0 0.128" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-0.9424777960769379" upper="1.382300767579509" effort="1" velocity="4.8"/>
  </joint>
  <link name="link4"/>
  <joint name="joint4" type="revolute">
    <parent link="link4"/><child link="link5"/>
    <origin xyz="0.124 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.790707812546182" upper="2.0420352248333655" effort="1" velocity="4.8"/>
  </joint>
  <link name="link5"/>
  <joint name="end_effector_joint" type="fixed">
    <parent link="link5"/><child link="end_effector_link"/>
    <origin xyz="0.126 0 0" rpy="0 0 0"/>
  </joint>
  <link name="end_effector_link"/>
</robot>
)";

}  // namespace

SRF_TEST(arm_chain_analytic_ik_roundtrip) {
  const auto robot = srf::parse_urdf(kOpenManipulatorUrdf);
  std::string error;
  auto chain = srf::manipulation::ArmChain::from_urdf(
      robot, "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) {
    return;
  }
  const auto zero = chain->fk({0.0, 0.0, 0.0, 0.0});
  CHECK_NEAR(0.194, zero.translation.x, 1e-9);
  CHECK_NEAR(0.0, zero.translation.y, 1e-9);
  CHECK_NEAR(0.2955, zero.translation.z, 1e-9);

  const std::array<std::array<double, 4>, 5> samples{{
      {0.0, 0.0, 0.0, 0.0},
      {0.5, -1.2, 1.0, 0.5},
      {0.0, -0.4, 1.0, 0.4},   // 접힌 자세: radial < 0
      {-1.0, 0.3, -0.5, 0.6},
      {2.5, -0.9, 0.4, 0.9},   // q1 > 90°
  }};
  for (const auto& q : samples) {
    const double pitch = q[1] + q[2] + q[3];
    const auto target = chain->tcp(q);
    std::array<double, 4> solution{};
    std::string why;
    CHECK(chain->ik(target, pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
    if (!why.empty()) {
      continue;
    }
    const auto tip = chain->fk(solution);
    CHECK_NEAR(target.x, tip.translation.x, 1e-6);
    CHECK_NEAR(target.y, tip.translation.y, 1e-6);
    CHECK_NEAR(target.z, tip.translation.z, 1e-6);
    CHECK_NEAR(pitch, chain->pitch_down(solution), 1e-6);
  }

  std::array<double, 4> solution{};
  std::string why;
  CHECK(!chain->ik({0.6, 0.0, 0.4}, 0.6, {0.0, 0.0, 0.0, 0.0}, solution, why));
  CHECK(why.find("workspace") != std::string::npos);

  // 2026-11 재현 타겟: 위치는 workspace 안이지만 wrist(q4) 한계를 넘는다.
  CHECK(!chain->ik({-0.1466, 0.0048, 0.2003}, 82.88 * 3.14159265358979323846 / 180.0,
                   {0.0, 0.0, 0.0, 0.0}, solution, why));
  CHECK(why.find("joint4") != std::string::npos);

  // joint3 한계를 0.4° 넘는 목표: 한계로 스냅하되 2 mm / 0.57° 안이면 받는다.
  const srf::msgs::Vector3 edge{0.1851, 0.0594, 0.325};
  const double edge_pitch = -78.18 * 3.14159265358979323846 / 180.0;
  CHECK(chain->ik(edge, edge_pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
  const auto edge_tip = chain->fk(solution);
  CHECK_NEAR(edge.x, edge_tip.translation.x, 2e-3);
  CHECK_NEAR(edge.y, edge_tip.translation.y, 2e-3);
  CHECK_NEAR(edge.z, edge_tip.translation.z, 2e-3);
  CHECK_NEAR(edge_pitch, chain->pitch_down(solution), 1e-2);
  for (std::size_t i = 0; i < 4; ++i) {
    CHECK(solution[i] >= chain->lower[i] - 1e-9);
    CHECK(solution[i] <= chain->upper[i] + 1e-9);
  }
}

// arm_servo 의 한 걸음: 속도·가속 한계를 지키고, 넘어가지 않고 목표에 서며, 반대로 바뀐 목표에는 감속 뒤 돌아선다
SRF_TEST(arm_servo_step_limits) {
  const double dt = 0.01, vmax = 1.0, amax = 4.0;
  srf::nodes::ServoAxis axis;
  int steps = 0;
  for (; steps < 1000 && (axis.position != 1.0 || axis.velocity != 0.0); ++steps) {
    const auto next = srf::nodes::servo_step(axis, 1.0, dt, vmax, amax);
    CHECK(std::abs(next.velocity) <= vmax + 1e-9);
    CHECK(std::abs(next.velocity - axis.velocity) <= 2.0 * amax * dt + 1e-9);  // 마지막 붙임만 2·a·dt 까지
    CHECK(next.position <= 1.0 + 1e-12);
    axis = next;
  }
  CHECK_NEAR(1.0, axis.position, 0.0);
  CHECK_NEAR(0.0, axis.velocity, 0.0);
  CHECK(steps < 150);  // 이론값 1.25 s (가속 0.25 · 등속 0.75 · 감속 0.25)

  // 최고속으로 + 쪽에 가다가 목표가 뒤로 바뀌면: 한 걸음에 a·dt 만 줄인다
  axis = {0.0, vmax};
  const auto turn = srf::nodes::servo_step(axis, -1.0, dt, vmax, amax);
  CHECK_NEAR(vmax - amax * dt, turn.velocity, 1e-9);
  for (int i = 0; i < 1000; ++i) axis = srf::nodes::servo_step(axis, -1.0, dt, vmax, amax);
  CHECK_NEAR(-1.0, axis.position, 0.0);
  CHECK_NEAR(0.0, axis.velocity, 0.0);
}

// arm_servo 노드: 잰 자세에서 시작 (튀지 않음) · 그리퍼 유지 · 끝점 목표는 IK · 입력이 끊기면 서고 내기를 멈춘다
SRF_TEST(arm_servo_follows_and_releases) {
  auto time_source = std::make_shared<srf::SimulatedTimeSource>();
  srf::Context::Options options;
  options.time_source = time_source;
  srf::Context context(options);
  srf::nodes::ArmServo servo(context, "arm_servo");
  srf::Node io(context, "arm_servo_io");
  std::vector<srf::msgs::JointState> out;
  auto sub = io.subscribe<srf::msgs::JointState>("arm_joint_command_servo", [&](const srf::msgs::JointState& m) { out.push_back(m); });
  srf::msgs::String description;
  description.data = kOpenManipulatorUrdf;
  io.publish("robot_description", description, srf::QOS_LATCHED);
  srf::msgs::JointState measured;
  measured.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  measured.position = {0.2, 0.0, 0.0, 0.0, 0.01};
  io.publish("joint_states", measured);
  srf::msgs::JointState target;
  target.position = {0.7, 0.0, 0.0, 0.0};
  double t = 0.0;
  for (; t < 1.5; t += 0.01) {
    if (t < 1.0) io.publish("arm_servo/joint_target", target);
    time_source->set(t + 0.01);
  }
  CHECK(!out.empty());
  if (out.empty()) return;
  CHECK_NEAR(0.2, out.front().position[0], 1e-3);  // 잰 자세에서 시작
  CHECK_EQ(std::size_t{5}, out.front().position.size());
  CHECK_NEAR(0.01, out.front().position[4], 1e-12);  // 그리퍼 유지
  CHECK_NEAR(0.7, out.back().position[0], 1e-9);
  const std::size_t count = out.size();
  t += 1.0;
  time_source->set(t);
  CHECK_EQ(count, out.size());  // 섰다 → 내지 않는다 (mux 가 MoveIt 으로)

  // 끝점 목표: FK 로 만든 점을 따라가 그 자세에 닿는다
  std::string error;
  const auto chain = srf::manipulation::ArmChain::from_urdf(srf::parse_urdf(kOpenManipulatorUrdf), "base_link", "end_effector_link",
                                                            {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) return;
  const std::array<double, 4> q{0.3, -0.4, 0.6, 0.5};
  const auto tip = chain->tcp(q);
  srf::msgs::String point;
  point.data = "{\"x\":" + std::to_string(tip.x) + ",\"y\":" + std::to_string(tip.y) + ",\"z\":" + std::to_string(tip.z) +
               ",\"pitch\":" + std::to_string(q[1] + q[2] + q[3]) + "}";
  for (double end = t + 3.0; t < end; t += 0.01) {
    io.publish("arm_servo/target", point);
    time_source->set(t + 0.01);
  }
  const auto& last = out.back().position;
  const auto reached = chain->tcp({last[0], last[1], last[2], last[3]});
  CHECK_NEAR(tip.x, reached.x, 1e-4);
  CHECK_NEAR(tip.y, reached.y, 1e-4);
  CHECK_NEAR(tip.z, reached.z, 1e-4);
}

// joint1 원점을 z축 180° 돌린 팔 (q1 = 0 이 몸 뒤를 본다 — srf-recycling-ws 2026-12-09): 폐형해가 그대로 쓰이고 FK 와 맞는다
SRF_TEST(arm_chain_ik_rotated_joint1_origin) {
  std::string urdf = kOpenManipulatorUrdf;
  const std::string from = R"(<origin xyz="0.012 0 0.017" rpy="0 0 0"/><axis xyz="0 0 1"/>)";
  const auto at = urdf.find(from);
  CHECK(at != std::string::npos);
  if (at == std::string::npos) {
    return;
  }
  urdf.replace(at, from.size(), R"(<origin xyz="0.012 0 0.017" rpy="0 0 3.141592653589793"/><axis xyz="0 0 1"/>)");
  std::string error;
  auto chain = srf::manipulation::ArmChain::from_urdf(
      srf::parse_urdf(urdf), "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) {
    return;
  }
  CHECK(chain->fk({0.0, 0.0, 0.0, 0.0}).translation.x < 0.0);  // q1 = 0 → 뒤
  const std::array<std::array<double, 4>, 4> samples{{
      {0.0, -1.0, 0.3, 0.7},
      {0.5, -1.2, 1.0, 0.5},
      {-1.0, 0.3, -0.5, 0.6},
      {2.5, -0.9, 0.4, 0.9},  // 앞쪽 왼편
  }};
  for (const auto& q : samples) {
    const double pitch = q[1] + q[2] + q[3];
    const auto target = chain->tcp(q);
    std::array<double, 4> solution{};
    std::string why;
    CHECK(chain->ik(target, pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
    const auto tip = chain->fk(solution);
    CHECK_NEAR(target.x, tip.translation.x, 1e-6);
    CHECK_NEAR(target.y, tip.translation.y, 1e-6);
    CHECK_NEAR(target.z, tip.translation.z, 1e-6);
    CHECK_NEAR(pitch, chain->pitch_down(solution), 1e-6);
  }
}
