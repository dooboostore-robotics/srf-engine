#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/control/control.hpp"
#include "srf_engine/control/control_manager.hpp"
#include "srf_engine/sensor/sensor.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

#include "test_framework.hpp"

namespace {

class FakeSensor final : public srf_engine::sensor::Sensor {
 public:
  explicit FakeSensor(srf_engine::Context& context) : Sensor(context) {}
  bool fail = false;
  int reads = 0;
  double last_period = 0.0;

  bool read(double, double period) override {
    ++reads;
    last_period = period;
    return !fail;
  }
};

class FakeControl final : public srf_engine::control::Control {
 public:
  bool fail_read = false;
  bool fail_write = false;
  int reads = 0;
  int writes = 0;
  std::vector<std::string> events;

  std::vector<std::shared_ptr<srf_engine::control::StateInterface>> export_state_interfaces() override {
    return {};
  }
  std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> export_command_interfaces() override {
    return {};
  }
  bool read(double, double) override {
    ++reads;
    events.push_back("read");
    return !fail_read;
  }
  bool write(double, double) override {
    ++writes;
    events.push_back("write");
    return !fail_write;
  }
};

}  // namespace

SRF_TEST(sensor_manager_schedules_period) {
  srf_engine::Context context;
  FakeSensor sensor(context);
  srf_engine::sensor::SensorManager manager;
  CHECK(manager.add(sensor, "sensor", 0.1));
  CHECK(!manager.add(sensor, "sensor", 0.1));
  CHECK(!manager.add(sensor, "zero", 0.0));
  CHECK(manager.start(false));

  CHECK_EQ(0u, manager.poll(0.0));
  CHECK_EQ(1, sensor.reads);
  CHECK_EQ(0u, manager.poll(0.05));
  CHECK_EQ(1, sensor.reads);
  CHECK_EQ(0u, manager.poll(0.1));
  CHECK_EQ(2, sensor.reads);
  CHECK_EQ(0u, manager.poll(0.2));
  CHECK_EQ(3, sensor.reads);
  CHECK_NEAR(0.1, sensor.last_period, 1e-9);

  sensor.fail = true;
  CHECK_EQ(1u, manager.poll(0.3));
  CHECK_EQ(1u, manager.failures());
  manager.stop();
}

SRF_TEST(control_manager_read_hook_write_order) {
  FakeControl control;
  srf_engine::control::ControlManager manager;
  CHECK(manager.add(control, "control", 0.1, 0.25));
  CHECK(!manager.add(control, "control", 0.1, 0.25));

  std::vector<std::string> order;
  manager.set_control_hook([&](double, double) { order.push_back("hook"); }, 0.2);
  CHECK(manager.start(false));

  CHECK_EQ(0u, manager.poll(0.0));
  CHECK_EQ(2u, control.events.size());
  CHECK_EQ(std::string("read"), control.events[0]);
  CHECK_EQ(std::string("write"), control.events[1]);
  CHECK_EQ(1u, order.size());

  CHECK_EQ(0u, manager.poll(0.05));
  CHECK_EQ(0u, manager.poll(0.1));
  CHECK_EQ(2, control.reads);
  CHECK_EQ(0u, manager.poll(0.2));
  CHECK_EQ(3, control.reads);
  CHECK_EQ(2u, order.size());
  CHECK_EQ(0u, manager.poll(0.3));
  CHECK_EQ(4, control.reads);
  CHECK_EQ(2, control.writes);

  control.fail_write = true;
  CHECK_EQ(1u, manager.poll(0.5));
  CHECK_EQ(1u, manager.write_failures());
  manager.stop();
}

// 배속과 무관해야 한다: 시뮬레이션 시간을 밀면(스레드 대기 없이) 센서·제어가 그 시각에 맞춰 정확히 돈다.
SRF_TEST(managers_follow_simulated_time_without_wall_polling) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  FakeSensor sensor(context);
  FakeControl control;
  srf_engine::sensor::SensorManager sensors;
  srf_engine::control::ControlManager controls;
  sensors.set_time_source(time.get());
  controls.set_time_source(time.get());
  CHECK(sensors.add(sensor, "imu", 0.02));
  CHECK(controls.add(control, "control", 0.02, 0.02));
  CHECK(sensors.start());
  CHECK(controls.start());

  for (int i = 0; i < 100; ++i) {  // 10 ms 100 스텝 = 1 s. 실제로는 순식간 (= 아주 큰 배속)
    time->advance(0.01);
  }
  CHECK(sensor.reads >= 49 && sensor.reads <= 51);
  CHECK(control.reads >= 49 && control.reads <= 51);
  CHECK(control.writes >= 49 && control.writes <= 51);

  sensors.stop();
  controls.stop();
  const int reads = sensor.reads;
  time->advance(0.5);  // 멈춘 뒤에는 리스너가 아무것도 하지 않는다
  CHECK_EQ(reads, sensor.reads);
}

SRF_TEST(context_managers_add_and_remove_while_running) {
  // 하드웨어 노드처럼: Context 의 매니저에 언제든 붙이고, 소멸 전에 뗀다 (돌고 있어도)
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  CHECK(context.sensors().start());  // 시간 원천은 Context 가 이미 이었다
  CHECK(context.controls().start());
  {
    FakeSensor sensor(context);
    FakeControl control;
    CHECK(context.sensors().add(sensor, "imu", 0.02));
    CHECK(context.controls().add(control, "control", 0.02, 0.02));
    CHECK(!context.sensors().add(sensor, "imu", 0.02));  // 같은 이름은 거절
    for (int i = 0; i < 10; ++i) {
      time->advance(0.01);
    }
    CHECK(sensor.reads >= 4);
    CHECK(control.writes >= 4);
    CHECK(context.sensors().remove("imu"));
    CHECK(context.controls().remove("control"));
    CHECK(!context.sensors().remove("imu"));
  }
  time->advance(0.1);  // 뗀 뒤 소멸했어도 매니저는 손대지 않는다
  context.shutdown();
}
