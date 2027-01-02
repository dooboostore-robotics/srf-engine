#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/device/control.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/device/sensor.hpp"
#include "srf_engine/time/simulated_time_source.hpp"

#include "test_framework.hpp"

namespace {

using namespace srf_engine::device;

using Events = std::vector<std::string>;

class FakeSensor final : public Sensor {
 public:
  explicit FakeSensor(srf_engine::Context& context, Events* log = nullptr) : Sensor(context), log_(log) {}
  bool fail = false;
  std::atomic<int> reads{0};
  bool fail_start = false;
  int starts = 0, stops = 0;
  double last_period = 0.0;
  std::chrono::milliseconds slow{0};

  bool start() override { return ++starts > 0 && !fail_start; }
  void stop() override { ++stops; }
  bool read(double, double period) override {
    std::this_thread::sleep_for(slow);
    if (log_) log_->push_back("sensor");
    ++reads;
    last_period = period;
    return !fail;
  }

 private:
  Events* log_;
};

class FakeControl final : public Control {
 public:
  explicit FakeControl(Events* log = nullptr) : log_(log) {}
  bool fail_start = false, fail_read = false, throw_read = false, fail_write = false;
  std::atomic<int> reads{0}, writes{0};
  int starts = 0, stops = 0;

  std::vector<std::shared_ptr<StateInterface>> export_state_interfaces() override { return {}; }
  std::vector<std::shared_ptr<CommandInterface>> export_command_interfaces() override { return {}; }
  bool start() override {
    ++starts;
    return !fail_start;
  }
  void stop() override { ++stops; }
  bool read(double, double) override {
    ++reads;
    if (log_) log_->push_back("read");
    if (throw_read) throw std::runtime_error("read");
    return !fail_read;
  }
  bool write(double, double) override {
    ++writes;
    if (log_) log_->push_back("write");
    return !fail_write;
  }

 private:
  Events* log_;
};

struct SimulatedContext {
  std::shared_ptr<srf_engine::SimulatedTimeSource> time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context{[this] {
    srf_engine::Context::Options options;
    options.time_source = time;
    return options;
  }()};
};

}  // namespace

SRF_TEST(device_manager_schedules_each_sensor_period) {
  srf_engine::Context context;
  FakeSensor sensor(context);
  DeviceManager& devices = context.devices();
  CHECK(devices.add(sensor, "sensor", 0.1));
  CHECK(!devices.add(sensor, "sensor", 0.1));
  CHECK(!devices.add(sensor, "zero", 0.0));
  CHECK(devices.start(false));

  CHECK_EQ(0u, devices.poll(0.0));
  CHECK_EQ(1, sensor.reads.load());
  CHECK_EQ(0u, devices.poll(0.05));
  CHECK_EQ(1, sensor.reads.load());
  CHECK_EQ(0u, devices.poll(0.1));
  CHECK_EQ(2, sensor.reads.load());
  CHECK_EQ(0u, devices.poll(0.2));
  CHECK_EQ(3, sensor.reads.load());
  CHECK_NEAR(0.1, sensor.last_period, 1e-9);

  sensor.fail = true;
  CHECK_EQ(1u, devices.poll(0.3));
  CHECK_EQ(1u, devices.sensor_counts().read_failures);
  CHECK_EQ(0u, devices.sensor_counts().missed);
  CHECK_EQ(0u, devices.poll(0.31));
  CHECK_EQ(1u, devices.poll(1.0));  // 밀린 주기는 몰아서 돌지 않고 센다
  CHECK_EQ(1u, devices.sensor_counts().missed);
  CHECK_EQ(5, sensor.reads.load());
  devices.stop();
}

SRF_TEST(device_manager_control_read_hook_write_order) {
  srf_engine::Context context;
  Events log;
  FakeControl control(&log), other(&log);
  DeviceManager& devices = context.devices();
  CHECK(devices.add(control, "control", 0.1, 0.25));
  CHECK(!devices.add(control, "control", 0.1, 0.25));
  CHECK(!devices.add(control, "zero", 0.0, 0.25));
  CHECK(!devices.add(control, "negative", 0.1, -1.0));
  CHECK(devices.add(other, "read_only", 0.1, 0.0));  // 쓰기 주기 0: write 는 불리지 않는다

  CHECK(devices.add_control_hook([&](double, double period) {
    CHECK_NEAR(0.2, period, 1e-9);
    log.push_back("hook");
  }, "hook", 0.2));
  CHECK(devices.start(false));

  CHECK_EQ(0u, devices.poll(0.0));
  CHECK(log == Events({"read", "read", "hook", "write"}));  // 모든 읽기 → 훅 → 모든 쓰기

  CHECK_EQ(0u, devices.poll(0.05));
  CHECK_EQ(0u, devices.poll(0.1));
  CHECK_EQ(2, control.reads.load());
  CHECK_EQ(0u, devices.poll(0.2));
  CHECK_EQ(3, control.reads.load());
  CHECK_EQ(2, static_cast<int>(std::count(log.begin(), log.end(), "hook")));
  CHECK_EQ(0u, devices.poll(0.3));
  CHECK_EQ(4, control.reads.load());
  CHECK_EQ(2, control.writes.load());
  CHECK_EQ(0, other.writes.load());

  control.fail_write = true;
  CHECK_EQ(1u, devices.poll(0.5));
  CHECK_EQ(1u, devices.control_counts().write_failures);
  devices.stop();
}

SRF_TEST(device_manager_runs_every_hook_in_order_each_at_its_own_period) {
  srf_engine::Context context;
  Events log;
  FakeControl control(&log);
  DeviceManager& devices = context.devices();
  CHECK(devices.add(control, "control", 0.1, 0.1));
  CHECK(devices.add_control_hook([&](double, double) { log.push_back("walk"); }, "walk", 0.1));
  CHECK(devices.add_control_hook([&](double, double) { log.push_back("lights"); throw std::runtime_error("broken"); }, "lights", 0.2));
  CHECK(!devices.add_control_hook([](double, double) {}, "walk", 0.1));     // 같은 이름
  CHECK(!devices.add_control_hook([](double, double) {}, "never", 0.0));
  CHECK(!devices.add_control_hook(DeviceManager::Hook{}, "empty", 0.1));
  CHECK(devices.start(false));

  CHECK_EQ(1u, devices.poll(0.0));  // 하나가 던져도 나머지와 쓰기는 돈다
  CHECK(log == Events({"read", "walk", "lights", "write"}));
  CHECK_EQ(1u, devices.control_counts().hook_failures);
  log.clear();
  CHECK_EQ(0u, devices.poll(0.1));
  CHECK(log == Events({"read", "walk", "write"}));

  log.clear();
  CHECK(devices.remove_control_hook("walk"));
  CHECK(!devices.remove_control_hook("walk"));
  int late = 0;
  CHECK(devices.add_control_hook([&](double, double) { ++late; }, "walk", 0.1));  // 도는 중에도 붙고, 뗀 이름은 다시 쓴다
  CHECK_EQ(1u, devices.poll(0.2));
  CHECK(log == Events({"read", "lights", "write"}));
  CHECK_EQ(1, late);
  devices.stop();
}

SRF_TEST(device_manager_sensor_hook_runs_after_the_sensors_and_apart_from_control) {
  srf_engine::Context context;
  Events log;
  FakeSensor sensor(context, &log);
  FakeControl control(&log);
  DeviceManager& devices = context.devices();
  CHECK(devices.add(sensor, "sensor", 0.1));
  CHECK(devices.add(control, "control", 0.1, 0.1));
  CHECK(devices.add_sensor_hook([&](double, double) { log.push_back("fuse"); }, "hook", 0.1));
  CHECK(devices.add_control_hook([&](double, double) { log.push_back("walk"); }, "hook", 0.1));  // 두 루프는 따로다: 같은 이름도 된다
  CHECK(devices.start(false));
  CHECK_EQ(0u, devices.poll(0.0));
  CHECK(std::find(log.begin(), log.end(), "walk") > std::find(log.begin(), log.end(), "fuse"));
  CHECK(std::find(log.begin(), log.end(), "fuse") > log.begin());  // 센서를 읽은 뒤
  CHECK(devices.remove_sensor_hook("hook"));
  log.clear();
  CHECK_EQ(0u, devices.poll(0.1));
  CHECK_EQ(0, static_cast<int>(std::count(log.begin(), log.end(), "fuse")));
  CHECK_EQ(1, static_cast<int>(std::count(log.begin(), log.end(), "walk")));
  devices.stop();
}

SRF_TEST(device_manager_tells_whether_the_last_read_worked) {
  srf_engine::Context context;
  FakeControl control;
  CHECK(context.devices().add(control, "control", 0.1, 0.1));
  CHECK(context.devices().start(false));
  CHECK(!control.read_ok());  // 아직 안 읽었다
  CHECK_EQ(0u, context.devices().poll(0.0));
  CHECK(control.read_ok());
  control.fail_read = true;
  CHECK_EQ(1u, context.devices().poll(0.1));
  CHECK(!control.read_ok());
  control.fail_read = false;
  CHECK_EQ(0u, context.devices().poll(0.2));
  CHECK(control.read_ok());
  control.throw_read = true;  // 던진 것도 못 읽은 것이다
  CHECK_EQ(1u, context.devices().poll(0.3));
  CHECK(!control.read_ok());
}

SRF_TEST(device_manager_start_failure_stops_what_already_started) {
  srf_engine::Context context;
  FakeSensor sensor(context);
  FakeControl first, broken, last;
  broken.fail_start = true;
  DeviceManager& devices = context.devices();
  CHECK(devices.add(sensor, "sensor", 0.1));
  CHECK(devices.add(first, "first", 0.1, 0.1));
  CHECK(devices.add(broken, "broken", 0.1, 0.1));
  CHECK(devices.add(last, "last", 0.1, 0.1));
  CHECK(!devices.start(false));
  CHECK_EQ(1, sensor.stops);
  CHECK_EQ(1, first.stops);
  CHECK_EQ(0, broken.stops);
  CHECK_EQ(0, last.starts);

  broken.fail_start = false;
  CHECK(devices.start(false));
  CHECK(!devices.start(false));  // 이미 돈다: 끄지 않는다
  CHECK_EQ(1, first.stops);
  FakeControl late;
  late.fail_start = true;
  CHECK(!devices.add(late, "late", 0.1, 0.1));
  CHECK(!devices.remove("late"));
  devices.stop();
  CHECK_EQ(2, first.stops);
  CHECK_EQ(2, sensor.stops);
}

SRF_TEST(device_manager_goes_on_without_a_sensor_that_does_not_start) {
  srf_engine::Context context;
  FakeSensor broken(context), late(context);
  broken.fail_start = late.fail_start = true;
  FakeControl arm;
  int hooks = 0;
  DeviceManager& devices = context.devices();
  CHECK(devices.add_control_hook([&](double, double) { ++hooks; }, "hook", 0.1));
  CHECK(devices.add(broken, "broken", 0.1));
  CHECK(devices.add(arm, "arm", 0.1, 0.1));
  CHECK(devices.start(false));
  CHECK(devices.add(late, "late", 0.1));
  CHECK_EQ(0u, devices.poll(0.0));
  CHECK_EQ(1, arm.writes.load());
  devices.stop();
  CHECK(devices.start(false));  // 다시 켜도 훅은 남아 있다
  CHECK_EQ(0u, devices.poll(1.0));
  CHECK_EQ(2, hooks);
  devices.stop();
}

SRF_TEST(device_manager_control_does_not_wait_for_a_slow_sensor_to_be_added_again) {
  srf_engine::Context context;
  FakeSensor camera(context);
  camera.slow = std::chrono::milliseconds(300);
  FakeControl arm;
  DeviceManager& devices = context.devices();
  CHECK(devices.add(camera, "camera", 0.01));
  CHECK(devices.add(arm, "arm", 0.01, 0.01));
  CHECK(devices.start());
  std::this_thread::sleep_for(std::chrono::milliseconds(50));  // 카메라는 첫 읽기 안에 있다
  const auto from = std::chrono::steady_clock::now();
  CHECK(devices.remove("arm"));
  CHECK(devices.add(arm, "arm", 0.02, 0.02));
  CHECK(std::chrono::steady_clock::now() - from < std::chrono::milliseconds(150));
  devices.stop();
}

// 배속과 무관해야 한다: 시뮬레이션 시간을 밀면(스레드 대기 없이) 그 시각에 맞춰 정확히, 센서 → 제어 차례로 돈다.
SRF_TEST(device_manager_follows_simulated_time_without_wall_polling) {
  SimulatedContext sim;
  Events log;
  FakeSensor sensor(sim.context, &log);
  FakeControl control(&log);
  DeviceManager& devices = sim.context.devices();
  CHECK(devices.add(control, "control", 0.02, 0.02));
  CHECK(devices.add(sensor, "imu", 0.02));
  CHECK(devices.start());

  sim.time->advance(0.01);
  CHECK(log == Events({"sensor", "read", "write"}));
  for (int i = 1; i < 100; ++i) sim.time->advance(0.01);  // 10 ms 100 스텝 = 1 s. 실제로는 순식간 (= 아주 큰 배속)
  for (const int count : {sensor.reads.load(), control.reads.load(), control.writes.load()}) CHECK(count >= 49 && count <= 51);

  devices.stop();
  const int reads = sensor.reads, writes = control.writes;
  sim.time->advance(0.5);  // 멈춘 뒤에는 리스너가 아무것도 하지 않는다
  CHECK_EQ(reads, sensor.reads.load());
  CHECK_EQ(writes, control.writes.load());
}

SRF_TEST(device_manager_add_and_remove_while_running) {
  // 하드웨어 노드처럼: Context 의 매니저에 언제든 붙이고, 소멸 전에 뗀다 (돌고 있어도)
  SimulatedContext sim;
  DeviceManager& devices = sim.context.devices();
  CHECK(devices.start());
  {
    FakeSensor sensor(sim.context);
    FakeControl control;
    CHECK(devices.add(sensor, "imu", 0.02));
    CHECK(!devices.add(control, "imu", 0.02, 0.02));  // 이름은 센서와 제어를 통틀어 하나
    CHECK(devices.add(control, "control", 0.02, 0.02));
    for (int i = 0; i < 10; ++i) sim.time->advance(0.01);
    CHECK(sensor.reads >= 4);
    CHECK(control.writes >= 4);
    for (const char* name : {"imu", "control"}) {
      CHECK(devices.remove(name));
      CHECK(!devices.remove(name));
    }
    CHECK_EQ(1, sensor.stops);
    CHECK_EQ(1, control.stops);
  }
  sim.time->advance(0.1);  // 뗀 뒤 소멸했어도 매니저는 손대지 않는다
  sim.context.shutdown();
  sim.time->advance(0.1);
}

SRF_TEST(device_manager_slow_sensor_does_not_hold_up_control) {
  srf_engine::Context context;
  FakeSensor camera(context);
  camera.slow = std::chrono::milliseconds(300);
  FakeControl arm;
  CHECK(context.devices().add(camera, "camera", 0.01));
  CHECK(context.devices().add(arm, "arm", 0.01, 0.01));
  CHECK(context.devices().start());
  std::this_thread::sleep_for(std::chrono::milliseconds(280));  // 카메라는 아직 첫 읽기 안에 있다
  const int writes = arm.writes;
  context.devices().stop();
  CHECK(writes >= 8);  // 막혔으면 0 이나 1
  const int after = arm.writes;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK_EQ(after, arm.writes.load());
}
