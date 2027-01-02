#include "srf_engine/device/device_manager.hpp"

#include <utility>

#include "device_loop.hpp"
#include "srf_engine/device/control.hpp"
#include "srf_engine/device/sensor.hpp"

namespace srf_engine::device {

DeviceManager::DeviceManager(TimeSource& time_source)
    : sensors_(std::make_unique<DeviceLoop>(time_source)), controls_(std::make_unique<DeviceLoop>(time_source)) {}

DeviceManager::~DeviceManager() { stop(); }

bool DeviceManager::claim(const std::string& name, DeviceLoop& loop) {
  std::lock_guard<std::mutex> lock(names_mutex_);
  return !name.empty() && names_.emplace(name, &loop).second;
}

void DeviceManager::release(const std::string& name) {
  std::lock_guard<std::mutex> lock(names_mutex_);
  names_.erase(name);
}

bool DeviceManager::add(Sensor& sensor, const std::string& name, double period) {
  if (!(period > 0.0) || !claim(name, *sensors_)) return false;
  if (sensors_->add({.device = &sensor, .name = name, .read_period = period})) return true;
  release(name);
  return false;
}

bool DeviceManager::add(Control& control, const std::string& name, double read_period, double write_period) {
  if (!(read_period > 0.0) || !(write_period >= 0.0) || !claim(name, *controls_)) return false;
  if (controls_->add({.device = &control, .control = &control, .name = name, .read_period = read_period, .write_period = write_period})) return true;
  release(name);
  return false;
}

bool DeviceManager::remove(const std::string& name) {
  DeviceLoop* loop = nullptr;
  {
    std::lock_guard<std::mutex> lock(names_mutex_);
    if (const auto it = names_.find(name); it != names_.end()) loop = it->second;
  }
  if (loop == nullptr || !loop->remove(name)) return false;
  release(name);
  return true;
}

bool DeviceManager::add_sensor_hook(Hook hook, const std::string& name, double period) { return sensors_->add_hook({.call = std::move(hook), .name = name, .period = period}); }
bool DeviceManager::add_control_hook(Hook hook, const std::string& name, double period) { return controls_->add_hook({.call = std::move(hook), .name = name, .period = period}); }
bool DeviceManager::remove_sensor_hook(const std::string& name) { return sensors_->remove_hook(name); }
bool DeviceManager::remove_control_hook(const std::string& name) { return controls_->remove_hook(name); }

bool DeviceManager::start(bool run_loop) {
  if (!sensors_->start(run_loop)) return false;  // 시뮬레이션 시간의 차례도 이것으로 정해진다: 센서가 먼저 돈다
  if (controls_->start(run_loop)) return true;
  sensors_->stop();
  return false;
}

void DeviceManager::stop() {
  controls_->stop();
  sensors_->stop();
}

std::size_t DeviceManager::poll(double time) {
  const std::size_t failures = sensors_->poll(time);
  return failures + controls_->poll(time);
}

DeviceManager::Counts DeviceManager::sensor_counts() const { return sensors_->counts(); }
DeviceManager::Counts DeviceManager::control_counts() const { return controls_->counts(); }

}  // namespace srf_engine::device
