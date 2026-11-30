#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf/sensor/sensor.hpp"

namespace srf {
class TimeSource;
}

namespace srf::sensor {

// 논리 Sensor들을 각자의 period로 실행한다.
class SensorManager {
 public:
  SensorManager() = default;
  ~SensorManager();

  SensorManager(const SensorManager&) = delete;
  SensorManager& operator=(const SensorManager&) = delete;

  // 시뮬레이션 시간을 쓰면 period도 시뮬레이션 초 기준이 된다 (배속 시 센서도 같이 빨라진다).
  void set_time_source(const TimeSource* source);

  [[nodiscard]] bool add(Sensor& sensor, std::string name, double period);
  [[nodiscard]] bool start(bool run_loop = true);
  void stop();

  std::size_t poll(double time);

  [[nodiscard]] std::uint64_t failures() const { return failures_; }
  [[nodiscard]] std::uint64_t missed() const { return missed_; }

 private:
  struct Entry {
    Sensor* sensor = nullptr;
    std::string name;
    double period = 0.1;
    double next_read = 0.0;
  };

  void loop();
  [[nodiscard]] double next_due() const;
  void advance(Entry& entry, double time);

  std::vector<Entry> entries_;
  std::uint64_t failures_ = 0;
  std::uint64_t missed_ = 0;
  bool started_ = false;
  bool running_ = false;
  const TimeSource* time_source_ = nullptr;
  std::thread thread_;
  std::mutex mutex_;
  std::condition_variable cv_;
};

}  // namespace srf::sensor
