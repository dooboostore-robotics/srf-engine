#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <memory>
#include <thread>
#include <vector>

#include "srf_engine/sensor/sensor.hpp"

namespace srf_engine {
class TimeSource;
}

namespace srf_engine::sensor {

// 논리 Sensor들을 각자의 period로 실행한다.
class SensorManager {
 public:
  SensorManager() = default;
  ~SensorManager();

  SensorManager(const SensorManager&) = delete;
  SensorManager& operator=(const SensorManager&) = delete;

  // 시뮬레이션 시간을 쓰면 period도 시뮬레이션 초 기준이 되고, 시간이 갱신될 때마다(TimeSource::add_listener)
  // 그 스레드에서 바로 poll 한다 — 실제 시간으로 깨어나 폴링하지 않으므로 배속과 상관없이 같은 시각에 읽는다.
  void set_time_source(TimeSource* source);

  // 언제든 붙이고 뗄 수 있다. 돌고 있으면 붙일 때 start() · 뗄 때 stop() 을 부른다.
  // Sensor 를 가진 쪽 (노드) 은 소멸 전에 remove 한다 — 매니저가 Context 처럼 노드보다 오래 산다.
  [[nodiscard]] bool add(Sensor& sensor, std::string name, double period);
  bool remove(const std::string& name);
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

  struct TimeHook;  // 시간 리스너가 매니저보다 오래 살아도 안전하게 끊는다 (TimeSource 는 리스너를 못 뺀다)
  void loop();
  [[nodiscard]] double next_due() const;
  void advance(Entry& entry, double time);

  std::vector<Entry> entries_;
  std::uint64_t failures_ = 0;
  std::uint64_t missed_ = 0;
  bool started_ = false;
  bool running_ = false;
  TimeSource* time_source_ = nullptr;
  std::shared_ptr<TimeHook> hook_;
  std::thread thread_;
  mutable std::mutex entries_mutex_;  // entries_ (poll · add · remove · next_due)
  std::mutex mutex_;
  std::condition_variable cv_;
};

}  // namespace srf_engine::sensor
