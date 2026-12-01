#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf/control/control.hpp"

namespace srf {
class TimeSource;
}

namespace srf::control {

// 논리 Control들을 각자의 read/write period로 실행한다.
// read → control hook → write 순서를 한 루프에서 지킨다.
class ControlManager {
 public:
  using ControlHook = std::function<void(double time, double period)>;

  ControlManager() = default;
  ~ControlManager();

  ControlManager(const ControlManager&) = delete;
  ControlManager& operator=(const ControlManager&) = delete;

  // 시뮬레이션 시간을 쓰면 read/write period도 시뮬레이션 초 기준이 되고, 시간이 갱신될 때마다
  // (TimeSource::add_listener) 그 스레드에서 바로 poll 한다 — 배속과 상관없이 같은 시각에 돈다.
  void set_time_source(TimeSource* source);

  [[nodiscard]] bool add(Control& control, std::string name, double read_period,
                         double write_period);
  void set_control_hook(ControlHook hook, double period);

  [[nodiscard]] bool start(bool run_loop = true);
  void stop();

  std::size_t poll(double time);

  [[nodiscard]] std::uint64_t read_failures() const { return read_failures_; }
  [[nodiscard]] std::uint64_t write_failures() const { return write_failures_; }
  [[nodiscard]] std::uint64_t hook_failures() const { return hook_failures_; }
  [[nodiscard]] std::uint64_t missed() const { return missed_; }

 private:
  struct Entry {
    Control* control = nullptr;
    std::string name;
    double read_period = 0.02;
    double write_period = 0.0;
    double next_read = 0.0;
    double next_write = 0.0;
  };

  struct TimeHook;  // 시간 리스너가 매니저보다 오래 살아도 안전하게 끊는다 (TimeSource 는 리스너를 못 뺀다)
  void loop();
  [[nodiscard]] double next_due() const;
  void advance(double& due, double period, double time);

  std::vector<Entry> entries_;
  ControlHook control_hook_;
  double hook_period_ = 0.0;
  double next_hook_ = 0.0;

  std::uint64_t read_failures_ = 0;
  std::uint64_t write_failures_ = 0;
  std::uint64_t hook_failures_ = 0;
  std::uint64_t missed_ = 0;

  bool started_ = false;
  bool running_ = false;
  TimeSource* time_source_ = nullptr;
  std::shared_ptr<TimeHook> hook_;
  std::thread thread_;
  std::mutex mutex_;
  std::condition_variable cv_;
};

}  // namespace srf::control
