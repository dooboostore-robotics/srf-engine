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

#include "srf_engine/control/control.hpp"

namespace srf_engine {
class TimeSource;
}

namespace srf_engine::control {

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

  // 언제든 붙이고 뗄 수 있다. 돌고 있으면 붙일 때 on_init · on_activate, 뗄 때 on_deactivate 를 부른다.
  // Control 을 가진 쪽 (노드) 은 소멸 전에 remove 한다 — 매니저가 Context 처럼 노드보다 오래 산다.
  [[nodiscard]] bool add(Control& control, std::string name, double read_period,
                         double write_period);
  bool remove(const std::string& name);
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
  mutable std::mutex entries_mutex_;  // entries_ (poll · add · remove · next_due)
  std::mutex mutex_;
  std::condition_variable cv_;
};

}  // namespace srf_engine::control
