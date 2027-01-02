#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/time/time_source.hpp"

namespace srf_engine::device {

class Device;

// 루프 하나: 제 스레드 (또는 시뮬레이션 시간) 에서 모든 read → 모든 hook → 모든 write 를 저마다의 주기로 돌린다.
class DeviceLoop {
 public:
  struct Entry {
    Device* device = nullptr;
    Control* control = nullptr;  // write_period > 0 인 것만 쓴다
    std::string name;
    double read_period = 0.0;
    double write_period = 0.0;  // 0 = 쓰지 않는다
    double next_read = 0.0;
    double next_write = 0.0;
  };

  struct Hook {
    DeviceManager::Hook call;
    std::string name;
    double period = 0.0;
    double next = 0.0;
  };

  explicit DeviceLoop(TimeSource& time_source) : time_source_(time_source) {}
  ~DeviceLoop() { stop(); }

  DeviceLoop(const DeviceLoop&) = delete;
  DeviceLoop& operator=(const DeviceLoop&) = delete;

  bool add(Entry entry);
  bool remove(const std::string& name);
  bool add_hook(Hook hook);
  bool remove_hook(const std::string& name);

  bool start(bool run_loop);
  void stop();
  std::size_t poll(double time);
  [[nodiscard]] DeviceManager::Counts counts() const;

 private:
  struct TimeHook;  // 시간 리스너가 루프보다 오래 살아도 안전하게 끊는다 (TimeSource 는 리스너를 못 뺀다)
  static bool switch_on(const Entry& entry);  // 못 켠 센서는 알리고 넘어간다. false = 못 켠 Control
  void loop();
  [[nodiscard]] double next_due() const;
  void advance(double& due, double period, double time);

  TimeSource& time_source_;
  std::vector<Entry> entries_;
  std::vector<Hook> hooks_;
  DeviceManager::Counts counts_;
  bool started_ = false;
  bool running_ = false;
  std::shared_ptr<TimeHook> time_hook_;
  std::thread thread_;
  mutable std::mutex entries_mutex_;  // entries_ · hooks_ · counts_ · started_
  std::mutex mutex_;                  // running_
  std::condition_variable cv_;
};

}  // namespace srf_engine::device
