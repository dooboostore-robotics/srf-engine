#include "device_loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include "srf_engine/device/control.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/time/time_source.hpp"

namespace srf_engine::device {

namespace {

double monotonic_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool is_due(double due, double time) { return time + 1e-9 >= due; }

}  // namespace

struct DeviceLoop::TimeHook {
  std::mutex mutex;
  DeviceLoop* owner = nullptr;
};

bool DeviceLoop::switch_on(const Entry& entry) {
  if (entry.device->start()) return true;
  if (entry.control != nullptr) return false;
  system_log(LogLevel::Warn, "srf.device", "sensor '%s' did not start; the other devices go on", entry.name.c_str());
  return true;
}

bool DeviceLoop::add(Entry entry) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  if (started_ && !switch_on(entry)) return false;
  entries_.push_back(std::move(entry));
  return true;
}

bool DeviceLoop::remove(const std::string& name) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  const auto it = std::find_if(entries_.begin(), entries_.end(), [&](const Entry& entry) { return entry.name == name; });
  if (it == entries_.end()) return false;
  if (started_) it->device->stop();
  entries_.erase(it);
  return true;
}

bool DeviceLoop::add_hook(Hook hook) {
  if (!hook.call || hook.name.empty() || !(hook.period > 0.0)) return false;
  std::lock_guard<std::mutex> lock(entries_mutex_);
  if (std::any_of(hooks_.begin(), hooks_.end(), [&](const Hook& other) { return other.name == hook.name; })) return false;
  hooks_.push_back(std::move(hook));
  return true;
}

bool DeviceLoop::remove_hook(const std::string& name) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  return std::erase_if(hooks_, [&](const Hook& hook) { return hook.name == name; }) > 0;
}

bool DeviceLoop::start(bool run_loop) {
  {
    std::lock_guard<std::mutex> lock(entries_mutex_);
    if (started_) return false;
    for (std::size_t i = 0; i < entries_.size(); ++i) {
      if (!switch_on(entries_[i])) {
        while (i-- > 0) entries_[i].device->stop();  // 이미 켠 것만 끈다
        return false;
      }
      entries_[i].next_read = 0.0;
      entries_[i].next_write = 0.0;
    }
    for (auto& hook : hooks_) hook.next = 0.0;
    started_ = true;
  }
  if (run_loop && !time_source_.realtime()) {
    // 시뮬레이션 시간: 시간을 민 스레드(월드 스텝 직후)에서 바로 poll 한다. 월드와 한 스텝씩 맞물려 돈다.
    time_hook_ = std::make_shared<TimeHook>();
    time_hook_->owner = this;
    time_source_.add_listener([weak = std::weak_ptr<TimeHook>(time_hook_)] {
      if (auto hook = weak.lock()) {
        std::lock_guard<std::mutex> lock(hook->mutex);
        if (hook->owner != nullptr) hook->owner->poll(hook->owner->time_source_.now());
      }
    });
  } else if (run_loop) {
    running_ = true;
    thread_ = std::thread([this] { loop(); });
  }
  return true;
}

void DeviceLoop::stop() {
  if (time_hook_) {
    const auto hook = std::move(time_hook_);  // 잠근 채로 마지막 소유를 놓으면 잠긴 mutex 가 사라진다: 풀고 나서 놓는다
    std::lock_guard<std::mutex> lock(hook->mutex);  // 돌고 있는 poll 이 끝나길 기다렸다가 끊는다
    hook->owner = nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::mutex> lock(entries_mutex_);
  if (started_) {
    for (auto it = entries_.rbegin(); it != entries_.rend(); ++it) it->device->stop();
  }
  started_ = false;
}

std::size_t DeviceLoop::poll(double time) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  std::size_t failures = 0;

  for (auto& entry : entries_) {
    if (!is_due(entry.next_read, time)) continue;
    bool ok = false;
    try {
      ok = entry.device->read(time, entry.read_period);
    } catch (...) {
    }
    entry.device->set_read_ok(ok);
    if (!ok) {
      ++counts_.read_failures;
      ++failures;
    }
    advance(entry.next_read, entry.read_period, time);
  }

  for (auto& hook : hooks_) {
    if (!is_due(hook.next, time)) continue;
    try {
      hook.call(time, hook.period);
    } catch (...) {
      ++counts_.hook_failures;
      ++failures;
    }
    advance(hook.next, hook.period, time);
  }

  for (auto& entry : entries_) {
    if (!(entry.write_period > 0.0) || !is_due(entry.next_write, time)) continue;
    bool ok = false;
    try {
      ok = entry.control->write(time, entry.write_period);
    } catch (...) {
    }
    if (!ok) {
      ++counts_.write_failures;
      ++failures;
    }
    advance(entry.next_write, entry.write_period, time);
  }
  return failures;
}

DeviceManager::Counts DeviceLoop::counts() const {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  return counts_;
}

void DeviceLoop::advance(double& due, double period, double time) {
  due += period;
  if (is_due(due, time)) {  // 밀렸다: 몰아서 돌지 않고 지금부터 다시 센다
    ++counts_.missed;
    due = time + period;
  }
}

void DeviceLoop::loop() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_) {
    lock.unlock();
    poll(monotonic_seconds());
    const double due = next_due();
    lock.lock();
    // 붙은 것이 없으면 0.1 초마다 다시 본다
    const double wait = std::isfinite(due) ? due - monotonic_seconds() : 0.1;
    if (wait > 0.0) cv_.wait_for(lock, std::chrono::duration<double>(wait), [this] { return !running_; });
  }
}

double DeviceLoop::next_due() const {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  double due = std::numeric_limits<double>::infinity();
  for (const auto& hook : hooks_) due = std::min(due, hook.next);
  for (const auto& entry : entries_) {
    due = std::min(due, entry.next_read);
    if (entry.write_period > 0.0) due = std::min(due, entry.next_write);
  }
  return due;
}

}  // namespace srf_engine::device
