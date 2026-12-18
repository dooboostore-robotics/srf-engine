#include "srf_engine/control/control_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include "srf_engine/time/time.hpp"

namespace srf_engine::control {

namespace {

double monotonic_seconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

struct ControlManager::TimeHook {
  std::mutex mutex;
  ControlManager* owner = nullptr;
};

ControlManager::~ControlManager() { stop(); }

void ControlManager::set_time_source(TimeSource* source) {
  if (!started_) {
    time_source_ = source;
  }
}

bool ControlManager::add(Control& control, std::string name, double read_period,
                         double write_period) {
  if (name.empty() || !(read_period > 0.0) || write_period < 0.0) {
    return false;
  }
  std::lock_guard<std::mutex> lock(entries_mutex_);
  for (const auto& entry : entries_) {
    if (entry.name == name) {
      return false;
    }
  }
  Entry entry;
  entry.control = &control;
  entry.name = std::move(name);
  entry.read_period = read_period;
  entry.write_period = write_period;
  if (started_) {
    const ControlInfo info{entry.name, "control", "srf"};
    if (!control.on_init(info) || !control.on_activate()) {
      ++hook_failures_;
      return false;
    }
  }
  entries_.push_back(std::move(entry));
  return true;
}

bool ControlManager::remove(const std::string& name) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  for (auto it = entries_.begin(); it != entries_.end(); ++it) {
    if (it->name == name) {
      if (started_) {
        it->control->on_deactivate();
      }
      entries_.erase(it);
      return true;
    }
  }
  return false;
}

void ControlManager::set_control_hook(ControlHook hook, double period) {
  if (started_ || !(period > 0.0)) {
    return;
  }
  control_hook_ = std::move(hook);
  hook_period_ = period;
}

bool ControlManager::start(bool run_loop) {
  {
    std::lock_guard<std::mutex> lock(entries_mutex_);
    if (started_) {
      return false;
    }
    for (std::size_t i = 0; i < entries_.size(); ++i) {
      auto& entry = entries_[i];
      const ControlInfo info{entry.name, "control", "srf"};
      if (!entry.control->on_init(info) || !entry.control->on_activate()) {
        ++hook_failures_;
        for (std::size_t j = i; j-- > 0;) {  // 이미 켠 것만 끈다
          entries_[j].control->on_deactivate();
        }
        return false;
      }
      entry.next_read = 0.0;
      entry.next_write = 0.0;
    }
    next_hook_ = 0.0;
    started_ = true;
  }
  if (run_loop && time_source_ != nullptr && !time_source_->realtime()) {
    // 시뮬레이션 시간: 시간을 민 스레드(월드 스텝 직후)에서 바로 poll 한다. 월드와 한 스텝씩 맞물려 돈다.
    hook_ = std::make_shared<TimeHook>();
    hook_->owner = this;
    time_source_->add_listener([weak = std::weak_ptr<TimeHook>(hook_)] {
      if (auto hook = weak.lock()) {
        std::lock_guard<std::mutex> lock(hook->mutex);
        if (hook->owner != nullptr) {
          hook->owner->poll(hook->owner->time_source_->now());
        }
      }
    });
  } else if (run_loop) {
    running_ = true;
    thread_ = std::thread([this] { loop(); });
  }
  return true;
}

void ControlManager::stop() {
  if (hook_) {
    const auto hook = std::move(hook_);  // 잠근 채로 마지막 소유를 놓으면 잠긴 mutex 가 사라진다: 풀고 나서 놓는다
    std::lock_guard<std::mutex> lock(hook->mutex);  // 돌고 있는 poll 이 끝나길 기다렸다가 끊는다
    hook->owner = nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
  }
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  std::lock_guard<std::mutex> lock(entries_mutex_);
  if (started_) {
    for (auto it = entries_.rbegin(); it != entries_.rend(); ++it) {
      it->control->on_deactivate();
    }
  }
  started_ = false;
}

std::size_t ControlManager::poll(double time) {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  std::size_t failures = 0;

  for (auto& entry : entries_) {
    if (time + 1e-9 < entry.next_read) {
      continue;
    }
    try {
      if (!entry.control->read(time, entry.read_period)) {
        ++read_failures_;
        ++failures;
      }
    } catch (...) {
      ++read_failures_;
      ++failures;
    }
    advance(entry.next_read, entry.read_period, time);
  }

  if (control_hook_ && hook_period_ > 0.0 && time + 1e-9 >= next_hook_) {
    try {
      control_hook_(time, hook_period_);
    } catch (...) {
      ++hook_failures_;
      ++failures;
    }
    advance(next_hook_, hook_period_, time);
  }

  for (auto& entry : entries_) {
    if (entry.write_period <= 0.0 || time + 1e-9 < entry.next_write) {
      continue;
    }
    try {
      if (!entry.control->write(time, entry.write_period)) {
        ++write_failures_;
        ++failures;
      }
    } catch (...) {
      ++write_failures_;
      ++failures;
    }
    advance(entry.next_write, entry.write_period, time);
  }

  return failures;
}

void ControlManager::advance(double& due, double period, double time) {
  due += period;
  if (due <= time + 1e-9) {
    ++missed_;
    due = time + period;
  }
}

void ControlManager::loop() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_) {
    lock.unlock();
    poll(monotonic_seconds());
    lock.lock();
    if (!running_) {
      break;
    }
    const double due = next_due();
    if (!std::isfinite(due)) {
      cv_.wait_for(lock, std::chrono::milliseconds(100),
                   [this] { return !running_; });
      continue;
    }
    const double wait = due - monotonic_seconds();
    if (wait > 0.0) {
      cv_.wait_for(lock, std::chrono::duration<double>(wait),
                   [this] { return !running_; });
    }
  }
}

double ControlManager::next_due() const {
  std::lock_guard<std::mutex> lock(entries_mutex_);
  double due = std::numeric_limits<double>::infinity();
  for (const auto& entry : entries_) {
    due = std::min(due, entry.next_read);
    if (entry.write_period > 0.0) {
      due = std::min(due, entry.next_write);
    }
  }
  if (control_hook_ && hook_period_ > 0.0) {
    due = std::min(due, next_hook_);
  }
  return due;
}

}  // namespace srf_engine::control
