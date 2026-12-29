#include "srf_engine/executor/strand.hpp"

#include <chrono>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "srf_engine/log/log.hpp"

namespace srf_engine {

void Strand::post(std::function<void()> task, const std::string* what) {
  if (!task) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.emplace_back(std::move(task), what);
    if (running_) {
      return;  // 지금 실행 중인 drain이 이어서 처리한다
    }
    running_ = true;
  }
  if (executor_.inline_mode()) {
    drain();
  } else {
    executor_.post([self = shared_from_this()] { self->drain(); });
  }
}

bool Strand::waiting() const {
  if (executor_.waiting()) {
    return true;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  return !queue_.empty();
}

bool Strand::try_run(const std::function<void()>& task, const std::string* what) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_) {
      return false;
    }
    running_ = true;
    runner_ = std::this_thread::get_id();
    running_what_ = what;
  }
  try {
    task();
  } catch (const std::exception& error) {
    system_log(LogLevel::Error, "srf.executor", "strand task failed: %s", error.what());
  } catch (...) {
    system_log(LogLevel::Error, "srf.executor", "strand task failed: unknown exception");
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ended_locked();
    if (queue_.empty()) {
      running_ = false;
      return true;
    }
  }
  // 도는 동안 쌓인 작업은 원래대로 실행기에서 이어서 처리한다.
  if (executor_.inline_mode()) {
    drain();
  } else {
    executor_.post([self = shared_from_this()] { self->drain(); });
  }
  return true;
}

void Strand::drain() {
  for (bool first = true;; first = false) {
    std::function<void()> task;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (queue_.empty()) {
        running_ = false;
        return;
      }
      if (!first && executor_.waiting() && executor_.yield([self = shared_from_this()] { self->drain(); })) {
        return;  // running_ 은 그대로: 이 줄은 아직 실행 중이다
      }
      task = std::move(queue_.front().first);
      runner_ = std::this_thread::get_id();
      running_what_ = queue_.front().second;
      queue_.pop_front();
    }
    try {
      task();
    } catch (const std::exception& error) {
      system_log(LogLevel::Error, "srf.executor", "strand task failed: %s", error.what());
    } catch (...) {
      system_log(LogLevel::Error, "srf.executor", "strand task failed: unknown exception");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    ended_locked();  // task 가 쥔 이름이 사라지기 전에
  }
}

std::string Strand::running_what() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_what_ ? *running_what_ : std::string();
}

void Strand::ended_locked() {
  runner_ = {};
  running_what_ = nullptr;
  ended_cv_.notify_all();
}

bool Strand::wait_running(double timeout_seconds) {
  std::unique_lock<std::mutex> lock(mutex_);
  return ended_cv_.wait_for(lock, std::chrono::duration<double>(timeout_seconds), [this] { return runner_ == std::thread::id{} || runner_ == std::this_thread::get_id(); });
}

}  // namespace srf_engine
