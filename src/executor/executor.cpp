#include "srf_engine/executor/executor.hpp"

#include <atomic>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

#include "srf_engine/log/log.hpp"

namespace srf_engine {

Executor::Executor(std::size_t threads) : threads_(threads) {
  if (threads_ > 0) {
    workers_.reserve(threads_);
    for (std::size_t i = 0; i < threads_; ++i) {
      workers_.emplace_back([this] { worker_loop(); });
    }
  }
}

Executor::~Executor() { shutdown(); }

void Executor::post(std::function<void()> task) {
  if (!task) {
    return;
  }
  if (threads_ == 0) {
    try {
      task();
    } catch (const std::exception& error) {
      system_log(LogLevel::Error, "srf.executor", "inline task failed: %s", error.what());
    } catch (...) {
      system_log(LogLevel::Error, "srf.executor", "inline task failed: unknown exception");
    }
    return;
  }
  bool wake = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      return;
    }
    tasks_.push(std::move(task));
    waiting_.store(tasks_.size(), std::memory_order_relaxed);
    wake = sleeping_ > 0;  // 깨어 있는 워커는 큐를 다시 보므로 깨울 필요가 없다
  }
  if (wake) {
    work_cv_.notify_one();
  }
}

bool Executor::yield(std::function<void()> task) {
  if (!waiting()) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_ || tasks_.empty()) {
    return false;
  }
  tasks_.push(std::move(task));  // 깨우지 않는다: 부른 워커가 돌아가서 줄의 앞을 집는다
  waiting_.store(tasks_.size(), std::memory_order_relaxed);
  return true;
}

void Executor::join() {
  if (threads_ == 0) {
    return;
  }
  std::unique_lock<std::mutex> lock(mutex_);
  idle_cv_.wait(lock, [this] { return tasks_.empty() && running_ == 0; });
}

void Executor::shutdown() {
  if (threads_ == 0) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      return;  // 이미 종료 중: 아래 join은 소멸자에서 한 번만
    }
    stopping_ = true;
  }
  work_cv_.notify_all();
  for (auto& worker : workers_) {
    if (worker.joinable() && worker.get_id() != std::this_thread::get_id()) {
      worker.join();
    }
  }
  workers_.clear();
}

std::size_t Executor::pending() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tasks_.size() + running_;
}

void Executor::worker_loop() {
  for (;;) {
    std::function<void()> task;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (!stopping_ && tasks_.empty()) {
        ++sleeping_;
        work_cv_.wait(lock, [this] { return stopping_ || !tasks_.empty(); });
        --sleeping_;
      }
      if (tasks_.empty()) {
        if (stopping_) {
          return;
        }
        continue;
      }
      task = std::move(tasks_.front());
      tasks_.pop();
      waiting_.store(tasks_.size(), std::memory_order_relaxed);
      ++running_;
    }
    try {
      task();
    } catch (const std::exception& error) {
      system_log(LogLevel::Error, "srf.executor", "executor task failed: %s", error.what());
    } catch (...) {
      system_log(LogLevel::Error, "srf.executor", "executor task failed: unknown exception");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      --running_;
      if (tasks_.empty() && running_ == 0) {
        idle_cv_.notify_all();
      }
    }
  }
}

}  // namespace srf_engine
