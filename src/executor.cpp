#include "srf_engine/executor.hpp"

#include "srf_engine/log/log.hpp"

#include <cstdio>
#include <exception>
#include <utility>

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
