#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

namespace srf_engine {

// 콜백 실행기.
//
// threads == 0: inline 모드. post()가 부른 스레드에서 바로 콜백을 실행한다. 시뮬레이션/테스트처럼
//   결정적이고 지연이 중요한 곳에 쓴다 (스레드 생성/락 없음).
// threads > 0: 공용 워커 스레드 풀. 구독마다 스레드를 만들지 않고, 구독 하나의 메시지는
//   한 번에 하나의 drain 작업으로만 큐에 올라가 순서가 유지된다.
//
// join()은 지금까지 post된 작업(작업 안에서 post한 것 포함)이 모두 끝날 때까지 기다린다.
class Executor {
 public:
  explicit Executor(std::size_t threads = 0);
  ~Executor();

  Executor(const Executor&) = delete;
  Executor& operator=(const Executor&) = delete;

  void post(std::function<void()> task);
  // 워커 안에서 한 가지 일을 끝낼 때마다 부른다: 기다리는 다른 작업이 있으면 task (이어서 할 일) 를 줄 끝에 세우고 true — 부른 쪽은 곧바로 돌아가 스레드를 내준다.
  // 없으면 (또는 inline · 종료 중이면) 아무것도 안 하고 false — 이어서 한다. ROS 2 의 executor 처럼 준비된 것마다 하나씩 돌게 한다
  bool yield(std::function<void()> task);
  [[nodiscard]] bool waiting() const { return waiting_.load(std::memory_order_relaxed) > 0; }  // 워커를 기다리는 작업이 있나
  void join();
  void shutdown();

  [[nodiscard]] bool inline_mode() const { return threads_ == 0; }
  [[nodiscard]] std::size_t thread_count() const { return threads_; }
  [[nodiscard]] std::size_t pending() const;

 private:
  void worker_loop();

  const std::size_t threads_;
  mutable std::mutex mutex_;
  std::condition_variable work_cv_;
  std::condition_variable idle_cv_;
  std::queue<std::function<void()>> tasks_;
  std::vector<std::thread> workers_;
  std::atomic<std::size_t> waiting_{0};  // tasks_ 의 수 (잠그지 않고 보려고)
  std::size_t running_ = 0;
  std::size_t sleeping_ = 0;  // 조건 변수에서 기다리는 워커 수 (있을 때만 깨운다)
  bool stopping_ = false;
};

}  // namespace srf_engine
