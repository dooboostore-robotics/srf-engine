#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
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

// 직렬 실행 줄 (Boost.Asio strand, ROS 2 MutuallyExclusive callback group).
// 스레드가 아니라 큐 하나와 "실행 중" 플래그다. 이 줄의 작업은 Executor 공용 큐에 한 번에 하나만
// 올라가므로 서로 동시에 돌지 않는다. 다른 Strand의 작업과는 같은 워커 풀에서 병렬로 돈다.
// 기다리는 작업은 이 큐에 있고 워커 스레드를 차지하지 않는다. 작업 하나를 끝낼 때마다 워커를 기다리는 다른 줄에 스레드를 내준다.
//
// inline Executor에서도 같다: 비어 있으면 부른 스레드에서 바로 실행하고, 이미 실행 중이면
// (콜백 안에서 자기 노드로 발행했거나 다른 스레드가 실행 중) 큐에 넣어 그 실행이 이어서 처리한다.
class Strand : public std::enable_shared_from_this<Strand> {
 public:
  explicit Strand(Executor& executor) : executor_(executor) {}

  Strand(const Strand&) = delete;
  Strand& operator=(const Strand&) = delete;

  // 일은 노드가 지워진 뒤에 시작할 수 있다 (wait_running): this 를 쥔 일은 콜백을 부르기 전에 끊겼는지 (closed · canceled) 보고, 그 표시는 일이 쥔 shared_ptr 안에 둔다 — 지금 올리는 곳은 구독과 타이머 둘뿐이다
  // what: 무엇을 하는 일인지 (토픽 · 타이머 이름). 일이 끝날 때까지 살아 있어야 한다 — 안 끝날 때 알리려고
  void post(std::function<void()> task, const std::string* what = nullptr);

  // 이 줄의 작업 안에서: 이 줄이나 워커를 기다리는 다른 작업이 있나 (있으면 남은 일을 post 로 줄 끝에 세우고 돌아간다)
  [[nodiscard]] bool waiting() const;

  // 줄이 비어 있으면 부른 스레드에서 task를 바로 돌리고 true. 이미 실행 중이면 아무것도 안 하고 false.
  // (타이머 스케줄러가 워커로 넘기는 지연 없이 짧은 콜백을 돌릴 때 쓴다.)
  bool try_run(const std::function<void()>& task, const std::string* what = nullptr);

  // 지금 도는 일만 기다린다 (넘으면 false). 구독 · 타이머를 끊은 뒤 노드를 지우기 전에 부른다.
  //   줄 선 일은 기다리지 않는다: 워커가 다 찼으면 (부른 콜백이 그 하나일 수 있다) 영영 시작하지 못한다. 버리지도 않는다: 끊긴 것이라 콜백은 안 부르고, 타이머는 그때 자기 셈을 닫는다 (TimerManager::join 이 기다린다)
  // 이 줄 안(콜백)에서 부르면 기다리지 않고 true 를 돌려준다 (자기 자신을 기다리면 교착).
  bool wait_running(double timeout_seconds);
  [[nodiscard]] std::string running_what() const;  // 지금 도는 일 (모르면 "")

 private:
  void drain();
  void ended_locked();

  Executor& executor_;
  mutable std::mutex mutex_;
  std::condition_variable ended_cv_;
  std::deque<std::pair<std::function<void()>, const std::string*>> queue_;
  bool running_ = false;    // drain 이 돌거나 워커를 기다린다
  std::thread::id runner_;  // 지금 일을 돌리는 스레드 (없으면 {})
  const std::string* running_what_ = nullptr;
};

}  // namespace srf_engine
