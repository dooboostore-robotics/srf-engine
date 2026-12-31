#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/executor/executor.hpp"
#include "srf_engine/executor/strand.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/time_source.hpp"
#include "srf_engine/topic/deadline_missed.hpp"
#include "srf_engine/topic/deadline_watch.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/subscription_stats.hpp"

namespace srf_engine::detail {

struct TopicState;
struct ChannelBase;

// 구독 하나. 큐와 콜백은 이 객체가 들고, 스레드/스케줄은 Executor가 맡는다.
// 같은 구독의 메시지는 drain 작업 하나로만 처리되어 순서가 유지된다 (구독마다 스레드를 만들지 않는다).
class SubscriptionBase : public std::enable_shared_from_this<SubscriptionBase> {
 public:
  SubscriptionBase(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                   const std::shared_ptr<TopicState>& state, std::weak_ptr<ChannelBase> channel);
  virtual ~SubscriptionBase() = default;
  SubscriptionBase(const SubscriptionBase&) = delete;
  SubscriptionBase& operator=(const SubscriptionBase&) = delete;

  [[nodiscard]] const std::string& topic() const { return topic_; }
  [[nodiscard]] std::uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  [[nodiscard]] std::uint64_t delivered() const { return delivered_.load(std::memory_order_relaxed); }
  [[nodiscard]] bool closed() const { return closed_.load(std::memory_order_acquire); }
  [[nodiscard]] SubscriptionStats stats() const;
  void on_deadline_missed(DeadlineCallback callback);  // qos.deadline 이 없으면 std::logic_error
  [[nodiscard]] QoS qos() const { return qos_; }
  void set_node(NodeCell node);  // 구독한 노드 (Node 가 알린다)
  [[nodiscard]] NodeCell node() const;
  [[nodiscard]] bool addressed(const Delivery& delivery) const;  // 보낸 쪽이 고른 노드 (Delivery::to) 의 구독인가
  [[nodiscard]] bool last_had_lifespan() const { return lifespan_.load(std::memory_order_relaxed); }  // 마지막 메시지에 lifespan 이 있었다

  virtual void push(const std::shared_ptr<const void>& message, const Delivery& delivery, double now) = 0;
  virtual void drain() = 0;  // Executor가 부르는 큐 비우기 (같은 구독 안에서 순서 보장)
  // 이 구독이 받을 App. asked: 구독할 때 적은 것 (거르기는 그 구독의 filter 가 한다), chosen: 나중에 바꾸는 것 (TopicRegistry::receive_from)
  void ask_from(net::AppFilter from);
  void choose_from(net::AppFilter from);
  [[nodiscard]] net::AppFilter chosen_from() const;
  [[nodiscard]] net::AppFilter wanted_from() const;  // 다른 App 들에게 알릴 것 (노드는 뺀다). 맞지 않는 App 은 보내지 않는다
  std::atomic<bool> from_every_app{false};  // receive_from 이 건드리지 않는다: 보낸 goal 의 답 (ActionClient) 은 지금 고른 App 이 아니어도 와야 한다
  void pause();  // 큐에 쌓기만 한다. 부른 수만큼 start() 할 때까지
  std::atomic<bool> only_from{false};  // 어느 App 의 것만 받을지 적은 구독 (net::AppFilter::names_apps)
  virtual void forget_origin(std::uint64_t origin) = 0;  // App 이 떠났다. 이미 받은 것은 콜백까지 가지만, 떠난 App 들의 것은 노드 이름마다 (명령은 모두 합쳐) depth 개까지다
  virtual void origin_back(std::uint64_t origin) = 0;    // 그 App 이 다시 붙었다: 남은 것은 다시 그 App 의 몫이다

  void start();
  void cancel();  // 도는 콜백은 기다리지 않는다
  // cancel() 하고 지금 도는 콜백이 끝나기를 기다린다: 돌아온 뒤에는 콜백이 잡은 것을 지워도 된다 (on_deadline_missed 의 콜백은 기다리지 않는다).
  //   콜백이 잡는 잠금을 쥔 채로도, 콜백이 기다리는 스레드에서도 부르지 않는다 (교착). 이 구독의 콜백 안에서 부르면 자신은 기다리지 않는다
  void cancel_and_wait();
  void close();

 protected:
  virtual void clear_queue_locked() = 0;

  // 큐에 넣어도 되나: deadline 이 맞고 lifespan 이 안 지났다 (아니면 세고 false)
  bool accept(const Delivery& delivery, double now);
  [[nodiscard]] bool from_chosen_app(const Delivery& delivery) const;  // 이 App 안에서 낸 것은 늘 받는다
  // 콜백에 줘도 되나: 큐에서 기다리는 사이 lifespan 이 지났으면 세고 false
  bool deliver(const Delivery& delivery);
  void schedule();
  void run();         // drain() 을 돌리고, 도는 동안 어느 스레드인지 적어 둔다 (cancel_and_wait)
  void post_drain();  // strand가 있으면 그 줄로, 없으면 Executor로 drain을 올린다
  bool yield();       // drain 이 콜백 하나를 끝낼 때마다: 기다리는 다른 일이 있으면 drain 을 줄 끝에 다시 세우고 true (느린 구독이 같은 노드의 타이머 · 서비스를 굶기지 않게)

  const std::string topic_;
  const QoS qos_;
  Executor& executor_;
  std::shared_ptr<Strand> strand_;  // Node의 직렬 줄 (없으면 구독 단위로만 직렬)
  std::weak_ptr<TopicState> state_;
  std::weak_ptr<ChannelBase> channel_;  // cancel()이 이 채널의 구독 목록에서만 자신을 뺀다
  mutable std::mutex mutex_;
  NodeCell node_;  // mutex_
  net::AppFilter asked_, chosen_;  // mutex_
  bool scheduled_ = false;
  std::vector<std::thread::id> running_;  // mutex_ · run() 안에 있는 스레드. 넘겨주는 순간 (yield) 에는 둘일 수 있다
  std::condition_variable ended_;
  int paused_ = 1;  // 만든 쪽의 start() 를 기다린다
  std::atomic<bool> closed_{false};
  std::atomic<std::uint64_t> dropped_{0};
  std::atomic<std::uint64_t> delivered_{0};
  std::atomic<std::uint64_t> expired_{0}, incompatible_{0};
  std::atomic<double> age_{-1.0};  // 마지막 메시지의 나이 (못 재면 −1)
  std::atomic<bool> age_unknown_{false};
  std::atomic<bool> lifespan_{false};
  const std::shared_ptr<TimeSource> time_;
  std::shared_ptr<DeadlineWatch> watch_;  // qos.deadline 이 있을 때만
};

}  // namespace srf_engine::detail
