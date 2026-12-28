#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/net/origin.hpp"
#include "srf_engine/executor.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/timer.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine {

// 구독 하나가 센 것 (topic_info() 는 토픽의 구독들을 더한다 — 나이는 가장 어린 것)
struct SubscriptionStats {
  std::uint64_t received = 0;         // 콜백에 준 수
  std::uint64_t dropped = 0;          // 큐가 넘쳐 버린 수 (KEEP_LAST)
  std::uint64_t expired = 0;          // lifespan 이 지나 버린 수
  std::uint64_t deadline_missed = 0;  // deadline 을 어긴 횟수
  std::uint64_t incompatible = 0;     // 보내는 쪽의 deadline 이 맞지 않아 이어지지 않은 메시지 수
  double deadline = 0.0;              // 이 구독이 바라는 간격 (0 = 없음)
  double age = -1.0;                  // 마지막으로 받은 메시지의, 콜백에 줄 때의 나이 (초). −1 = 아직 없거나 못 잰다 (시계 차이를 모르는 App)
  bool age_unknown = false;           // 마지막 메시지의 나이를 못 쟀다. lifespan 이 있으면 도착한 뒤 기다린 시간만 센다
  bool late = false;                  // 지금 deadline 을 넘겨 안 오고 있다
  // 사람이 볼 일이 있나: 늦어 버렸거나 deadline 을 어기고 있거나 맞지 않는다
  [[nodiscard]] bool attention() const { return expired > 0 || late || incompatible > 0; }
};
// "받음 120 · 버림 3 (늦음 2) · 나이 12 ms · deadline 어김 1"
[[nodiscard]] std::string to_string(const SubscriptionStats& stats);

// 이 App 의 토픽 끝 하나 = 발행자 하나 · 구독 하나 (rclcpp::TopicEndpointInfo)
struct TopicEndpoint {
  std::string topic;
  std::string type;
  std::string node;        // 노드를 거치지 않고 context().topics() 로 바로 내거나 받으면 "" (어느 노드인지 모른다)
  std::string node_class;  // 그 노드의 C++ 클래스, 이름공간까지 (모르면 "")
  bool publisher = false;  // 아니면 구독
  QoS qos;                 // 발행자는 마지막으로 낸 것의 QoS
  SubscriptionStats stats{};  // 구독만
  std::string parameter;      // 발행자: 이 토픽을 켜고 끄는 노드의 파라미터 (Node::switch_topic). 비면 스위치가 없다
  bool on = true;             // 발행자: 지금 켜져 있나
  std::uint64_t node_id = 0;  // Node::id() (0 = 모른다). 맨 끝에: 앞의 칸을 차례로 채우는 앱이 있다
};

// deadline 을 어겼다 (rclcpp::QOSDeadlineRequestedInfo · QOSDeadlineOfferedInfo 와 같다)
struct DeadlineMissed {
  std::uint64_t total_count = 0;         // 지금까지
  std::uint64_t total_count_change = 0;  // 지난번 알린 뒤로
};
using DeadlineCallback = std::function<void(const DeadlineMissed&)>;

namespace detail {

// 노드 하나의 이름칸. 클래스는 생성자가 끝나야 정해지므로 (Node::note_class) 발행자 · 구독이 값이 아니라 칸을 나눠 든다. nullptr = 노드를 거치지 않았다
using NodeCell = std::shared_ptr<std::atomic<const net::detail::NodeName*>>;
[[nodiscard]] inline const net::detail::NodeName* node_of(const NodeCell& cell) { return cell ? cell->load(std::memory_order_acquire) : nullptr; }

// 메시지와 함께 큐 · latched 기록에 담는 것. 시각은 이 App 의 단조 시각 (TimeSource::monotonic)
struct Delivery {
  std::uint64_t origin = 0;  // 보낸 App id (0 = 이 App) — 늦은 구독도 App 으로 거른다
  double sent = 0.0;         // 보낸 때 (다른 App 의 것은 시계 차이로 고친 어림값, 모르면 도착한 때)
  double expires = 0.0;      // 이때가 지나면 lifespan 이 확실히 지났다 (시계 차이의 불확실도까지 더한 값, 없으면 무한대)
  double deadline = 0.0;     // 보내는 쪽이 약속한 간격 (0 = 없음)
  bool age_known = true;
  const net::detail::NodeName* node = nullptr;  // 보낸 노드 (nullptr = 모른다)
  bool gone = false;         // 큐에서 기다리는 사이 보낸 App 이 떠났다
  net::AppFilter to{};       // 노드까지 고른 publish 의 to: 맞는 노드의 구독에만 준다 (비면 모두 — App 만 골랐으면 이 App 의 구독은 다 받는다)
};
// node: 이 App 이 낸다면 그 노드. 다른 App 의 것을 다시 내는 중이면 처음 낸 노드를 쓴다
[[nodiscard]] Delivery make_delivery(const void* message, const QoS& qos, double now, const NodeCell& node);
// 구독의 from 에 맞나. self: 이 App 의 id · 이름
[[nodiscard]] bool from_chosen(const net::AppFilter& from, const Delivery& delivery, std::uint64_t self_id, const std::string& self_name);

// 간격 지키기를 보는 쪽 하나 (구독이 받는 간격 · Publisher 가 내는 간격). 첫 메시지부터 센다 (DDS 와 같다)
class DeadlineWatch {
 public:
  DeadlineWatch(double period, std::shared_ptr<TimeSource> time) : period_(period), time_(std::move(time)) {}
  void touch(double now);  // 메시지가 왔다 · 냈다
  void check();            // 타이머가 부른다: 넘긴 만큼 세고 알린다
  void set_callback(DeadlineCallback callback);
  [[nodiscard]] double period() const { return period_; }
  [[nodiscard]] std::uint64_t missed() const;
  [[nodiscard]] bool late() const;
  // timers 의 타이머로 check() 를 돌린다 (간격의 1/4 마다 — 어긴 것을 그 안에 알린다). watch 가 사라지면 타이머도 끝난다
  static std::shared_ptr<DeadlineWatch> start(double period, const std::shared_ptr<TimeSource>& time, TimerManager* timers, std::shared_ptr<Strand> strand);
  void stop() { timer_.cancel(); }
  void rest();  // 토픽을 껐다: 다음 메시지까지 세지 않는다
  ~DeadlineWatch() { stop(); }

 private:
  const double period_;
  const std::shared_ptr<TimeSource> time_;
  mutable std::mutex mutex_;
  bool started_ = false;
  double last_ = 0.0;  // 마지막 메시지
  double mark_ = 0.0;  // 여기까지는 세었다
  std::uint64_t missed_ = 0, told_ = 0;  // 센 수 · 알린 수
  DeadlineCallback callback_;
  Timer timer_;
};

// depth 를 낸 노드마다 세나 (ROS 의 depth 는 발행자마다다). depth 1 이고 latched 가 아닌 것 (명령) 만 App 마다 하나다: 한 노드의 옛 명령이 다른 노드의 새 명령과 나란히 기다리지 않게
[[nodiscard]] inline bool counts_by_node(const QoS& qos) { return qos.latched() || qos.depth.value_or(1) > 1; }
// 노드는 id 가 아니라 이름으로 가린다: App 을 다시 켜거나 클래스가 정해지기 전에 낸 것도 같은 노드의 것이다. 모르는 노드끼리는 하나로 센다
[[nodiscard]] inline bool same_node(const Delivery& a, const Delivery& b) {
  return a.node == b.node || (a.node != nullptr && b.node != nullptr && a.node->node == b.node->node);
}

// 막 뒤에 넣은 것 (last) 을 낸 쪽의 몫을 마지막 depth 개로 줄인다. 버린 수를 돌려준다.
//   App 마다 (by_node 면 그 App 의 노드마다) 센다: 한데 세면 같은 토픽을 내는 다른 App (중계로 온 로봇) 의 값이 앞 App 의 값을 밀어낸다.
//   크기는 낸 쪽의 수 × depth — 떠난 App 들의 몫은 노드 이름마다 (by_node 가 아니면 모두 합쳐) depth 개 (SubscriptionBase::forget_origin)
template <class Queue>
std::size_t keep_last(Queue& queue, const Delivery& last, std::size_t depth, bool by_node) {
  std::size_t dropped = 0;
  std::size_t same = 0;
  for (auto it = queue.rbegin(); it != queue.rend(); ++it) {
    if (it->second.origin == last.origin && (!by_node || same_node(it->second, last)) && ++same > depth) {
      queue.erase(std::next(it).base());
      ++dropped;
      break;
    }
  }
  return dropped;
}

// latched 기록: 낸 노드마다, 고른 노드 (to) 마다 마지막 depth 개 — 한 노드에게 남긴 값이 다른 노드의 것을 밀어내지 않게
//   고르는 글은 상대가 짓는 것이라 낸 노드마다 kMaxKeptTargets 가지까지만 따로 센다
inline constexpr std::size_t kMaxKeptTargets = 64;
template <class History>
void keep_history(History& history, const Delivery& last, std::size_t depth) {
  const std::string target = net::to_string(last.to);
  std::size_t same = 0, all = 0;
  for (auto it = history.rbegin(); it != history.rend(); ++it) {
    if (it->second.origin != last.origin || !same_node(it->second, last)) continue;
    if (++all > depth * kMaxKeptTargets || (net::to_string(it->second.to) == target && ++same > depth)) {
      history.erase(std::next(it).base());
      return;
    }
  }
}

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
  std::atomic<bool> only_from{false};  // 어느 App 의 것만 받을지 적은 구독 (net::AppFilter::names_apps)
  virtual void forget_origin(std::uint64_t origin) = 0;  // App 이 떠났다. 이미 받은 것은 콜백까지 가지만, 떠난 App 들의 것은 노드 이름마다 (명령은 모두 합쳐) depth 개까지다
  virtual void origin_back(std::uint64_t origin) = 0;    // 그 App 이 다시 붙었다: 남은 것은 다시 그 App 의 몫이다

  void start();
  void cancel();
  void close();

 protected:
  virtual void clear_queue_locked() = 0;

  // 큐에 넣어도 되나: deadline 이 맞고 lifespan 이 안 지났다 (아니면 세고 false)
  bool accept(const Delivery& delivery, double now);
  // 콜백에 줘도 되나: 큐에서 기다리는 사이 lifespan 이 지났으면 세고 false
  bool deliver(const Delivery& delivery);
  void schedule();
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
  bool scheduled_ = false;
  bool paused_ = true;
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

template <class T>
class SubscriptionImpl final : public SubscriptionBase {
 public:
  SubscriptionImpl(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                   const std::shared_ptr<TopicState>& state, std::weak_ptr<ChannelBase> channel,
                   std::function<void(const T&)> callback, std::function<bool(const T&, const Delivery&)> filter = {})
      : SubscriptionBase(std::move(topic), qos, executor, std::move(strand), state, std::move(channel)),
        callback_(std::move(callback)), filter_(std::move(filter)) {}

  void push(const std::shared_ptr<const void>& message, const Delivery& delivery, double now) override {
    if (!addressed(delivery)) return;
    auto typed = std::shared_ptr<const T>(message, static_cast<const T*>(message.get()));
    if (filter_ && !filter_(*typed, delivery)) {
      return;  // 큐에 넣기 전에 거른다: 걸러질 메시지가 KEEP_LAST 자리를 밀어내지 않게
    }
    if (!accept(delivery, now)) {
      return;
    }
    bool post = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_.load(std::memory_order_relaxed)) {
        return;
      }
      queue_.emplace_back(typed, delivery);
      if (qos_.depth.has_value()) {
        dropped_.fetch_add(keep_last(queue_, queue_.back().second, *qos_.depth, counts_by_node(qos_)), std::memory_order_relaxed);
      }
      if (!paused_ && !scheduled_) {
        scheduled_ = true;
        post = true;
      }
    }
    if (post) {
      post_drain();
    }
  }

  void drain() override {
    for (;;) {
      std::shared_ptr<const T> message;
      Delivery delivery;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_.load(std::memory_order_relaxed) || queue_.empty()) {
          scheduled_ = false;
          return;
        }
        message = std::move(queue_.front().first);
        delivery = queue_.front().second;
        queue_.pop_front();
      }
      if (!deliver(delivery)) {
        continue;
      }
      try {
        const net::detail::OriginScope scope(delivery.origin, delivery.node);  // net::message_origin()
        callback_(*message);
      } catch (const std::exception& error) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: %s\n", topic_.c_str(), error.what());
      } catch (...) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: unknown exception\n", topic_.c_str());
      }
      delivered_.fetch_add(1, std::memory_order_relaxed);
      if (yield()) {
        return;  // scheduled_ 는 그대로: 차례가 오면 큐의 앞부터 이어서 한다
      }
    }
  }

 protected:
  void clear_queue_locked() override { queue_.clear(); }

 public:
  void forget_origin(std::uint64_t origin) override {
    if (!qos_.depth) return;  // KEEP_ALL 은 버리지 않는다
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [message, delivery] : queue_) delivery.gone = delivery.gone || delivery.origin == origin;
    // 붙었다 떠나기를 되풀이하는 상대가 큐를 키우지 못하게: 오래된 것부터 버린다
    std::map<std::string_view, std::size_t> kept;
    std::deque<std::pair<std::shared_ptr<const T>, Delivery>> left;
    for (auto it = queue_.rbegin(); it != queue_.rend(); ++it) {
      const auto* node = counts_by_node(qos_) ? it->second.node : nullptr;
      if (!it->second.gone || ++kept[node ? std::string_view(node->node) : std::string_view()] <= *qos_.depth) left.push_front(std::move(*it));
      else dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    queue_ = std::move(left);
  }
  void origin_back(std::uint64_t origin) override {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [message, delivery] : queue_)
      if (delivery.origin == origin) delivery.gone = false;
  }

 private:
  std::function<void(const T&)> callback_;
  std::function<bool(const T&, const Delivery&)> filter_;  // 메시지, 보낸 App · 노드 → 받을지 (발행하는 스레드에서 돈다)
  std::deque<std::pair<std::shared_ptr<const T>, Delivery>> queue_;
};

using SubscriberList = std::vector<std::shared_ptr<SubscriptionBase>>;

struct ChannelBase {
  std::type_index type{typeid(void)};
  std::string type_name;
  // 채널마다 자기 락: 구독 목록과 latched 기록을 지킨다. 서로 다른 토픽의 발행은 서로 막지 않는다.
  mutable std::mutex mutex;
  // 발행은 이 스냅샷의 shared_ptr만 복사한다 (구독 목록을 매 메시지마다 복사하지 않는다).
  std::shared_ptr<const SubscriberList> subscribers = std::make_shared<const SubscriberList>();
  std::atomic<std::uint64_t> messages{0};
  std::vector<std::pair<NodeCell, QoS>> publishers;  // 이 App 의 발행자: 노드 → 마지막으로 낸 QoS (mutex)
  QoS kept_qos;  // latched 기록에 마지막으로 넣은 것의 QoS (mutex)
  void note_publisher_locked(const NodeCell& node, const QoS& qos) {
    for (auto& [name, known] : publishers) {
      if (name != node) continue;
      if (!(known == qos)) known = qos;
      return;
    }
    publishers.emplace_back(node, qos);
  }
  virtual ~ChannelBase() = default;
  // 끊긴 App 의 latched 기록을 지운다. 이미 받아 구독 큐에 있는 것은 콜백까지 간다 (DDS 처럼, SubscriptionBase::forget_origin): 나간다는 마지막 말도 거기 있다
  void forget_origin(std::uint64_t origin) {
    std::shared_ptr<const SubscriberList> list;
    {
      std::lock_guard<std::mutex> lock(mutex);
      forget_history_locked(origin);
      list = subscribers;
    }
    for (const auto& subscriber : *list) subscriber->forget_origin(origin);
  }
  void origin_back(std::uint64_t origin) {
    std::shared_ptr<const SubscriberList> list;
    {
      std::lock_guard<std::mutex> lock(mutex);
      list = subscribers;
    }
    for (const auto& subscriber : *list) subscriber->origin_back(origin);
  }

  // latched 기록을 옛것부터 준다. 그동안 채널을 잠근다: 새로 나온 값이 옛값보다 먼저 가지 않는다
  virtual void each_kept(const std::function<void(const std::shared_ptr<const void>&, const QoS&, const Delivery&)>& give) = 0;

 protected:
  virtual void forget_history_locked(std::uint64_t origin) = 0;
};

template <class T>
struct Channel final : ChannelBase {
  std::deque<std::pair<std::shared_ptr<const T>, Delivery>> history;  // latched 기록
  void each_kept(const std::function<void(const std::shared_ptr<const void>&, const QoS&, const Delivery&)>& give) override {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& [message, delivery] : history) give(message, kept_qos, delivery);
  }

 protected:
  void forget_history_locked(std::uint64_t origin) override {
    std::erase_if(history, [origin](const auto& entry) { return entry.second.origin == origin; });
  }
};

// 노드가 내는 토픽 하나의 스위치 (Node::switch_topic). 끄면 구독자 · 네트워크 · 녹화 어디에도 나가지 않는다.
struct PublishGate {
  std::string parameter;  // 켜고 끄는 파라미터 이름
  bool clear = false;     // latched 토픽을 끌 때 빈 것 (T{}) 을 한 번 낸다
  std::atomic<bool> on{true};

  std::mutex mutex;  // 아래 모두
  std::deque<std::shared_ptr<const void>> kept;  // latched: 노드가 마지막에 낸 depth 개 (꺼진 동안의 것도)
  std::size_t unsent = 0;                        // 켤 때 낼 것: kept 의 뒤에서 몇 개 (꺼진 동안 온 것. 끌 때 빈 것을 냈으면 전부)
  bool moving = false;                           // 속도 명령: 마지막에 낸 것이 0 이 아니다 → 끌 때 0 을 한 번
  net::AppFilter to;                             // 그 명령을 보낸 대상
  std::set<std::string> statuses;                // 진단: 낸 status 이름들 → 끌 때 꺼 두었다고 알린다
  std::function<void(const std::shared_ptr<const void>&)> send;  // 문을 거치지 않고 낸다 (nullptr = T{})
  std::vector<std::weak_ptr<DeadlineWatch>> watches;
};

using PublishHook = std::function<void(const std::string&, std::type_index,
                                      const std::shared_ptr<const void>&, QoS, const Delivery&)>;
using SubscriptionHook = std::function<void()>;
// 발행을 엿보는 훅 목록 (탭). 발행할 때마다 스냅샷 포인터만 복사한다 (등록/해제 때만 목록을 새로 만든다).
using PublishHooks = std::vector<std::pair<std::uint64_t, PublishHook>>;

using OriginGone = std::function<void(std::uint64_t)>;  // 끊긴 App 의 id. 0 = 이 App 이 닫혔다 (모두 끊긴 것)

struct TopicState {
  // mutex: 채널 표(이름 → 채널), 훅 목록 교체, subscription_hook. 발행 경로에서는 잡지 않는다 (Publisher).
  mutable std::mutex mutex;
  std::unordered_map<std::string, std::shared_ptr<ChannelBase>> channels;
  std::unordered_map<std::string, std::vector<std::pair<std::string, std::shared_ptr<PublishGate>>>> gates;  // 토픽 → (노드, 스위치)
  std::map<std::string, NodeCell, std::less<>> nodes;  // 노드 이름 → 이름칸 (노드가 사라져도 남는다: 이름은 Context 안에서 다시 쓰이지 않는다)
  NodeCell node_locked(std::string_view node) {
    if (node.empty()) return nullptr;
    auto found = nodes.find(node);
    if (found == nodes.end()) found = nodes.emplace(node, std::make_shared<NodeCell::element_type>(net::detail::node_name(std::string(node), {}, 0))).first;
    return found->second;
  }
  std::shared_ptr<PublishGate> gate_locked(const std::string& topic, std::string_view node) const {
    if (node.empty()) return nullptr;
    const auto found = gates.find(topic);
    if (found == gates.end()) return nullptr;
    for (const auto& [name, gate] : found->second) if (name == node) return gate;
    return nullptr;
  }
  // 발행 훅: 불변 목록을 원자 포인터로 바꿔 끼운다 (발행은 락 없이 읽는다). 예전 목록은 여기서 살려 둔다
  // (등록은 프로세스당 몇 번이라 쌓여도 작다).
  std::vector<std::shared_ptr<const PublishHooks>> hook_versions{std::make_shared<const PublishHooks>()};
  std::atomic<const PublishHooks*> publish_hooks{hook_versions.front().get()};
  std::uint64_t next_hook_id = 1;
  SubscriptionHook subscription_hook;
  std::shared_ptr<const std::function<std::size_t(const std::string&)>> remote_subscriptions;  // 다른 App 의 구독 수 (PeerNetwork 가 단다)
  std::vector<std::weak_ptr<const OriginGone>> origin_gone;  // App 이 끊기면 부를 것 (mutex)
  std::uint64_t self_id = 0;  // 이 App (Context 가 만들 때 한 번) — 이 App 의 노드를 고르는 구독이 견준다
  std::string self_name;
  std::atomic<bool> stopping{false};
  bool closing = false;  // tell_closing (mutex)
  std::shared_ptr<TimeSource> time = std::make_shared<SystemTimeSource>();  // lifespan · deadline · 나이를 재는 시간 (Context 의 것)
  TimerManager* timers = nullptr;                                            // deadline 을 보는 타이머 (Context 의 것, 없으면 보지 않는다)
};

// 발행 본체. 채널은 이미 찾아 둔 상태다 (Publisher는 이름 조회 없이 바로 온다). 잡는 락은 이 채널의 것뿐이다.
template <class T>
void publish_to(TopicState& state, Channel<T>& channel, const std::string& topic, const std::shared_ptr<const T>& message,
                QoS qos, const NodeCell& node) {
  if (state.stopping.load(std::memory_order_acquire)) {
    return;
  }
  const double now = state.time->monotonic();
  const Delivery delivery = make_delivery(message.get(), qos, now, node);
  std::shared_ptr<const SubscriberList> subscribers;
  {
    std::lock_guard<std::mutex> lock(channel.mutex);
    channel.messages.fetch_add(1, std::memory_order_relaxed);
    if (net::detail::receiving_message().message != message.get()) channel.note_publisher_locked(node, qos);  // 네트워크로 온 것은 이 App 이 낸 것이 아니다
    if (qos.latched()) {
      channel.history.emplace_back(message, delivery);
      channel.kept_qos = qos;
      keep_history(channel.history, delivery, qos.depth.value_or(1));
    }
    subscribers = channel.subscribers;
  }
  const PublishHooks* hooks = state.publish_hooks.load(std::memory_order_acquire);
  for (const auto& subscriber : *subscribers) {
    subscriber->push(message, delivery, now);
  }
  if (!hooks->empty()) {
    const std::shared_ptr<const void> erased(message);
    for (const auto& [id, hook] : *hooks) {
      (void)id;
      hook(topic, std::type_index(typeid(T)), erased, qos, delivery);
    }
  }
}

inline bool moves(const msgs::Twist& v) { return v.linear.x != 0.0 || v.linear.y != 0.0 || v.linear.z != 0.0 || v.angular.x != 0.0 || v.angular.y != 0.0 || v.angular.z != 0.0; }

// 스위치를 지나 낸다. 꺼져 있으면 latched 만 기억해 두고 (켤 때 낸다) 돌아간다
template <class T>
void publish_gated(const std::shared_ptr<TopicState>& state, const std::shared_ptr<Channel<T>>& channel, const std::string& topic,
                   const std::shared_ptr<const T>& message, QoS qos, const NodeCell& node, PublishGate* gate) {
  constexpr bool velocity = std::is_same_v<T, msgs::Twist>, diagnostics = std::is_same_v<T, msgs::DiagnosticArray>;
  if (gate != nullptr) {
    const bool on = gate->on.load(std::memory_order_acquire);
    if (velocity || diagnostics || qos.latched()) {
      std::lock_guard<std::mutex> lock(gate->mutex);
      if (!gate->send) {
        gate->send = [weak = std::weak_ptr<TopicState>(state), channel, topic, qos, node](const std::shared_ptr<const void>& what) {
          const auto alive = weak.lock();
          if (alive) publish_to<T>(*alive, *channel, topic, what ? std::static_pointer_cast<const T>(what) : std::make_shared<const T>(), qos, node);
        };
      }
      if (qos.latched()) {
        gate->kept.push_back(message);
        while (gate->kept.size() > qos.depth.value_or(1)) gate->kept.pop_front();
        if (!on) gate->unsent = std::min(gate->unsent + 1, gate->kept.size());
      }
      if constexpr (velocity) {
        if (on) {
          gate->moving = moves(*message);
          gate->to = net::detail::publish_target();
        }
      }
      if constexpr (diagnostics) {
        if (on) for (const auto& status : message->status) gate->statuses.insert(status.name);
      }
    }
    if (!on) return;
  }
  publish_to<T>(*state, *channel, topic, message, qos, node);
  // 문을 지난 뒤 여기까지 오는 사이에 껐으면 이것이 끄는 말 (속도 0 · DIAGNOSTIC_OFF) 보다 늦게 나갔을 수 있다: 끄는 말을 한 번 더
  //   set_publishing 은 문을 닫고 (on) 큐에 넣고, 여기는 큐에 넣고 문을 본다: 이것이 뒤에 들어갔으면 닫힌 문이 꼭 보인다 (큐의 락 · seq_cst). 그 사이 다시 켰으면 0 이 하나 끼거나 진단이 다음 주기까지 빈다
  if constexpr (velocity || diagnostics) {
    if (gate == nullptr || gate->on.load()) return;
    T last{};
    if constexpr (velocity) {
      if (!moves(*message)) return;
    } else {
      last.header = message->header;
      for (const auto& status : message->status) last.status.push_back({0, status.name, DIAGNOSTIC_OFF, "", {}});
    }
    publish_to<T>(*state, *channel, topic, std::make_shared<const T>(std::move(last)), qos, node);
  }
}

}  // namespace detail

// 발행 손잡이 (rclcpp::Publisher). 만들 때 채널을 한 번 찾아 두고, publish마다 이름 해시/맵 조회를
// 하지 않는다. 타입이 다른 채널이면 만들 때 예외가 난다. 복사해도 같은 채널을 가리킨다.
template <class T>
class Publisher {
 public:
  Publisher() = default;
  Publisher(std::shared_ptr<detail::TopicState> state, std::shared_ptr<detail::Channel<T>> channel, std::string topic,
            QoS qos, std::shared_ptr<detail::DeadlineWatch> watch = nullptr, detail::NodeCell node = nullptr, std::shared_ptr<detail::PublishGate> gate = nullptr)
      : state_(std::move(state)), channel_(std::move(channel)), topic_(std::move(topic)), qos_(qos), watch_(std::move(watch)), node_(std::move(node)), gate_(std::move(gate)) {}

  void publish(T message) const { publish(std::make_shared<const T>(std::move(message))); }

  void publish(std::shared_ptr<const T> message) const {
    if (!message || !state_) {
      return;
    }
    if (watch_ && (!gate_ || gate_->on.load(std::memory_order_acquire))) {
      watch_->touch(state_->time->monotonic());
    }
    detail::publish_gated<T>(state_, channel_, topic_, message, qos_, node_, gate_.get());
  }

  // 약속한 간격 (qos.deadline) 안에 내지 않으면 부른다 (OfferedDeadlineMissed). qos.deadline 이 없으면 std::logic_error
  void on_deadline_missed(DeadlineCallback callback) const {
    if (!watch_) throw i18n::ErrorOf<std::logic_error>("srf-engine.topic.on_deadline_missed_the_qos", topic_.c_str());
    watch_->set_callback(std::move(callback));
  }
  [[nodiscard]] std::uint64_t deadline_missed() const { return watch_ ? watch_->missed() : 0; }
  [[nodiscard]] const std::shared_ptr<detail::DeadlineWatch>& watch() const { return watch_; }

  // 받는 쪽의 수 (ROS 2 get_subscription_count): 이 App 의 구독 + 구독한 다른 App 의 수 (한 App 은 몇 번을 구독해도 하나). 0 이면 비싼 계산을 건너뛴다
  [[nodiscard]] std::size_t get_subscription_count() const {
    if (!state_) return 0;
    std::shared_ptr<const std::function<std::size_t(const std::string&)>> remote;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      remote = state_->remote_subscriptions;
    }
    std::size_t local = 0;
    {
      std::lock_guard<std::mutex> lock(channel_->mutex);
      local = channel_->subscribers->size();
    }
    return local + (remote && *remote ? (*remote)(topic_) : 0);
  }

  [[nodiscard]] bool valid() const { return state_ != nullptr; }
  [[nodiscard]] const std::string& topic() const { return topic_; }
  [[nodiscard]] QoS qos() const { return qos_; }

 private:
  std::shared_ptr<detail::TopicState> state_;
  std::shared_ptr<detail::Channel<T>> channel_;
  std::string topic_;
  QoS qos_{};
  std::shared_ptr<detail::DeadlineWatch> watch_;  // qos.deadline 이 있을 때만 (손잡이 복사본들이 나눠 쓰고, 다 사라지면 끝난다)
  detail::NodeCell node_;  // 만든 노드
  std::shared_ptr<detail::PublishGate> gate_;  // 그 노드의 이 토픽 스위치
};

// 구독 손잡이. cancel()로 명시적으로 끊는다. Node가 만든 구독은 Node가 소멸할 때 정리한다.
template <class T>
class Subscription {
 public:
  Subscription() = default;
  explicit Subscription(std::shared_ptr<detail::SubscriptionImpl<T>> impl) : impl_(std::move(impl)) {}

  void cancel() {
    if (impl_) {
      impl_->cancel();
      impl_.reset();
    }
  }

  [[nodiscard]] bool valid() const { return impl_ && !impl_->closed(); }
  [[nodiscard]] std::uint64_t dropped() const { return impl_ ? impl_->dropped() : 0; }
  [[nodiscard]] std::uint64_t delivered() const { return impl_ ? impl_->delivered() : 0; }
  [[nodiscard]] SubscriptionStats stats() const { return impl_ ? impl_->stats() : SubscriptionStats{}; }
  // qos.deadline 안에 메시지가 안 오면 부른다 (RequestedDeadlineMissed) — 콜백과 같은 줄에서. qos.deadline 이 없으면 std::logic_error
  void on_deadline_missed(DeadlineCallback callback) const {
    if (impl_) impl_->on_deadline_missed(std::move(callback));
  }
  [[nodiscard]] std::string topic() const { return impl_ ? impl_->topic() : std::string{}; }
  [[nodiscard]] std::shared_ptr<detail::SubscriptionBase> base() const { return impl_; }

 private:
  std::shared_ptr<detail::SubscriptionImpl<T>> impl_;
};

// 토픽 이름 -> 타입이 고정된 채널. 발행은 shared_ptr<const T>를 구독자 큐에 넣기만 하므로
// 구독자 수와 무관하게 메시지 복사가 한 번도 없다.
class TopicRegistry {
 public:
  explicit TopicRegistry(Executor& executor);
  ~TopicRegistry();

  TopicRegistry(const TopicRegistry&) = delete;
  TopicRegistry& operator=(const TopicRegistry&) = delete;

  // strand: 콜백을 올릴 직렬 줄. Node::subscribe가 자기 줄을 넘긴다. 없으면 구독 단위로만 순서를 지킨다.
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos = QOS_DEFAULT,
                            std::shared_ptr<Strand> strand = nullptr) {
    return subscribe<T>(topic, std::move(callback), qos, net::AppFilter{}, {}, std::move(strand));
  }
  // 거르는 구독: 내용으로 (where) — 받은 쪽에서 거른다 (네트워크로는 이미 왔다). 가볍게: 발행하는 스레드에서 돈다
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            std::function<bool(const T&)> where, std::shared_ptr<Strand> strand = nullptr) {
    return subscribe<T>(topic, std::move(callback), qos, net::AppFilter{}, std::move(where), std::move(strand));
  }
  // 보낸 App · 노드로 (from: {"pak"} · {"pak:lidar_front"} · {":lidar_front"}, 어느 항목에든 맞으면 한 번) + 내용으로 (where, 없어도 된다)
  //   노드를 적은 항목은 이 App 의 노드에도 맞는다. App 만 적은 항목은 다른 App 의 것만 받는다
  //   shortcut: 받는 쪽에서만 거른다 — 다른 App 의 것도 Wi-Fi 는 탄다. 대역폭이 문제면 구독 광고에 실어 보내는 쪽에서 거른다
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            net::AppFilter from, std::function<bool(const T&)> where = {},
                            std::shared_ptr<Strand> strand = nullptr, std::string_view node = {}) {
    auto state = state_;
    std::function<bool(const T&, const detail::Delivery&)> filter;
    const bool narrowed = from.names_apps();  // ":lidar_front" 는 App 을 고른 것이 아니다 (only_from_chosen_apps)
    if (!from.any() || where) {
      filter = [from = std::move(from), where = std::move(where), id = state->self_id, name = state->self_name](const T& message, const detail::Delivery& delivery) {
        return detail::from_chosen(from, delivery, id, name) && (!where || where(message));
      };
    }
    std::shared_ptr<detail::SubscriptionImpl<T>> impl;
    detail::SubscriptionHook subscription_hook;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->stopping.load()) {
        throw i18n::Error("srf-engine.topic.the_topicregistry_has_shut_down");
      }
      auto channel = get_or_create_channel_locked<T>(state, topic);
      impl = std::make_shared<detail::SubscriptionImpl<T>>(topic, qos, executor_, std::move(strand), state, channel,
                                                           std::move(callback), std::move(filter));
      impl->only_from = narrowed;
      impl->set_node(state->node_locked(node));  // 아래의 남은 값이 이 노드의 것인지 보기 전에
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      {
        auto subscribers = std::make_shared<detail::SubscriberList>(*channel->subscribers);
        subscribers->push_back(impl);
        channel->subscribers = std::move(subscribers);
      }
      if (qos.latched()) {
        const double now = state->time->monotonic();
        const std::size_t depth = qos.depth.value_or(1);
        std::vector<const typename decltype(channel->history)::value_type*> mine;
        for (const auto& kept : channel->history)
          if (impl->addressed(kept.second)) mine.push_back(&kept);
        for (std::size_t i = 0; i < mine.size(); ++i) {
          std::size_t newer = 0;  // App 의 노드마다 마지막 depth 개만, 낸 차례로 다시 준다
          for (std::size_t j = i + 1; j < mine.size(); ++j) newer += mine[j]->second.origin == mine[i]->second.origin && detail::same_node(mine[j]->second, mine[i]->second) ? 1 : 0;
          if (newer >= depth) continue;
          impl->push(mine[i]->first, mine[i]->second, now);  // paused 상태라 큐에만 쌓인다 (lifespan 이 지난 것은 스스로 버린다)
        }
      }
      subscription_hook = state->subscription_hook;
    }
    impl->start();
    if (subscription_hook) {
      subscription_hook();
    }
    return Subscription<T>(std::move(impl));
  }

  // node: 내는 노드의 이름 (Node 가 넘긴다 — endpoints() 에 보인다). subscribe 의 node 는 구독하는 노드: 노드를 골라 보낸 것은 그 이름으로 받는다
  template <class T>
  void publish(const std::string& topic, T message, QoS qos = QOS_DEFAULT, std::string_view node = {}) {
    publish<T>(topic, std::make_shared<const T>(std::move(message)), qos, node);
  }

  template <class T>
  void publish(const std::string& topic, std::shared_ptr<const T> message, QoS qos = QOS_DEFAULT, std::string_view node = {}) {
    if (!message) {
      return;
    }
    std::shared_ptr<detail::Channel<T>> channel;
    std::shared_ptr<detail::PublishGate> gate;
    detail::NodeCell cell;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);  // 이름 조회만 (자주 쓰면 create_publisher)
      if (state_->stopping.load()) {
        return;
      }
      channel = get_or_create_channel_locked<T>(state_, topic);
      gate = state_->gate_locked(topic, node);
      cell = state_->node_locked(node);
    }
    detail::publish_gated<T>(state_, channel, topic, message, qos, cell, gate.get());
  }

  // to 의 어느 항목에든 맞는 App 에게만, 저마다 한 번 보낸다 (중계 너머도). latched 면 그 App 이 나중에 구독해도 받는다. App 만 고르면 이 App 안의 구독자는 그대로 받는다.
  //   노드까지 적으면 ("pak:arm") 그 App 안에서도 그 노드의 구독만 받는다. 이 App 의 노드도 이름으로 고른다. 노드 없이 만든 구독은 받지 않는다
  template <class T>
  void publish(const std::string& topic, T message, QoS qos, const net::AppFilter& to, std::string_view node = {}) {
    const net::detail::PublishTargetScope scope(to);
    publish<T>(topic, std::make_shared<const T>(std::move(message)), qos, node);
  }

  template <class T>
  Publisher<T> create_publisher(const std::string& topic, QoS qos = QOS_DEFAULT, std::shared_ptr<Strand> strand = nullptr, std::string_view node = {}) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping.load()) {
      throw i18n::Error("srf-engine.topic.the_topicregistry_has_shut_down");
    }
    auto channel = get_or_create_channel_locked<T>(state_, topic);
    auto cell = state_->node_locked(node);
    {
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      channel->note_publisher_locked(cell, qos);  // 아직 안 냈어도 발행자다 (ROS 2 와 같다)
    }
    auto watch = detail::DeadlineWatch::start(qos.deadline, state_->time, state_->timers, std::move(strand));
    auto gate = state_->gate_locked(topic, node);
    if (gate && watch) {
      std::lock_guard<std::mutex> gate_lock(gate->mutex);
      gate->watches.push_back(watch);
    }
    return Publisher<T>(state_, std::move(channel), topic, qos, std::move(watch), std::move(cell), std::move(gate));
  }

  // 모든 발행을 엿보는 훅을 단다 (PeerNetwork, bag 녹화 등). 발행한 스레드에서 동기로 불리므로
  // 훅은 짧아야 한다 (무거운 일은 자기 스레드로 넘긴다). 돌려준 id로 뗀다.
  std::uint64_t add_publish_hook(detail::PublishHook hook) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    auto hooks = std::make_shared<detail::PublishHooks>(*state_->hook_versions.back());
    const std::uint64_t id = state_->next_hook_id++;
    hooks->emplace_back(id, std::move(hook));
    install_hooks_locked(std::move(hooks));
    return id;
  }

  // 이 App 에 남아 있는 latched 값 (받은 것도, App 마다) 을 훅과 같은 꼴로 한 번씩 준다: 훅을 단 뒤에 부르면 앞서 나온 것도 빠지지 않는다 (사이에 나온 것은 두 번 올 수 있다).
  // give 안에서 발행하지 않는다 (그 토픽이 잠겨 있다)
  void each_kept(const detail::PublishHook& give) {
    std::vector<std::pair<std::string, std::shared_ptr<detail::ChannelBase>>> all;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      all.assign(state_->channels.begin(), state_->channels.end());
    }
    const double now = state_->time->monotonic();
    for (const auto& [topic, channel] : all)
      channel->each_kept([&](const std::shared_ptr<const void>& message, const QoS& qos, const detail::Delivery& delivery) {
        if (now <= delivery.expires) give(topic, channel->type, message, qos, delivery);
      });
  }

  // 다른 App 의 구독 수를 묻는 길 (PeerNetwork). 빈 함수 = 뗀다
  void set_remote_subscriptions(std::function<std::size_t(const std::string&)> count) {
    auto next = std::make_shared<const std::function<std::size_t(const std::string&)>>(std::move(count));
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->remote_subscriptions = std::move(next);
  }

  // Publisher::get_subscription_count 와 같은 수를 이름으로 (아직 아무도 내지 않은 토픽도)
  [[nodiscard]] std::size_t subscription_count(const std::string& topic) const;

  void remove_publish_hook(std::uint64_t id) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    auto hooks = std::make_shared<detail::PublishHooks>(*state_->hook_versions.back());
    std::erase_if(*hooks, [id](const auto& item) { return item.first == id; });
    install_hooks_locked(std::move(hooks));
  }

  // App 이 끊겨 닿지 않게 되면 그 id 로 부른다 (네트워크 스레드에서 — 가볍게). 이 App 이 닫히기 시작하면 (tell_closing) 0 으로 한 번, 이미 닫히는 중이면 바로. 돌려준 것을 들고 있는 동안만
  [[nodiscard]] std::shared_ptr<const detail::OriginGone> on_origin_gone(detail::OriginGone callback) {
    auto listener = std::make_shared<const detail::OriginGone>(std::move(callback));
    bool closing = false;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      std::erase_if(state_->origin_gone, [](const auto& old) { return old.expired(); });
      state_->origin_gone.push_back(listener);
      closing = state_->closing;
    }
    if (closing) (*listener)(0);
    return listener;
  }
  // 이 App 이 닫히기 시작한다. Context::shutdown 이 콜백을 기다리기 전에 부른다: 결과를 기다리는 콜백이 풀려야 그 기다림이 끝난다
  void tell_closing();

  // 이 토픽의 구독이 모두 어느 App 의 것인지 적었나 (구독이 없으면 false) — clients 를 둔 App 이 목록에 없는 상대의 데이터를 받을지 볼 때
  [[nodiscard]] bool only_from_chosen_apps(const std::string& topic) const;
  // 끊긴 App (net::message_origin().id) 이 남긴 latched 기록을 모든 토픽에서 지운다 (PeerNetwork 가 부른다)
  std::vector<std::shared_ptr<detail::ChannelBase>> channels() {
    std::vector<std::shared_ptr<detail::ChannelBase>> out;
    std::lock_guard<std::mutex> lock(state_->mutex);
    for (const auto& [name, channel] : state_->channels) out.push_back(channel);
    return out;
  }
  void forget_origin(std::uint64_t origin) {
    for (const auto& channel : channels()) channel->forget_origin(origin);
  }
  void origin_back(std::uint64_t origin) {
    for (const auto& channel : channels()) channel->origin_back(origin);
  }
  // on_origin_gone 으로 건 것들을 부른다. forget_origin 과 따로: 그것은 PeerNetwork 의 잠금 안에서 하고, 사용자 코드는 밖에서 부른다
  void tell_origin_gone(std::uint64_t origin) {
    std::vector<std::shared_ptr<const detail::OriginGone>> listeners;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      for (const auto& listener : state_->origin_gone)
        if (auto live = listener.lock()) listeners.push_back(std::move(live));
    }
    for (const auto& listener : listeners) (*listener)(origin);
  }

  void set_subscription_hook(detail::SubscriptionHook hook) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->subscription_hook = std::move(hook);
  }

  // Context 가 만들 때 한 번: 나이 · lifespan 을 재는 시간과 deadline 을 보는 타이머
  void set_self(std::uint64_t id, std::string name) { state_->self_id = id, state_->self_name = std::move(name); }
  void set_time(std::shared_ptr<TimeSource> time, TimerManager& timers) {
    state_->time = std::move(time);
    state_->timers = &timers;
  }

  void shutdown();

  struct TopicInfo {
    std::string topic;
    std::string type;
    std::size_t subscribers = 0;
    std::uint64_t messages = 0;
    SubscriptionStats stats{};  // 이 App 의 구독들
  };
  [[nodiscard]] std::vector<TopicInfo> topic_info() const;
  // 이 App 의 발행자 · 구독 모두 (다른 App 의 것까지는 net::topic_detail)
  [[nodiscard]] std::vector<TopicEndpoint> endpoints() const;
  // 노드가 내는 토픽의 스위치 (Node::switch_topic 이 부른다). 이미 있으면 그대로 둔다
  void add_switch(const std::string& topic, const std::string& node, std::string parameter, bool on, bool clear);
  // 켜고 끈다. 바뀌었으면 true. 끌 때 속도 명령은 0, clear 인 latched 는 빈 것을 한 번 내고, 켤 때 latched 는 밀린 것을 바로 낸다
  bool set_publishing(const std::string& topic, const std::string& node, bool on);
  [[nodiscard]] bool publishing(const std::string& topic, std::string_view node) const;
  // 이 App 의 발행자가 있는데 모두 꺼져 있나 (안 오는 것이 고장이 아니다)
  [[nodiscard]] bool silenced(const std::string& topic) const;
  // 끝난 노드를 발행자에서 뺀다 (Node::shutdown)
  void forget_publisher(std::string_view node);
  // 노드의 이름칸 (구독에 단다) · 그 노드의 id 와 클래스가 정해졌다 (Node 가 부른다)
  [[nodiscard]] detail::NodeCell node_cell(std::string_view node);
  void set_node(std::string_view node, std::string node_class, std::uint64_t id);

 private:
  void install_hooks_locked(std::shared_ptr<const detail::PublishHooks> hooks) {
    state_->hook_versions.push_back(std::move(hooks));
    state_->publish_hooks.store(state_->hook_versions.back().get(), std::memory_order_release);
  }

  template <class T>
  static std::shared_ptr<detail::Channel<T>> get_or_create_channel_locked(
      const std::shared_ptr<detail::TopicState>& state, const std::string& topic) {
    auto it = state->channels.find(topic);
    if (it != state->channels.end()) {
      if (it->second->type != std::type_index(typeid(T))) {
        throw std::runtime_error("topic '" + topic + "' is " + it->second->type_name + ", got " +
                                 std::string(msgs::message_type_name<T>()));
      }
      return std::static_pointer_cast<detail::Channel<T>>(it->second);
    }
    auto channel = std::make_shared<detail::Channel<T>>();
    channel->type = std::type_index(typeid(T));
    channel->type_name = std::string(msgs::message_type_name<T>());
    state->channels.emplace(topic, channel);
    return channel;
  }

  Executor& executor_;
  std::shared_ptr<detail::TopicState> state_;
};

}  // namespace srf_engine
