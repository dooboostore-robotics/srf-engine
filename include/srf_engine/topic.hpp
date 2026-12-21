#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/net/origin.hpp"
#include "srf_engine/executor.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine {

namespace detail {

// 막 뒤에 넣은 (메시지, 보낸 App) 의 App 몫을 마지막 depth 개로 줄인다. 버린 수를 돌려준다.
//   App (origin) 마다 센다: 한데 세면 같은 토픽을 내는 다른 App (중계로 온 로봇) 의 값이 앞 App 의 값을 밀어낸다.
//   크기는 살아 있는 App 수 × depth — 끊긴 App 의 몫은 PeerNetwork 가 TopicRegistry::forget_origin 으로 지운다
template <class Queue>
std::size_t keep_last_per_origin(Queue& queue, std::uint64_t origin, std::size_t depth) {
  std::size_t dropped = 0;
  std::size_t same = 0;
  for (auto it = queue.rbegin(); it != queue.rend(); ++it) {
    if (it->second == origin && ++same > depth) {
      queue.erase(std::next(it).base());
      ++dropped;
      break;
    }
  }
  return dropped;
}

struct TopicState;
struct ChannelBase;

// 구독 하나. 큐와 콜백은 이 객체가 들고, 스레드/스케줄은 Executor가 맡는다.
// 같은 구독의 메시지는 drain 작업 하나로만 처리되어 순서가 유지된다 (구독마다 스레드를 만들지 않는다).
class SubscriptionBase : public std::enable_shared_from_this<SubscriptionBase> {
 public:
  SubscriptionBase(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                   std::weak_ptr<TopicState> state, std::weak_ptr<ChannelBase> channel);
  virtual ~SubscriptionBase() = default;
  SubscriptionBase(const SubscriptionBase&) = delete;
  SubscriptionBase& operator=(const SubscriptionBase&) = delete;

  [[nodiscard]] const std::string& topic() const { return topic_; }
  [[nodiscard]] std::uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  [[nodiscard]] std::uint64_t delivered() const { return delivered_.load(std::memory_order_relaxed); }
  [[nodiscard]] bool closed() const { return closed_.load(std::memory_order_acquire); }

  virtual void push(const std::shared_ptr<const void>& message) = 0;
  virtual void drain() = 0;  // Executor가 부르는 큐 비우기 (같은 구독 안에서 순서 보장)
  virtual void forget_origin(std::uint64_t origin) = 0;  // 끊긴 App 이 보낸, 아직 안 부른 메시지를 버린다

  void start();
  void cancel();
  void close();

 protected:
  virtual void clear_queue_locked() = 0;

  void schedule();
  void post_drain();  // strand가 있으면 그 줄로, 없으면 Executor로 drain을 올린다

  const std::string topic_;
  const QoS qos_;
  Executor& executor_;
  std::shared_ptr<Strand> strand_;  // Node의 직렬 줄 (없으면 구독 단위로만 직렬)
  std::weak_ptr<TopicState> state_;
  std::weak_ptr<ChannelBase> channel_;  // cancel()이 이 채널의 구독 목록에서만 자신을 뺀다
  mutable std::mutex mutex_;
  bool scheduled_ = false;
  bool paused_ = true;
  std::atomic<bool> closed_{false};
  std::atomic<std::uint64_t> dropped_{0};
  std::atomic<std::uint64_t> delivered_{0};
};

template <class T>
class SubscriptionImpl final : public SubscriptionBase {
 public:
  SubscriptionImpl(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                   std::weak_ptr<TopicState> state, std::weak_ptr<ChannelBase> channel,
                   std::function<void(const T&)> callback, std::function<bool(const T&, std::uint64_t)> filter = {})
      : SubscriptionBase(std::move(topic), qos, executor, std::move(strand), std::move(state), std::move(channel)),
        callback_(std::move(callback)), filter_(std::move(filter)) {}

  void push(const std::shared_ptr<const void>& message) override {
    auto typed = std::shared_ptr<const T>(message, static_cast<const T*>(message.get()));
    if (filter_ && !filter_(*typed, net::detail::receiving_origin())) {
      return;  // 큐에 넣기 전에 거른다: 걸러질 메시지가 KEEP_LAST 자리를 밀어내지 않게
    }
    bool post = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_.load(std::memory_order_relaxed)) {
        return;
      }
      queue_.emplace_back(typed, net::detail::receiving_origin());  // 피어에서 온 것이면 처음 발행한 App
      if (qos_.depth.has_value()) {
        dropped_.fetch_add(keep_last_per_origin(queue_, queue_.back().second, *qos_.depth), std::memory_order_relaxed);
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
      std::uint64_t origin = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_.load(std::memory_order_relaxed) || queue_.empty()) {
          scheduled_ = false;
          return;
        }
        message = std::move(queue_.front().first);
        origin = queue_.front().second;
        queue_.pop_front();
      }
      try {
        const net::detail::OriginScope scope(origin);  // net::message_origin()
        callback_(*message);
      } catch (const std::exception& error) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: %s\n", topic_.c_str(), error.what());
      } catch (...) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: unknown exception\n", topic_.c_str());
      }
      delivered_.fetch_add(1, std::memory_order_relaxed);
    }
  }

 protected:
  void clear_queue_locked() override { queue_.clear(); }

 public:
  void forget_origin(std::uint64_t origin) override {
    std::lock_guard<std::mutex> lock(mutex_);
    std::erase_if(queue_, [origin](const auto& entry) { return entry.second == origin; });
  }

 private:
  std::function<void(const T&)> callback_;
  std::function<bool(const T&, std::uint64_t)> filter_;  // 메시지, 보낸 App id → 받을지 (발행하는 스레드에서 돈다)
  std::deque<std::pair<std::shared_ptr<const T>, std::uint64_t>> queue_;  // 메시지, 보낸 App id (0 = 이 App)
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
  virtual ~ChannelBase() = default;
  // 끊긴 App 의 latched 기록과 구독 큐에 남은 그 App 의 메시지를 지운다
  void forget_origin(std::uint64_t origin) {
    std::shared_ptr<const SubscriberList> list;
    {
      std::lock_guard<std::mutex> lock(mutex);
      forget_history_locked(origin);
      list = subscribers;
    }
    for (const auto& subscriber : *list) subscriber->forget_origin(origin);
  }

 protected:
  virtual void forget_history_locked(std::uint64_t origin) = 0;
};

template <class T>
struct Channel final : ChannelBase {
  std::deque<std::pair<std::shared_ptr<const T>, std::uint64_t>> history;  // latched 기록, 보낸 App id (늦은 구독도 App 으로 거른다)

 protected:
  void forget_history_locked(std::uint64_t origin) override {
    std::erase_if(history, [origin](const auto& entry) { return entry.second == origin; });
  }
};

using PublishHook = std::function<void(const std::string&, std::type_index,
                                      const std::shared_ptr<const void>&, QoS)>;
using SubscriptionHook = std::function<void()>;
// 발행을 엿보는 훅 목록 (탭). 발행할 때마다 스냅샷 포인터만 복사한다 (등록/해제 때만 목록을 새로 만든다).
using PublishHooks = std::vector<std::pair<std::uint64_t, PublishHook>>;

struct TopicState {
  // mutex: 채널 표(이름 → 채널), 훅 목록 교체, subscription_hook. 발행 경로에서는 잡지 않는다 (Publisher).
  mutable std::mutex mutex;
  std::unordered_map<std::string, std::shared_ptr<ChannelBase>> channels;
  // 발행 훅: 불변 목록을 원자 포인터로 바꿔 끼운다 (발행은 락 없이 읽는다). 예전 목록은 여기서 살려 둔다
  // (등록은 프로세스당 몇 번이라 쌓여도 작다).
  std::vector<std::shared_ptr<const PublishHooks>> hook_versions{std::make_shared<const PublishHooks>()};
  std::atomic<const PublishHooks*> publish_hooks{hook_versions.front().get()};
  std::uint64_t next_hook_id = 1;
  SubscriptionHook subscription_hook;
  std::atomic<bool> stopping{false};
};

// 발행 본체. 채널은 이미 찾아 둔 상태다 (Publisher는 이름 조회 없이 바로 온다). 잡는 락은 이 채널의 것뿐이다.
template <class T>
void publish_to(TopicState& state, Channel<T>& channel, const std::string& topic, const std::shared_ptr<const T>& message,
                QoS qos) {
  if (state.stopping.load(std::memory_order_acquire)) {
    return;
  }
  std::shared_ptr<const SubscriberList> subscribers;
  {
    std::lock_guard<std::mutex> lock(channel.mutex);
    channel.messages.fetch_add(1, std::memory_order_relaxed);
    if (qos.latched()) {
      channel.history.emplace_back(message, net::detail::receiving_origin());
      keep_last_per_origin(channel.history, channel.history.back().second, qos.depth.value_or(1));
    }
    subscribers = channel.subscribers;
  }
  const PublishHooks* hooks = state.publish_hooks.load(std::memory_order_acquire);
  for (const auto& subscriber : *subscribers) {
    subscriber->push(message);
  }
  if (!hooks->empty()) {
    const std::shared_ptr<const void> erased(message);
    for (const auto& [id, hook] : *hooks) {
      (void)id;
      hook(topic, std::type_index(typeid(T)), erased, qos);
    }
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
            QoS qos)
      : state_(std::move(state)), channel_(std::move(channel)), topic_(std::move(topic)), qos_(qos) {}

  void publish(T message) const { publish(std::make_shared<const T>(std::move(message))); }

  void publish(std::shared_ptr<const T> message) const {
    if (!message || !state_) {
      return;
    }
    detail::publish_to<T>(*state_, *channel_, topic_, message, qos_);
  }

  [[nodiscard]] bool valid() const { return state_ != nullptr; }
  [[nodiscard]] const std::string& topic() const { return topic_; }
  [[nodiscard]] QoS qos() const { return qos_; }

 private:
  std::shared_ptr<detail::TopicState> state_;
  std::shared_ptr<detail::Channel<T>> channel_;
  std::string topic_;
  QoS qos_{};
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
  // 보낸 App 으로 (from: net::app_named · net::app_id) + 내용으로 (where, 없어도 된다)
  //   shortcut: 받는 쪽에서만 거른다 — 다른 App 의 것도 Wi-Fi 는 탄다. 대역폭이 문제면 구독 광고에 실어 보내는 쪽에서 거른다
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            net::AppFilter from, std::function<bool(const T&)> where = {},
                            std::shared_ptr<Strand> strand = nullptr) {
    std::function<bool(const T&, std::uint64_t)> filter;
    if (!from.any() || where) {
      filter = [from = std::move(from), where = std::move(where)](const T& message, std::uint64_t origin) {
        return from.matches(origin) && (!where || where(message));
      };
    }
    auto state = state_;
    std::shared_ptr<detail::SubscriptionImpl<T>> impl;
    detail::SubscriptionHook subscription_hook;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->stopping.load()) {
        throw std::runtime_error("TopicRegistry가 종료됐다");
      }
      auto channel = get_or_create_channel_locked<T>(state, topic);
      impl = std::make_shared<detail::SubscriptionImpl<T>>(topic, qos, executor_, std::move(strand), state, channel,
                                                           std::move(callback), std::move(filter));
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      {
        auto subscribers = std::make_shared<detail::SubscriberList>(*channel->subscribers);
        subscribers->push_back(impl);
        channel->subscribers = std::move(subscribers);
      }
      if (qos.latched()) {
        std::uint64_t& origin = net::detail::receiving_origin();
        const std::uint64_t saved = origin;
        const std::size_t depth = qos.depth.value_or(1);
        const auto& history = channel->history;
        for (std::size_t i = 0; i < history.size(); ++i) {
          std::size_t newer = 0;  // App 마다 마지막 depth 개만 다시 준다
          for (std::size_t j = i + 1; j < history.size(); ++j) newer += history[j].second == history[i].second ? 1 : 0;
          if (newer >= depth) continue;
          origin = history[i].second;
          impl->push(history[i].first);  // paused 상태라 큐에만 쌓인다
        }
        origin = saved;
      }
      subscription_hook = state->subscription_hook;
    }
    impl->start();
    if (subscription_hook) {
      subscription_hook();
    }
    return Subscription<T>(std::move(impl));
  }

  template <class T>
  void publish(const std::string& topic, T message, QoS qos = QOS_DEFAULT) {
    publish<T>(topic, std::make_shared<const T>(std::move(message)), qos);
  }

  template <class T>
  void publish(const std::string& topic, std::shared_ptr<const T> message, QoS qos = QOS_DEFAULT) {
    if (!message) {
      return;
    }
    std::shared_ptr<detail::Channel<T>> channel;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);  // 이름 조회만 (자주 쓰면 create_publisher)
      if (state_->stopping.load()) {
        return;
      }
      channel = get_or_create_channel_locked<T>(state_, topic);
    }
    detail::publish_to<T>(*state_, *channel, topic, message, qos);
  }

  // 연결된 App 중 to (net::app_named · net::app_id) 에 맞는 peer 에게만 보낸다. 이 App 안의 구독자는 그대로 받는다.
  //   shortcut: 직접 연결된 peer 만 맞춘다 (중계로 닿는 App 은 못 고른다) · latched 로 쌓아 두지 않는다 — 나중에 붙는 peer 에게 다시 보내지 않는다
  template <class T>
  void publish(const std::string& topic, T message, QoS qos, const net::AppFilter& to) {
    const net::detail::PublishTargetScope scope(to);
    publish<T>(topic, std::make_shared<const T>(std::move(message)), qos);
  }

  template <class T>
  Publisher<T> create_publisher(const std::string& topic, QoS qos = QOS_DEFAULT) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping.load()) {
      throw std::runtime_error("TopicRegistry가 종료됐다");
    }
    return Publisher<T>(state_, get_or_create_channel_locked<T>(state_, topic), topic, qos);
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

  void remove_publish_hook(std::uint64_t id) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    auto hooks = std::make_shared<detail::PublishHooks>(*state_->hook_versions.back());
    std::erase_if(*hooks, [id](const auto& item) { return item.first == id; });
    install_hooks_locked(std::move(hooks));
  }

  // 끊긴 App (net::message_origin().id) 이 남긴 latched 기록 · 구독 큐의 메시지를 모든 토픽에서 지운다 (PeerNetwork 가 부른다)
  void forget_origin(std::uint64_t origin) {
    std::vector<std::shared_ptr<detail::ChannelBase>> channels;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      for (const auto& [name, channel] : state_->channels) channels.push_back(channel);
    }
    for (const auto& channel : channels) channel->forget_origin(origin);
  }

  void set_subscription_hook(detail::SubscriptionHook hook) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->subscription_hook = std::move(hook);
  }

  void shutdown();

  struct TopicInfo {
    std::string topic;
    std::string type;
    std::size_t subscribers = 0;
    std::uint64_t messages = 0;
  };
  [[nodiscard]] std::vector<TopicInfo> topic_info() const;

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
