#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

#include "srf_engine/executor/executor.hpp"
#include "srf_engine/executor/strand.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/publish_target_scope.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/time_source.hpp"
#include "srf_engine/time/timer_manager.hpp"
#include "srf_engine/topic/channel.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/deadline_watch.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/keep_last.hpp"
#include "srf_engine/topic/publish.hpp"
#include "srf_engine/topic/publish_gate.hpp"
#include "srf_engine/topic/publisher.hpp"
#include "srf_engine/topic/subscription.hpp"
#include "srf_engine/topic/subscription_impl.hpp"
#include "srf_engine/topic/subscription_stats.hpp"
#include "srf_engine/topic/topic_endpoint.hpp"
#include "srf_engine/topic/topic_state.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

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
  //   고른 App 은 구독 광고에 실린다: 다른 App 은 보내지 않는다. 노드와 where 는 받는 쪽에서 거른다
  template <class T>
  Subscription<T> subscribe(const std::string& topic, std::function<void(const T&)> callback, QoS qos,
                            net::AppFilter from, std::function<bool(const T&)> where = {},
                            std::shared_ptr<Strand> strand = nullptr, std::string_view node = {}) {
    auto state = state_;
    std::function<bool(const T&, const detail::Delivery&)> filter;
    const auto asked = from;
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
      impl->ask_from(asked);
      if (const auto chosen = state->receive_from.find(node); chosen != state->receive_from.end()) impl->choose_from(chosen->second.of(topic));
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

  // 이 노드의 구독 (지금 것과 뒤에 만드는 것) 이 받을 App 을 바꾼다. 비면 모두. topics: 토픽마다 다르게 (net::no_app() = 받지 않는다). 부를 때마다 앞의 것을 갈아 끼운다
  //   맞지 않는 App 은 보내지 않는다. 새로 맞은 App 의 latched 는 남은 것을 준다. 이 App 안에서 낸 것은 늘 받는다. 구독할 때 적은 from 은 그대로 함께 거른다
  void receive_from(std::string_view node, net::AppFilter from, std::map<std::string, net::AppFilter> topics = {});
  // 구독이 있는 토픽 → 다른 App 들에게 알릴, 받을 App (구독들을 합친 것)
  [[nodiscard]] std::map<std::string, net::AppFilter> wanted() const;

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
  void add_switch(const std::string& topic, const std::string& node, std::string parameter, bool on, bool clear, bool always = false);
  // 켜고 끈다. 바뀌었으면 true. 끌 때 속도 명령은 0, clear 인 latched 는 빈 것을 한 번 내고, 켤 때 latched 는 밀린 것을 바로 낸다
  bool set_publishing(const std::string& topic, const std::string& node, bool on);
  [[nodiscard]] bool publishing(const std::string& topic, std::string_view node) const;
  // 노드가 active 가 아니면 그 노드의 토픽은 (always 말고) 나가지 않는다 (LifecycleNode 가 부른다). 끌 때 속도 명령은 0 을 한 번, 켤 때 latched 는 밀린 것을 낸다. 파라미터는 그대로다
  void set_node_active(const std::string& node, bool active);
  void set_node_leaving(const std::string& node);               // 곧 active 를 떠난다: 아직 내지만 node_active 는 false. 다음 set_node_active 까지
  [[nodiscard]] bool node_active(std::string_view node) const;  // LifecycleNode 가 아니면 true
  // 이 App 의 발행자가 있는데 모두 꺼져 있나 (안 오는 것이 고장이 아니다)
  [[nodiscard]] bool silenced(const std::string& topic) const;
  // 끝난 노드를 발행자에서 뺀다 (Node::shutdown)
  void forget_publisher(std::string_view node);
  // 노드의 이름칸 (구독에 단다) · 그 노드의 id 와 클래스가 정해졌다 (Node 가 부른다)
  [[nodiscard]] detail::NodeCell node_cell(std::string_view node);
  void set_node(std::string_view node, std::string node_class, std::uint64_t id);

 private:
  bool turn_gate(const std::string& topic, const std::string& node, std::atomic<bool> detail::PublishGate::*which, bool value);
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
