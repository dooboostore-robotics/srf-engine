#include "srf_engine/topic/topic_registry.hpp"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "srf_engine/executor/executor.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/publish_target_scope.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/publish_gate.hpp"
#include "srf_engine/topic/subscription_base.hpp"
#include "srf_engine/topic/subscription_stats.hpp"
#include "srf_engine/topic/topic_endpoint.hpp"
#include "srf_engine/topic/topic_state.hpp"

namespace srf_engine {

TopicRegistry::TopicRegistry(Executor& executor) : executor_(executor), state_(std::make_shared<detail::TopicState>()) {}
TopicRegistry::~TopicRegistry() { shutdown(); }

std::size_t TopicRegistry::subscription_count(const std::string& topic) const {
  std::shared_ptr<detail::ChannelBase> channel;
  std::shared_ptr<const std::function<std::size_t(const std::string&)>> remote;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (const auto found = state_->channels.find(topic); found != state_->channels.end()) channel = found->second;
    remote = state_->remote_subscriptions;
  }
  std::size_t local = 0;
  if (channel) {
    std::lock_guard<std::mutex> lock(channel->mutex);
    local = channel->subscribers->size();
  }
  return local + (remote && *remote ? (*remote)(topic) : 0);
}

void TopicRegistry::tell_closing() {
  std::vector<std::shared_ptr<const detail::OriginGone>> listeners;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (std::exchange(state_->closing, true)) return;
    for (const auto& listener : state_->origin_gone)
      if (auto live = listener.lock()) listeners.push_back(std::move(live));
  }
  for (const auto& listener : listeners) (*listener)(0);  // 이 App 이 닫힌다: 누구에게서도 더 오지 않는다
}

void TopicRegistry::shutdown() {
  tell_closing();
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscribers;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping.exchange(true)) {
      return;
    }
    for (auto& [name, channel] : state_->channels) {
      (void)name;
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      for (const auto& subscriber : *channel->subscribers) {
        subscribers.push_back(subscriber);
      }
      channel->subscribers = std::make_shared<const detail::SubscriberList>();
    }
    state_->channels.clear();
  }
  for (auto& subscriber : subscribers) {
    subscriber->close();
  }
}

bool TopicRegistry::only_from_chosen_apps(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->channels.find(topic);
  if (found == state_->channels.end()) return false;
  std::lock_guard<std::mutex> channel_lock(found->second->mutex);
  const auto& subscribers = *found->second->subscribers;
  return !subscribers.empty() && std::all_of(subscribers.begin(), subscribers.end(), [](const auto& subscriber) { return subscriber->only_from.load(); });
}

void TopicRegistry::receive_from(std::string_view node, net::AppFilter from, std::map<std::string, net::AppFilter> topics) {
  std::vector<std::shared_ptr<detail::SubscriptionBase>> paused;
  detail::SubscriptionHook hook;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping.load()) return;
    const auto cell = state_->node_locked(node);
    if (!cell) return;
    const auto& chosen = state_->receive_from.insert_or_assign(std::string(node), detail::ReceiveFrom{std::move(from), std::move(topics)}).first->second;
    const double now = state_->time->monotonic();
    for (const auto& [topic, channel] : state_->channels) {
      std::vector<std::pair<std::shared_ptr<detail::SubscriptionBase>, net::AppFilter>> changed;  // 구독, 앞서 받던 App
      {
        std::lock_guard<std::mutex> channel_lock(channel->mutex);
        for (const auto& subscriber : *channel->subscribers) {
          if (subscriber->node() != cell || subscriber->from_every_app.load()) continue;
          auto before = subscriber->chosen_from();
          const auto& next = chosen.of(topic);
          if (before.any() == next.any() && net::to_string(before) == net::to_string(next)) continue;
          subscriber->choose_from(next);
          if (subscriber->qos().latched()) changed.emplace_back(subscriber, std::move(before));
        }
      }
      if (changed.empty()) continue;
      for (const auto& [subscriber, before] : changed) subscriber->pause(), paused.push_back(subscriber);  // 콜백이 잠금 안에서 돌지 않게 (스레드 없는 Executor)
      channel->each_kept([&, &changed = changed](const std::shared_ptr<const void>& message, const QoS&, const detail::Delivery& delivery) {
        for (const auto& [subscriber, before] : changed)
          if (delivery.origin != 0 && !before.matches(delivery.origin)) subscriber->push(message, delivery, now);
      });
    }
    hook = state_->subscription_hook;
  }
  for (const auto& subscriber : paused) subscriber->start();
  if (hook) hook();
}

std::map<std::string, net::AppFilter> TopicRegistry::wanted() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::map<std::string, net::AppFilter> out;
  for (const auto& [topic, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    for (const auto& subscriber : *channel->subscribers) {
      const auto from = subscriber->wanted_from();
      const auto [found, fresh] = out.try_emplace(topic, from);
      if (!fresh) found->second = found->second.either(from);
    }
  }
  return out;
}

std::vector<TopicEndpoint> TopicRegistry::endpoints() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<TopicEndpoint> result;
  const auto named = [](const detail::NodeCell& cell) {
    const auto* node = detail::node_of(cell);
    return node ? *node : net::detail::NodeName{};
  };
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    for (const auto& [cell, qos] : channel->publishers) {
      const auto [node, node_class, id] = named(cell);
      TopicEndpoint endpoint{name, channel->type_name, node, node_class, true, qos};
      endpoint.node_id = id;
      if (const auto gate = state_->gate_locked(name, node)) endpoint.parameter = gate->parameter, endpoint.on = gate->enabled.load();
      result.push_back(std::move(endpoint));
    }
    for (const auto& subscriber : *channel->subscribers) {
      const auto [node, node_class, id] = named(subscriber->node());
      result.push_back({name, channel->type_name, node, node_class, false, subscriber->qos(), subscriber->stats()});
      result.back().node_id = id;
    }
  }
  return result;
}

void TopicRegistry::add_switch(const std::string& topic, const std::string& node, std::string parameter, bool on, bool clear, bool always) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (state_->gate_locked(topic, node)) return;
  auto gate = std::make_shared<detail::PublishGate>();
  gate->parameter = std::move(parameter);
  gate->clear = clear;
  gate->always = always;
  gate->enabled = on;
  gate->active = always || state_->inactive.count(node) == 0;
  gate->on = gate->enabled && gate->active;
  state_->gates[topic].emplace_back(node, std::move(gate));
}

bool TopicRegistry::set_publishing(const std::string& topic, const std::string& node, bool on) {
  return turn_gate(topic, node, &detail::PublishGate::enabled, on);
}

void TopicRegistry::set_node_active(const std::string& node, bool active) {
  std::vector<std::string> topics;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->leaving.erase(node);
    if (active) state_->inactive.erase(node);
    else state_->inactive.insert(node);
    for (const auto& [topic, gates] : state_->gates)
      for (const auto& [name, gate] : gates) if (name == node && !gate->always) topics.push_back(topic);
  }
  for (const auto& topic : topics) turn_gate(topic, node, &detail::PublishGate::active, active);
}

void TopicRegistry::set_node_leaving(const std::string& node) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->leaving.insert(node);
}

bool TopicRegistry::node_active(std::string_view node) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->inactive.count(node) == 0 && state_->leaving.count(node) == 0;
}

bool TopicRegistry::turn_gate(const std::string& topic, const std::string& node, std::atomic<bool> detail::PublishGate::*which, bool value) {
  const bool by_parameter = which == &detail::PublishGate::enabled;
  std::shared_ptr<detail::PublishGate> gate;
  bool alone = true;  // 이 토픽을 내는 (켜진) 다른 노드가 없다
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    gate = state_->gate_locked(topic, node);
    if (!gate) return false;
    if (const auto channel = state_->channels.find(topic); channel != state_->channels.end()) {
      std::lock_guard<std::mutex> channel_lock(channel->second->mutex);
      for (const auto& [cell, qos] : channel->second->publishers) {
        const auto* named = detail::node_of(cell);
        const std::string other = named ? named->node : std::string();
        const auto theirs = state_->gate_locked(topic, other);
        if (other != node && (!theirs || theirs->on.load())) alone = false;
      }
    }
  }
  std::vector<std::shared_ptr<const void>> messages;
  std::function<void(const std::shared_ptr<const void>&)> send;
  net::AppFilter to;
  {
    std::lock_guard<std::mutex> lock(gate->mutex);
    if (((*gate).*which).exchange(value) == value) return false;
    const bool on = gate->enabled && gate->active;
    const bool empties = by_parameter && !value && gate->clear && !gate->kept.empty() && alone;  // 받은 쪽에 남은 것을 지운다. 노드가 inactive 여도
    if (gate->on.exchange(on) == on && !empties) return true;  // 다른 쪽이 이미 막고 있다. 문을 먼저 닫는다: 아래의 0 뒤에 다른 스레드의 속도가 나가지 않게
    send = gate->send;
    if (on) {
      messages.assign(gate->kept.end() - static_cast<std::ptrdiff_t>(gate->unsent), gate->kept.end());
      gate->unsent = 0;
    } else {
      for (const auto& weak : gate->watches) if (const auto watch = weak.lock()) watch->rest();
      if (by_parameter && !gate->statuses.empty()) {
        messages.push_back(std::make_shared<const msgs::DiagnosticArray>(detail::diagnostics_off(state_->time->now(), gate->statuses)));
        gate->statuses.clear();
      } else if (gate->moving) {
        messages.push_back(nullptr);
        to = gate->to;
        gate->moving = false;
      } else if (empties) {  // 다른 노드도 내고 있으면 그 값을 덮지 않는다
        messages.push_back(nullptr);
        gate->unsent = gate->kept.size();
      }
    }
  }
  const net::detail::PublishTargetScope scope(to);  // 이 스레드에 걸린 대상 (viz 가 보는 로봇) 이 아니라 원래 보내던 곳으로
  for (const auto& message : messages) if (send) send(message);
  return true;
}

bool TopicRegistry::publishing(const std::string& topic, std::string_view node) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto gate = state_->gate_locked(topic, node);
  return !gate || gate->on.load();
}

bool TopicRegistry::silenced(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto channel = state_->channels.find(topic);
  if (channel == state_->channels.end()) return false;
  std::lock_guard<std::mutex> channel_lock(channel->second->mutex);
  const auto& publishers = channel->second->publishers;
  return !publishers.empty() && std::all_of(publishers.begin(), publishers.end(), [&](const auto& entry) {
    const auto* node = detail::node_of(entry.first);
    const auto gate = node ? state_->gate_locked(topic, node->node) : nullptr;
    return gate && !gate->on.load();
  });
}

void TopicRegistry::forget_publisher(std::string_view node) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->nodes.find(node);
  if (found == state_->nodes.end()) return;
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    std::erase_if(channel->publishers, [&](const auto& entry) { return entry.first == found->second; });
  }
}

detail::NodeCell TopicRegistry::node_cell(std::string_view node) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->node_locked(node);
}

void TopicRegistry::set_node(std::string_view node, std::string node_class, std::uint64_t id) {
  if (const auto cell = node_cell(node)) cell->store(net::detail::node_name(std::string(node), std::move(node_class), id), std::memory_order_release);
}

std::vector<TopicRegistry::TopicInfo> TopicRegistry::topic_info() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<TopicInfo> result;
  result.reserve(state_->channels.size());
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    TopicInfo info{name, channel->type_name, channel->subscribers->size(), channel->messages.load(std::memory_order_relaxed)};
    for (const auto& subscriber : *channel->subscribers) {
      const SubscriptionStats one = subscriber->stats();
      info.stats.received += one.received;
      info.stats.dropped += one.dropped;
      info.stats.expired += one.expired;
      info.stats.deadline_missed += one.deadline_missed;
      info.stats.incompatible += one.incompatible;
      info.stats.late = info.stats.late || one.late;
      info.stats.age_unknown = info.stats.age_unknown || one.age_unknown;
      if (one.deadline > 0.0 && (info.stats.deadline == 0.0 || one.deadline < info.stats.deadline)) info.stats.deadline = one.deadline;
      if (one.age >= 0.0 && (info.stats.age < 0.0 || one.age < info.stats.age)) info.stats.age = one.age;
    }
    result.push_back(std::move(info));
  }
  std::sort(result.begin(), result.end(), [](const TopicInfo& a, const TopicInfo& b) { return a.topic < b.topic; });
  return result;
}

}  // namespace srf_engine
