#pragma once

#include <algorithm>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <typeindex>
#include <typeinfo>
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/net/received.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/topic/channel.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/keep_last.hpp"
#include "srf_engine/topic/publish_gate.hpp"
#include "srf_engine/topic/topic_state.hpp"

namespace srf_engine::detail {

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

// 진단을 끄는 말
template <class Names>
msgs::DiagnosticArray diagnostics_off(double stamp, const Names& names) {
  msgs::DiagnosticArray off;
  off.header.stamp = stamp;
  for (const auto& name : names) off.status.push_back({0, name, DIAGNOSTIC_OFF, "", {}});
  return off;
}

inline bool moves(const msgs::Twist& v) { return v.linear.x != 0.0 || v.linear.y != 0.0 || v.linear.z != 0.0 || v.angular.x != 0.0 || v.angular.y != 0.0 || v.angular.z != 0.0; }

// 스위치를 지나 낸다. 꺼져 있으면 latched 만 기억해 두고 (켤 때 낸다) 돌아간다
template <class T>
void publish_gated(const std::shared_ptr<TopicState>& state, const std::shared_ptr<Channel<T>>& channel, const std::string& topic,
                   const std::shared_ptr<const T>& message, QoS qos, const NodeCell& node, PublishGate* gate) {
  constexpr bool velocity = std::is_same_v<T, msgs::Twist>, diagnostics = std::is_same_v<T, msgs::DiagnosticArray>;
  if (gate != nullptr) {
    bool on = gate->on.load(std::memory_order_acquire);
    if (velocity || diagnostics || qos.latched()) {
      std::lock_guard<std::mutex> lock(gate->mutex);
      on = gate->on.load();  // 그 사이 열렸으면 이것도 나간다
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
      if (gate->enabled) return;  // 노드가 inactive 일 뿐이다 (turn_gate 와 같다): 진단을 끈 것이 아니다
      std::vector<std::string> names;
      for (const auto& status : message->status) names.push_back(status.name);
      last = diagnostics_off(message->header.stamp, names);
    }
    publish_to<T>(*state, *channel, topic, std::make_shared<const T>(std::move(last)), qos, node);
  }
}

}  // namespace srf_engine::detail
