#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

#include "srf_engine/qos.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/subscription_base.hpp"

namespace srf_engine::detail {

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

}  // namespace srf_engine::detail
