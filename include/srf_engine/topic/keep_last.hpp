#pragma once

#include <cstddef>
#include <string>

#include "srf_engine/qos.hpp"
#include "srf_engine/topic/delivery.hpp"

namespace srf_engine::detail {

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

}  // namespace srf_engine::detail
