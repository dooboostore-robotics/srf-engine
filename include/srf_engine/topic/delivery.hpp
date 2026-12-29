#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine::detail {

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

}  // namespace srf_engine::detail
