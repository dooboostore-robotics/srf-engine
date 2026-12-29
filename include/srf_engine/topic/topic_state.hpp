#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/system_time_source.hpp"
#include "srf_engine/time/time_source.hpp"
#include "srf_engine/time/timer_manager.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/publish_gate.hpp"

namespace srf_engine::detail {

using PublishHook = std::function<void(const std::string&, std::type_index,
                                      const std::shared_ptr<const void>&, QoS, const Delivery&)>;
using SubscriptionHook = std::function<void()>;

// 발행을 엿보는 훅 목록 (탭). 발행할 때마다 스냅샷 포인터만 복사한다 (등록/해제 때만 목록을 새로 만든다).
using PublishHooks = std::vector<std::pair<std::uint64_t, PublishHook>>;
using OriginGone = std::function<void(std::uint64_t)>;  // 끊긴 App 의 id. 0 = 이 App 이 닫혔다 (모두 끊긴 것)

// 노드 하나가 받을 App (TopicRegistry::receive_from). topics: 토픽마다 다르게 받을 것
struct ReceiveFrom {
  net::AppFilter from;
  std::map<std::string, net::AppFilter> topics;
  [[nodiscard]] const net::AppFilter& of(const std::string& topic) const {
    const auto found = topics.find(topic);
    return found == topics.end() ? from : found->second;
  }
};

struct TopicState {
  // mutex: 채널 표(이름 → 채널), 훅 목록 교체, subscription_hook. 발행 경로에서는 잡지 않는다 (Publisher).
  mutable std::mutex mutex;
  std::unordered_map<std::string, std::shared_ptr<ChannelBase>> channels;
  std::unordered_map<std::string, std::vector<std::pair<std::string, std::shared_ptr<PublishGate>>>> gates;  // 토픽 → (노드, 스위치)
  std::set<std::string, std::less<>> inactive;  // active 가 아닌 LifecycleNode 들
  std::set<std::string, std::less<>> leaving;   // active 를 떠나는 중: 아직 내지만 새 goal 은 받지 않는다
  std::map<std::string, NodeCell, std::less<>> nodes;  // 노드 이름 → 이름칸 (노드가 사라져도 남는다: 이름은 Context 안에서 다시 쓰이지 않는다)
  std::map<std::string, ReceiveFrom, std::less<>> receive_from;  // 노드 이름 → 받을 App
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

}  // namespace srf_engine::detail
