#pragma once

#include <atomic>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/topic/deadline_watch.hpp"

namespace srf_engine::detail {

// 노드가 내는 토픽 하나의 스위치 (Node::switch_topic). 끄면 구독자 · 네트워크 · 녹화 어디에도 나가지 않는다.
struct PublishGate {
  std::string parameter;  // 켜고 끄는 파라미터 이름
  bool clear = false;     // latched 토픽을 끌 때 빈 것 (T{}) 을 한 번 낸다
  bool always = false;    // 노드가 inactive 여도 낸다 (rosout · diagnostics …)
  std::atomic<bool> enabled{true};  // 파라미터의 값
  std::atomic<bool> active{true};   // 노드의 상태 (LifecycleNode. 보통 노드는 늘 true)
  std::atomic<bool> on{true};       // enabled && active — 발행은 이것만 본다

  std::mutex mutex;  // 아래 모두
  std::deque<std::shared_ptr<const void>> kept;  // latched: 노드가 마지막에 낸 depth 개 (꺼진 동안의 것도)
  std::size_t unsent = 0;                        // 켤 때 낼 것: kept 의 뒤에서 몇 개 (꺼진 동안 온 것. 끌 때 빈 것을 냈으면 전부)
  bool moving = false;                           // 속도 명령: 마지막에 낸 것이 0 이 아니다 → 끌 때 0 을 한 번
  net::AppFilter to;                             // 그 명령을 보낸 대상
  std::set<std::string> statuses;                // 진단: 낸 status 이름들 → 끌 때 꺼 두었다고 알린다
  std::function<void(const std::shared_ptr<const void>&)> send;  // 문을 거치지 않고 낸다 (nullptr = T{})
  std::vector<std::weak_ptr<DeadlineWatch>> watches;
};

}  // namespace srf_engine::detail
