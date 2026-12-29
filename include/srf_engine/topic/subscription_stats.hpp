#pragma once

#include <cstdint>
#include <string>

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

}  // namespace srf_engine
