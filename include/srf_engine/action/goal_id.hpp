#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include "srf_engine/util/hash.hpp"

namespace srf_engine {

// 프로세스마다 무작위 접두어 + 순번: 여러 프로세스(viz·CLI·다른 로봇)가 같은 서버에 goal 을 보내도 id 가 겹치지 않는다.
inline std::string make_goal_id() {
  static const std::string prefix = "goal_" + hash::random_hex(3) + "_";
  static std::atomic<std::uint64_t> counter{1};
  return prefix + std::to_string(counter.fetch_add(1));
}

}  // namespace srf_engine
