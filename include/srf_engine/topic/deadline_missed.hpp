#pragma once

#include <cstdint>
#include <functional>

namespace srf_engine {

// deadline 을 어겼다 (rclcpp::QOSDeadlineRequestedInfo · QOSDeadlineOfferedInfo 와 같다)
struct DeadlineMissed {
  std::uint64_t total_count = 0;         // 지금까지
  std::uint64_t total_count_change = 0;  // 지난번 알린 뒤로
};

using DeadlineCallback = std::function<void(const DeadlineMissed&)>;

}  // namespace srf_engine
