#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/delivery.hpp"

namespace srf_engine::detail {

template <class T>
struct Channel final : ChannelBase {
  std::deque<std::pair<std::shared_ptr<const T>, Delivery>> history;  // latched 기록
  void each_kept(const std::function<void(const std::shared_ptr<const void>&, const QoS&, const Delivery&)>& give) override {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& [message, delivery] : history) give(message, kept_qos, delivery);
  }

 protected:
  void forget_history_locked(std::uint64_t origin) override {
    std::erase_if(history, [origin](const auto& entry) { return entry.second.origin == origin; });
  }
};

}  // namespace srf_engine::detail
