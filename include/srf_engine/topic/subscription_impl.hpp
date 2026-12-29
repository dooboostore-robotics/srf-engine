#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>

#include "srf_engine/executor/executor.hpp"
#include "srf_engine/executor/strand.hpp"
#include "srf_engine/net/origin_scope.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/keep_last.hpp"
#include "srf_engine/topic/subscription_base.hpp"
#include "srf_engine/topic/topic_state.hpp"

namespace srf_engine::detail {

template <class T>
class SubscriptionImpl final : public SubscriptionBase {
 public:
  SubscriptionImpl(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                   const std::shared_ptr<TopicState>& state, std::weak_ptr<ChannelBase> channel,
                   std::function<void(const T&)> callback, std::function<bool(const T&, const Delivery&)> filter = {})
      : SubscriptionBase(std::move(topic), qos, executor, std::move(strand), state, std::move(channel)),
        callback_(std::move(callback)), filter_(std::move(filter)) {}

  void push(const std::shared_ptr<const void>& message, const Delivery& delivery, double now) override {
    if (!addressed(delivery) || !from_chosen_app(delivery)) return;
    auto typed = std::shared_ptr<const T>(message, static_cast<const T*>(message.get()));
    if (filter_ && !filter_(*typed, delivery)) {
      return;  // 큐에 넣기 전에 거른다: 걸러질 메시지가 KEEP_LAST 자리를 밀어내지 않게
    }
    if (!accept(delivery, now)) {
      return;
    }
    bool post = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_.load(std::memory_order_relaxed)) {
        return;
      }
      queue_.emplace_back(typed, delivery);
      if (qos_.depth.has_value()) {
        dropped_.fetch_add(keep_last(queue_, queue_.back().second, *qos_.depth, counts_by_node(qos_)), std::memory_order_relaxed);
      }
      if (paused_ == 0 && !scheduled_) {
        scheduled_ = true;
        post = true;
      }
    }
    if (post) {
      post_drain();
    }
  }

  void drain() override {
    for (;;) {
      std::shared_ptr<const T> message;
      Delivery delivery;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_.load(std::memory_order_relaxed) || queue_.empty()) {
          scheduled_ = false;
          return;
        }
        message = std::move(queue_.front().first);
        delivery = queue_.front().second;
        queue_.pop_front();
      }
      if (!deliver(delivery)) {
        continue;
      }
      try {
        const net::detail::OriginScope scope(delivery.origin, delivery.node);  // net::message_origin()
        callback_(*message);
      } catch (const std::exception& error) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: %s\n", topic_.c_str(), error.what());
      } catch (...) {
        std::fprintf(stderr, "[srf] subscriber of '%s' failed: unknown exception\n", topic_.c_str());
      }
      delivered_.fetch_add(1, std::memory_order_relaxed);
      if (yield()) {
        return;  // scheduled_ 는 그대로: 차례가 오면 큐의 앞부터 이어서 한다
      }
    }
  }

 protected:
  void clear_queue_locked() override { queue_.clear(); }

 public:
  void forget_origin(std::uint64_t origin) override {
    if (!qos_.depth) return;  // KEEP_ALL 은 버리지 않는다
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [message, delivery] : queue_) delivery.gone = delivery.gone || delivery.origin == origin;
    // 붙었다 떠나기를 되풀이하는 상대가 큐를 키우지 못하게: 오래된 것부터 버린다
    std::map<std::string_view, std::size_t> kept;
    std::deque<std::pair<std::shared_ptr<const T>, Delivery>> left;
    for (auto it = queue_.rbegin(); it != queue_.rend(); ++it) {
      const auto* node = counts_by_node(qos_) ? it->second.node : nullptr;
      if (!it->second.gone || ++kept[node ? std::string_view(node->node) : std::string_view()] <= *qos_.depth) left.push_front(std::move(*it));
      else dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    queue_ = std::move(left);
  }
  void origin_back(std::uint64_t origin) override {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [message, delivery] : queue_)
      if (delivery.origin == origin) delivery.gone = false;
  }

 private:
  std::function<void(const T&)> callback_;
  std::function<bool(const T&, const Delivery&)> filter_;  // 메시지, 보낸 App · 노드 → 받을지 (발행하는 스레드에서 돈다)
  std::deque<std::pair<std::shared_ptr<const T>, Delivery>> queue_;
};

}  // namespace srf_engine::detail
