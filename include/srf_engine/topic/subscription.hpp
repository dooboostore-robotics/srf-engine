#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "srf_engine/topic/deadline_missed.hpp"
#include "srf_engine/topic/subscription_base.hpp"
#include "srf_engine/topic/subscription_impl.hpp"
#include "srf_engine/topic/subscription_stats.hpp"

namespace srf_engine {

// 구독 손잡이. cancel()로 명시적으로 끊는다. Node가 만든 구독은 Node가 소멸할 때 정리한다.
template <class T>
class Subscription {
 public:
  Subscription() = default;
  explicit Subscription(std::shared_ptr<detail::SubscriptionImpl<T>> impl) : impl_(std::move(impl)) {}

  void cancel() {
    if (impl_) {
      impl_->cancel();
      impl_.reset();
    }
  }

  // 도는 콜백까지 기다린다 (SubscriptionBase::cancel_and_wait): 노드 없이 구독한 것은 콜백이 잡은 것을 지우기 전에 이것으로 끊는다
  void cancel_and_wait() {
    if (impl_) {
      impl_->cancel_and_wait();
      impl_.reset();
    }
  }

  [[nodiscard]] bool valid() const { return impl_ && !impl_->closed(); }
  [[nodiscard]] std::uint64_t dropped() const { return impl_ ? impl_->dropped() : 0; }
  [[nodiscard]] std::uint64_t delivered() const { return impl_ ? impl_->delivered() : 0; }
  [[nodiscard]] SubscriptionStats stats() const { return impl_ ? impl_->stats() : SubscriptionStats{}; }
  // qos.deadline 안에 메시지가 안 오면 부른다 (RequestedDeadlineMissed) — 콜백과 같은 줄에서. qos.deadline 이 없으면 std::logic_error
  void on_deadline_missed(DeadlineCallback callback) const {
    if (impl_) impl_->on_deadline_missed(std::move(callback));
  }
  [[nodiscard]] std::string topic() const { return impl_ ? impl_->topic() : std::string{}; }
  [[nodiscard]] std::shared_ptr<detail::SubscriptionBase> base() const { return impl_; }

 private:
  std::shared_ptr<detail::SubscriptionImpl<T>> impl_;
};

}  // namespace srf_engine
