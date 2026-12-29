#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/topic/channel.hpp"
#include "srf_engine/topic/deadline_missed.hpp"
#include "srf_engine/topic/deadline_watch.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/publish.hpp"
#include "srf_engine/topic/publish_gate.hpp"
#include "srf_engine/topic/topic_state.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine {

// 발행 손잡이 (rclcpp::Publisher). 만들 때 채널을 한 번 찾아 두고, publish마다 이름 해시/맵 조회를
// 하지 않는다. 타입이 다른 채널이면 만들 때 예외가 난다. 복사해도 같은 채널을 가리킨다.
template <class T>
class Publisher {
 public:
  Publisher() = default;
  Publisher(std::shared_ptr<detail::TopicState> state, std::shared_ptr<detail::Channel<T>> channel, std::string topic,
            QoS qos, std::shared_ptr<detail::DeadlineWatch> watch = nullptr, detail::NodeCell node = nullptr, std::shared_ptr<detail::PublishGate> gate = nullptr)
      : state_(std::move(state)), channel_(std::move(channel)), topic_(std::move(topic)), qos_(qos), watch_(std::move(watch)), node_(std::move(node)), gate_(std::move(gate)) {}

  void publish(T message) const { publish(std::make_shared<const T>(std::move(message))); }

  void publish(std::shared_ptr<const T> message) const {
    if (!message || !state_) {
      return;
    }
    if (watch_ && (!gate_ || gate_->on.load(std::memory_order_acquire))) {
      watch_->touch(state_->time->monotonic());
    }
    detail::publish_gated<T>(state_, channel_, topic_, message, qos_, node_, gate_.get());
  }

  // 약속한 간격 (qos.deadline) 안에 내지 않으면 부른다 (OfferedDeadlineMissed). qos.deadline 이 없으면 std::logic_error
  void on_deadline_missed(DeadlineCallback callback) const {
    if (!watch_) throw i18n::ErrorOf<std::logic_error>("srf-engine.topic.on_deadline_missed_the_qos", topic_.c_str());
    watch_->set_callback(std::move(callback));
  }
  [[nodiscard]] std::uint64_t deadline_missed() const { return watch_ ? watch_->missed() : 0; }
  [[nodiscard]] const std::shared_ptr<detail::DeadlineWatch>& watch() const { return watch_; }

  // 받는 쪽의 수 (ROS 2 get_subscription_count): 이 App 의 구독 + 구독한 다른 App 의 수 (한 App 은 몇 번을 구독해도 하나). 0 이면 비싼 계산을 건너뛴다
  [[nodiscard]] std::size_t get_subscription_count() const {
    if (!state_) return 0;
    std::shared_ptr<const std::function<std::size_t(const std::string&)>> remote;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      remote = state_->remote_subscriptions;
    }
    std::size_t local = 0;
    {
      std::lock_guard<std::mutex> lock(channel_->mutex);
      local = channel_->subscribers->size();
    }
    return local + (remote && *remote ? (*remote)(topic_) : 0);
  }

  [[nodiscard]] bool valid() const { return state_ != nullptr; }
  [[nodiscard]] const std::string& topic() const { return topic_; }
  [[nodiscard]] QoS qos() const { return qos_; }

 private:
  std::shared_ptr<detail::TopicState> state_;
  std::shared_ptr<detail::Channel<T>> channel_;
  std::string topic_;
  QoS qos_{};
  std::shared_ptr<detail::DeadlineWatch> watch_;  // qos.deadline 이 있을 때만 (손잡이 복사본들이 나눠 쓰고, 다 사라지면 끝난다)
  detail::NodeCell node_;  // 만든 노드
  std::shared_ptr<detail::PublishGate> gate_;  // 그 노드의 이 토픽 스위치
};

}  // namespace srf_engine
