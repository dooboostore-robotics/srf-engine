#include "srf_engine/topic/subscription_base.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "srf_engine/executor/executor.hpp"
#include "srf_engine/executor/strand.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/topic/channel_base.hpp"
#include "srf_engine/topic/deadline_missed.hpp"
#include "srf_engine/topic/deadline_watch.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/subscription_stats.hpp"
#include "srf_engine/topic/topic_state.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine::detail {

SubscriptionBase::SubscriptionBase(std::string topic, QoS qos, Executor& executor, std::shared_ptr<Strand> strand,
                                   const std::shared_ptr<TopicState>& state, std::weak_ptr<ChannelBase> channel)
    : topic_(std::move(topic)),
      qos_(qos),
      executor_(executor),
      strand_(std::move(strand)),
      state_(state),
      channel_(std::move(channel)),
      time_(state->time),
      watch_(DeadlineWatch::start(qos.deadline, state->time, state->timers, strand_)) {}

bool SubscriptionBase::accept(const Delivery& delivery, double now) {
  if (qos_.deadline > 0.0 && !(delivery.deadline > 0.0 && delivery.deadline <= qos_.deadline)) {  // ROS 2 (DDS) 의 호환 규칙: offered <= requested
    if (incompatible_.fetch_add(1, std::memory_order_relaxed) == 0) {
      const std::string from = delivery.origin == 0 ? std::string("this App") : net::app_name(delivery.origin);
      char offered[48] = "none";
      if (delivery.deadline > 0.0) std::snprintf(offered, sizeof(offered), "%g s", delivery.deadline);
      system_log(LogLevel::Warn, "srf.topic", "'%s': its messages are not taken. The subscription wants a deadline of %g s, the publisher (%s) offers: %s. Give the QoS of the publisher a deadline of at most %g s (the rule of ROS 2)", topic_.c_str(), qos_.deadline, from.c_str(), offered, qos_.deadline);
    }
    return false;
  }
  if (now > delivery.expires) {
    expired_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  if (watch_) watch_->touch(now);
  return true;
}

bool SubscriptionBase::deliver(const Delivery& delivery) {
  const double now = time_->monotonic();
  if (now > delivery.expires) {
    expired_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  age_unknown_.store(!delivery.age_known, std::memory_order_relaxed);
  lifespan_.store(std::isfinite(delivery.expires), std::memory_order_relaxed);
  age_.store(delivery.age_known ? std::max(0.0, now - delivery.sent) : -1.0, std::memory_order_relaxed);
  return true;
}

SubscriptionStats SubscriptionBase::stats() const {
  SubscriptionStats stats;
  stats.received = delivered();
  stats.dropped = dropped();
  stats.expired = expired_.load(std::memory_order_relaxed);
  stats.incompatible = incompatible_.load(std::memory_order_relaxed);
  stats.age = age_.load(std::memory_order_relaxed);
  stats.age_unknown = age_unknown_.load(std::memory_order_relaxed);
  stats.deadline = qos_.deadline;
  if (watch_) stats.deadline_missed = watch_->missed(), stats.late = watch_->late();
  return stats;
}

void SubscriptionBase::set_node(NodeCell node) {
  std::lock_guard<std::mutex> lock(mutex_);
  node_ = std::move(node);
}

NodeCell SubscriptionBase::node() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return node_;
}

bool SubscriptionBase::addressed(const Delivery& delivery) const {
  if (delivery.to.any()) return true;
  static const net::detail::NodeName unknown;
  const auto* named = node_of(node());
  const auto& mine = named ? *named : unknown;
  const auto state = state_.lock();
  return state && delivery.to.matches(state->self_id, state->self_name, mine.node, mine.id);
}

void SubscriptionBase::ask_from(net::AppFilter from) {
  std::lock_guard<std::mutex> lock(mutex_);
  asked_ = std::move(from);
}

void SubscriptionBase::choose_from(net::AppFilter from) {
  std::lock_guard<std::mutex> lock(mutex_);
  chosen_ = std::move(from);
}

net::AppFilter SubscriptionBase::chosen_from() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return chosen_;
}

net::AppFilter SubscriptionBase::wanted_from() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto chosen = chosen_.apps();
  return chosen.any() ? asked_.apps() : chosen;  // 둘 다 있으면 하나만 알린다 (넉넉한 쪽): 둘 다에 맞는지는 받은 뒤에 본다
}

bool SubscriptionBase::from_chosen_app(const Delivery& delivery) const { return delivery.origin == 0 || chosen_from().matches(delivery.origin); }

void SubscriptionBase::pause() {
  std::lock_guard<std::mutex> lock(mutex_);
  ++paused_;
}

void SubscriptionBase::on_deadline_missed(DeadlineCallback callback) {
  if (!watch_) throw i18n::ErrorOf<std::logic_error>("srf-engine.topic.on_deadline_missed_the_qos", topic_.c_str());
  watch_->set_callback(std::move(callback));
}

void SubscriptionBase::schedule() {
  bool post = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (paused_ == 0 && !scheduled_ && !closed_.load(std::memory_order_relaxed)) {
      scheduled_ = true;
      post = true;
    }
  }
  if (post) {
    post_drain();
  }
}

void SubscriptionBase::run() {
  const auto self = std::this_thread::get_id();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_.push_back(self);
  }
  struct End {  // 던져도: 남으면 cancel_and_wait 가 끝없이 기다린다
    SubscriptionBase& subscription;
    std::thread::id thread;
    ~End() {
      std::lock_guard<std::mutex> lock(subscription.mutex_);
      subscription.running_.erase(std::find(subscription.running_.begin(), subscription.running_.end(), thread));
      subscription.ended_.notify_all();
    }
  } end{*this, self};
  drain();
}

void SubscriptionBase::post_drain() {
  auto task = [self = shared_from_this()] { self->run(); };
  if (strand_) {
    strand_->post(std::move(task), &topic_);
  } else {
    executor_.post(std::move(task));
  }
}

bool SubscriptionBase::yield() {
  if (!(strand_ ? strand_->waiting() : executor_.waiting())) {
    return false;  // 혼자면 할당 없이 이어서 한다
  }
  auto task = [self = shared_from_this()] { self->run(); };
  if (!strand_) {
    return executor_.yield(std::move(task));
  }
  strand_->post(std::move(task), &topic_);
  return true;
}

void SubscriptionBase::start() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    --paused_;
  }
  schedule();
}

void SubscriptionBase::close() {
  closed_.store(true, std::memory_order_release);
  if (watch_) watch_->stop();
  std::lock_guard<std::mutex> lock(mutex_);
  clear_queue_locked();
}

void SubscriptionBase::cancel() {
  if (closed_.exchange(true, std::memory_order_acq_rel)) {
    return;
  }
  if (watch_) watch_->stop();
  auto state = state_.lock();
  SubscriptionHook subscription_hook;
  if (state) {
    std::lock_guard<std::mutex> lock(state->mutex);
    if (auto channel = channel_.lock()) {
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      auto subscribers = std::make_shared<SubscriberList>(*channel->subscribers);
      subscribers->erase(std::remove_if(subscribers->begin(), subscribers->end(),
                                        [this](const std::shared_ptr<SubscriptionBase>& subscriber) {
                                          return subscriber.get() == this;
                                        }),
                         subscribers->end());
      channel->subscribers = std::move(subscribers);
    }
    subscription_hook = state->subscription_hook;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    clear_queue_locked();
  }
  if (subscription_hook) {
    subscription_hook();
  }
}

void SubscriptionBase::cancel_and_wait() {
  cancel();
  std::unique_lock<std::mutex> lock(mutex_);
  ended_.wait(lock, [this] { return std::all_of(running_.begin(), running_.end(), [](const auto& id) { return id == std::this_thread::get_id(); }); });
}

}  // namespace srf_engine::detail
