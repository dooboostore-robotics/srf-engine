#include "srf_engine/topic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

#include "srf_engine/log/log.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine {

std::string to_string(const SubscriptionStats& stats) {
  std::string out = i18n::text("srf-engine.topic.received_dropped", stats.received, stats.dropped + stats.expired);
  if (stats.expired > 0) out += i18n::text("srf-engine.topic.late", stats.expired);
  if (stats.age_unknown) out += i18n::tr("srf-engine.topic.age_unknown_the_clocks_could");
  else if (stats.age >= 1.0) out += i18n::text("srf-engine.topic.age_s", stats.age);
  else if (stats.age >= 0.0) out += i18n::text("srf-engine.topic.age_ms", stats.age < 0.01 ? 1 : 0, stats.age * 1e3);
  if (stats.deadline > 0.0) out += i18n::text("srf-engine.topic.deadline_missed", stats.deadline_missed) + (stats.late ? i18n::tr("srf-engine.topic.nothing_comes_now") : "");
  if (stats.incompatible > 0) out += i18n::text("srf-engine.topic.not_connected_the_deadline_does", stats.incompatible);
  return out;
}

namespace detail {

Delivery make_delivery(const void* message, const QoS& qos, double now, const NodeCell& node) {
  Delivery delivery;
  delivery.origin = net::detail::receiving_origin();
  delivery.node = delivery.origin != 0 ? net::detail::receiving_node() : node_of(node);  // App 과 노드는 늘 한 짝
  if (const auto& to = delivery.origin != 0 ? net::detail::receiving_to() : net::detail::publish_target(); to.names_node()) delivery.to = to;
  delivery.sent = now;
  delivery.deadline = qos.deadline;
  double slack = 0.0;
  if (const auto& received = net::detail::receiving_message(); received.message == message && message != nullptr) {
    delivery.age_known = received.age_known;
    if (received.age_known) delivery.sent = now - received.age, slack = received.uncertainty;
  }
  delivery.expires = qos.lifespan > 0.0 ? delivery.sent + qos.lifespan + slack : std::numeric_limits<double>::infinity();
  return delivery;
}

bool from_chosen(const net::AppFilter& from, const Delivery& delivery, std::uint64_t self_id, const std::string& self_name) {
  if (!from.names_node()) return from.matches(delivery.origin);
  static const net::detail::NodeName unknown;
  const auto& node = delivery.node ? *delivery.node : unknown;
  return delivery.origin == 0 ? from.matches_own(self_id, self_name, node.node, node.id) : from.matches(delivery.origin, net::app_name(delivery.origin), node.node, node.id);
}

void DeadlineWatch::touch(double now) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_ && now - mark_ > period_) missed_ += static_cast<std::uint64_t>((now - mark_) / period_);  // 타이머가 보기 전에 늦게 왔다 (알리기는 check 가)
  started_ = true;
  last_ = mark_ = now;
}

void DeadlineWatch::check() {
  DeadlineCallback callback;
  DeadlineMissed info;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return;
    if (const double now = time_->monotonic(); now - mark_ > period_ + 1e-9) {
      const double times = std::floor((now - mark_) / period_ + 1e-9);
      missed_ += static_cast<std::uint64_t>(times);
      mark_ += times * period_;
    }
    if (missed_ == told_) return;
    info = {missed_, missed_ - told_};
    told_ = missed_;
    callback = callback_;
  }
  if (callback) callback(info);
}

void DeadlineWatch::set_callback(DeadlineCallback callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  callback_ = std::move(callback);
}

std::uint64_t DeadlineWatch::missed() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return missed_;
}

bool DeadlineWatch::late() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return started_ && time_->monotonic() - last_ > period_ + 1e-9;
}

void DeadlineWatch::rest() {
  std::lock_guard<std::mutex> lock(mutex_);
  started_ = false;
}

std::shared_ptr<DeadlineWatch> DeadlineWatch::start(double period, const std::shared_ptr<TimeSource>& time, TimerManager* timers, std::shared_ptr<Strand> strand) {
  if (!(period > 0.0) || timers == nullptr) return nullptr;
  auto watch = std::make_shared<DeadlineWatch>(period, time);
  watch->timer_ = timers->create(period / 4.0, [weak = std::weak_ptr<DeadlineWatch>(watch)] { if (const auto self = weak.lock()) self->check(); }, "deadline", std::move(strand));
  return watch;
}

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

void SubscriptionBase::on_deadline_missed(DeadlineCallback callback) {
  if (!watch_) throw i18n::ErrorOf<std::logic_error>("srf-engine.topic.on_deadline_missed_the_qos", topic_.c_str());
  watch_->set_callback(std::move(callback));
}

void SubscriptionBase::schedule() {
  bool post = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!paused_ && !scheduled_ && !closed_.load(std::memory_order_relaxed)) {
      scheduled_ = true;
      post = true;
    }
  }
  if (post) {
    post_drain();
  }
}

void SubscriptionBase::post_drain() {
  auto task = [self = shared_from_this()] { self->drain(); };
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
  auto task = [self = shared_from_this()] { self->drain(); };
  if (!strand_) {
    return executor_.yield(std::move(task));
  }
  strand_->post(std::move(task), &topic_);
  return true;
}

void SubscriptionBase::start() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = false;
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

}  // namespace detail

TopicRegistry::TopicRegistry(Executor& executor) : executor_(executor), state_(std::make_shared<detail::TopicState>()) {}

TopicRegistry::~TopicRegistry() { shutdown(); }

std::size_t TopicRegistry::subscription_count(const std::string& topic) const {
  std::shared_ptr<detail::ChannelBase> channel;
  std::shared_ptr<const std::function<std::size_t(const std::string&)>> remote;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (const auto found = state_->channels.find(topic); found != state_->channels.end()) channel = found->second;
    remote = state_->remote_subscriptions;
  }
  std::size_t local = 0;
  if (channel) {
    std::lock_guard<std::mutex> lock(channel->mutex);
    local = channel->subscribers->size();
  }
  return local + (remote && *remote ? (*remote)(topic) : 0);
}

void TopicRegistry::tell_closing() {
  std::vector<std::shared_ptr<const detail::OriginGone>> listeners;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (std::exchange(state_->closing, true)) return;
    for (const auto& listener : state_->origin_gone)
      if (auto live = listener.lock()) listeners.push_back(std::move(live));
  }
  for (const auto& listener : listeners) (*listener)(0);  // 이 App 이 닫힌다: 누구에게서도 더 오지 않는다
}

void TopicRegistry::shutdown() {
  tell_closing();
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscribers;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping.exchange(true)) {
      return;
    }
    for (auto& [name, channel] : state_->channels) {
      (void)name;
      std::lock_guard<std::mutex> channel_lock(channel->mutex);
      for (const auto& subscriber : *channel->subscribers) {
        subscribers.push_back(subscriber);
      }
      channel->subscribers = std::make_shared<const detail::SubscriberList>();
    }
    state_->channels.clear();
  }
  for (auto& subscriber : subscribers) {
    subscriber->close();
  }
}

bool TopicRegistry::only_from_chosen_apps(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->channels.find(topic);
  if (found == state_->channels.end()) return false;
  std::lock_guard<std::mutex> channel_lock(found->second->mutex);
  const auto& subscribers = *found->second->subscribers;
  return !subscribers.empty() && std::all_of(subscribers.begin(), subscribers.end(), [](const auto& subscriber) { return subscriber->only_from.load(); });
}

std::vector<TopicEndpoint> TopicRegistry::endpoints() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<TopicEndpoint> result;
  const auto named = [](const detail::NodeCell& cell) {
    const auto* node = detail::node_of(cell);
    return node ? *node : net::detail::NodeName{};
  };
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    for (const auto& [cell, qos] : channel->publishers) {
      const auto [node, node_class, id] = named(cell);
      TopicEndpoint endpoint{name, channel->type_name, node, node_class, true, qos};
      endpoint.node_id = id;
      if (const auto gate = state_->gate_locked(name, node)) endpoint.parameter = gate->parameter, endpoint.on = gate->on.load();
      result.push_back(std::move(endpoint));
    }
    for (const auto& subscriber : *channel->subscribers) {
      const auto [node, node_class, id] = named(subscriber->node());
      result.push_back({name, channel->type_name, node, node_class, false, subscriber->qos(), subscriber->stats()});
      result.back().node_id = id;
    }
  }
  return result;
}

void TopicRegistry::add_switch(const std::string& topic, const std::string& node, std::string parameter, bool on, bool clear) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (state_->gate_locked(topic, node)) return;
  auto gate = std::make_shared<detail::PublishGate>();
  gate->parameter = std::move(parameter);
  gate->clear = clear;
  gate->on = on;
  state_->gates[topic].emplace_back(node, std::move(gate));
}

bool TopicRegistry::set_publishing(const std::string& topic, const std::string& node, bool on) {
  std::shared_ptr<detail::PublishGate> gate;
  bool alone = true;  // 이 토픽을 내는 (켜진) 다른 노드가 없다
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    gate = state_->gate_locked(topic, node);
    if (!gate) return false;
    if (const auto channel = state_->channels.find(topic); channel != state_->channels.end()) {
      std::lock_guard<std::mutex> channel_lock(channel->second->mutex);
      for (const auto& [cell, qos] : channel->second->publishers) {
        const auto* named = detail::node_of(cell);
        const std::string other = named ? named->node : std::string();
        const auto theirs = state_->gate_locked(topic, other);
        if (other != node && (!theirs || theirs->on.load())) alone = false;
      }
    }
  }
  std::vector<std::shared_ptr<const void>> messages;
  std::function<void(const std::shared_ptr<const void>&)> send;
  net::AppFilter to;
  {
    std::lock_guard<std::mutex> lock(gate->mutex);
    if (gate->on.exchange(on) == on) return false;  // 문을 먼저 닫는다: 아래의 0 뒤에 다른 스레드의 속도가 나가지 않게
    send = gate->send;
    if (on) {
      messages.assign(gate->kept.end() - static_cast<std::ptrdiff_t>(gate->unsent), gate->kept.end());
      gate->unsent = 0;
    } else {
      for (const auto& weak : gate->watches) if (const auto watch = weak.lock()) watch->rest();
      if (!gate->statuses.empty()) {
        msgs::DiagnosticArray array;
        array.header.stamp = state_->time->now();
        for (const auto& name : gate->statuses) array.status.push_back({0, name, DIAGNOSTIC_OFF, "", {}});
        messages.push_back(std::make_shared<const msgs::DiagnosticArray>(std::move(array)));
        gate->statuses.clear();
      } else if (gate->moving) {
        messages.push_back(nullptr);
        to = gate->to;
        gate->moving = false;
      } else if (gate->clear && !gate->kept.empty() && alone) {  // 다른 노드도 내고 있으면 그 값을 덮지 않는다
        messages.push_back(nullptr);
        gate->unsent = gate->kept.size();
      }
    }
  }
  const net::detail::PublishTargetScope scope(to);  // 이 스레드에 걸린 대상 (viz 가 보는 로봇) 이 아니라 원래 보내던 곳으로
  for (const auto& message : messages) if (send) send(message);
  return true;
}

bool TopicRegistry::publishing(const std::string& topic, std::string_view node) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto gate = state_->gate_locked(topic, node);
  return !gate || gate->on.load();
}

bool TopicRegistry::silenced(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto channel = state_->channels.find(topic);
  if (channel == state_->channels.end()) return false;
  std::lock_guard<std::mutex> channel_lock(channel->second->mutex);
  const auto& publishers = channel->second->publishers;
  return !publishers.empty() && std::all_of(publishers.begin(), publishers.end(), [&](const auto& entry) {
    const auto* node = detail::node_of(entry.first);
    const auto gate = node ? state_->gate_locked(topic, node->node) : nullptr;
    return gate && !gate->on.load();
  });
}

void TopicRegistry::forget_publisher(std::string_view node) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  const auto found = state_->nodes.find(node);
  if (found == state_->nodes.end()) return;
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    std::erase_if(channel->publishers, [&](const auto& entry) { return entry.first == found->second; });
  }
}

detail::NodeCell TopicRegistry::node_cell(std::string_view node) {
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->node_locked(node);
}

void TopicRegistry::set_node(std::string_view node, std::string node_class, std::uint64_t id) {
  if (const auto cell = node_cell(node)) cell->store(net::detail::node_name(std::string(node), std::move(node_class), id), std::memory_order_release);
}

std::vector<TopicRegistry::TopicInfo> TopicRegistry::topic_info() const {
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<TopicInfo> result;
  result.reserve(state_->channels.size());
  for (const auto& [name, channel] : state_->channels) {
    std::lock_guard<std::mutex> channel_lock(channel->mutex);
    TopicInfo info{name, channel->type_name, channel->subscribers->size(), channel->messages.load(std::memory_order_relaxed)};
    for (const auto& subscriber : *channel->subscribers) {
      const SubscriptionStats one = subscriber->stats();
      info.stats.received += one.received;
      info.stats.dropped += one.dropped;
      info.stats.expired += one.expired;
      info.stats.deadline_missed += one.deadline_missed;
      info.stats.incompatible += one.incompatible;
      info.stats.late = info.stats.late || one.late;
      info.stats.age_unknown = info.stats.age_unknown || one.age_unknown;
      if (one.deadline > 0.0 && (info.stats.deadline == 0.0 || one.deadline < info.stats.deadline)) info.stats.deadline = one.deadline;
      if (one.age >= 0.0 && (info.stats.age < 0.0 || one.age < info.stats.age)) info.stats.age = one.age;
    }
    result.push_back(std::move(info));
  }
  std::sort(result.begin(), result.end(), [](const TopicInfo& a, const TopicInfo& b) { return a.topic < b.topic; });
  return result;
}

}  // namespace srf_engine
