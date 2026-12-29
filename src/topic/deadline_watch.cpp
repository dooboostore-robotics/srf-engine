#include "srf_engine/topic/deadline_watch.hpp"

#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "srf_engine/executor/strand.hpp"
#include "srf_engine/time/time_source.hpp"
#include "srf_engine/time/timer_manager.hpp"
#include "srf_engine/topic/deadline_missed.hpp"

namespace srf_engine::detail {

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

}  // namespace srf_engine::detail
