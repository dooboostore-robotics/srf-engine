#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "srf_engine/executor/strand.hpp"
#include "srf_engine/time/time_source.hpp"
#include "srf_engine/time/timer.hpp"
#include "srf_engine/time/timer_manager.hpp"
#include "srf_engine/topic/deadline_missed.hpp"

namespace srf_engine::detail {

// 간격 지키기를 보는 쪽 하나 (구독이 받는 간격 · Publisher 가 내는 간격). 첫 메시지부터 센다 (DDS 와 같다)
class DeadlineWatch {
 public:
  DeadlineWatch(double period, std::shared_ptr<TimeSource> time) : period_(period), time_(std::move(time)) {}
  void touch(double now);  // 메시지가 왔다 · 냈다
  void check();            // 타이머가 부른다: 넘긴 만큼 세고 알린다
  void set_callback(DeadlineCallback callback);
  [[nodiscard]] double period() const { return period_; }
  [[nodiscard]] std::uint64_t missed() const;
  [[nodiscard]] bool late() const;
  // timers 의 타이머로 check() 를 돌린다 (간격의 1/4 마다 — 어긴 것을 그 안에 알린다). watch 가 사라지면 타이머도 끝난다
  static std::shared_ptr<DeadlineWatch> start(double period, const std::shared_ptr<TimeSource>& time, TimerManager* timers, std::shared_ptr<Strand> strand);
  void stop() { timer_.cancel(); }
  void rest();  // 토픽을 껐다: 다음 메시지까지 세지 않는다
  ~DeadlineWatch() { stop(); }

 private:
  const double period_;
  const std::shared_ptr<TimeSource> time_;
  mutable std::mutex mutex_;
  bool started_ = false;
  double last_ = 0.0;  // 마지막 메시지
  double mark_ = 0.0;  // 여기까지는 세었다
  std::uint64_t missed_ = 0, told_ = 0;  // 센 수 · 알린 수
  DeadlineCallback callback_;
  Timer timer_;
};

}  // namespace srf_engine::detail
