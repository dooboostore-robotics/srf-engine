#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <utility>


namespace srf_engine::detail {

struct TimerState;
struct TimerManagerState;

}  // namespace srf_engine::detail

namespace srf_engine {

// 타이머 손잡이. cancel()은 여러 번 불러도 안전하다.
class Timer {
 public:
  Timer() = default;

  [[nodiscard]] double period() const;
  [[nodiscard]] std::string name() const;
  [[nodiscard]] std::uint64_t calls() const;
  [[nodiscard]] std::uint64_t missed() const;
  [[nodiscard]] bool canceled() const;
  void cancel();

 private:
  friend class TimerManager;
  Timer(std::weak_ptr<detail::TimerManagerState> manager, std::shared_ptr<detail::TimerState> state)
      : manager_(std::move(manager)), state_(std::move(state)) {}

  std::weak_ptr<detail::TimerManagerState> manager_;
  std::shared_ptr<detail::TimerState> state_;
};

}  // namespace srf_engine
