#pragma once

#include <functional>
#include <mutex>
#include <vector>

#include "srf_engine/time/time_source.hpp"

namespace srf_engine {

class SimulatedTimeSource final : public TimeSource {
 public:
  explicit SimulatedTimeSource(double start = 0.0);
  [[nodiscard]] double now() const override;
  [[nodiscard]] double monotonic() const override { return now(); }
  [[nodiscard]] bool realtime() const override { return false; }
  void add_listener(std::function<void()> callback) override;
  void set(double time);
  void advance(double dt);

 private:
  mutable std::mutex mutex_;
  double time_;
  std::vector<std::function<void()>> listeners_;
};

}  // namespace srf_engine
