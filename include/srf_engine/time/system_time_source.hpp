#pragma once

#include "srf_engine/time/time_source.hpp"

namespace srf_engine {

class SystemTimeSource final : public TimeSource {
 public:
  [[nodiscard]] double now() const override;
  [[nodiscard]] double monotonic() const override;
  [[nodiscard]] bool realtime() const override { return true; }
};

}  // namespace srf_engine
