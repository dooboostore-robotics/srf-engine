#include "srf_engine/time/system_time_source.hpp"

#include <chrono>

namespace srf_engine {

double SystemTimeSource::now() const {
  const auto since_epoch = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration<double>(since_epoch).count();
}

double SystemTimeSource::monotonic() const {
  const auto since_start = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double>(since_start).count();
}

}  // namespace srf_engine
