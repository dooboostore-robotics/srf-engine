#pragma once

#include <stdexcept>

namespace srf_engine {

class ParameterRejectedError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

}  // namespace srf_engine
