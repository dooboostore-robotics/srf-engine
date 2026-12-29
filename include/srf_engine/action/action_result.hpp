#pragma once

#include <any>

#include "srf_engine/action/action_types.hpp"

namespace srf_engine {

struct ActionResult {
  GoalStatus status = GoalStatus::Accepted;
  std::any result;
};

}  // namespace srf_engine
