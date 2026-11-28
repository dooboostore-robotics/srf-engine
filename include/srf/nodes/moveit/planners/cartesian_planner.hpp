#pragma once

#include "srf/nodes/moveit/planners/planner_manager.hpp"

namespace srf::moveit {

// TCP 직선(Cartesian) 궤적을 계획한다. 실패하면 joint-space로 자동 대체한다.
class CartesianPlanner final : public MoveItPlannerPlugin {
 public:
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/CartesianPlanner"; }
};

}  // namespace srf::moveit
