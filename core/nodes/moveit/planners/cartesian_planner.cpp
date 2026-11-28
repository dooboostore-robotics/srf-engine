#include "srf/nodes/moveit/planners/cartesian_planner.hpp"

namespace srf::moveit {

PlanningResult CartesianPlanner::plan(const PlanningRequest& request) {
  return run(request, request.cartesian);
}

}  // namespace srf::moveit
