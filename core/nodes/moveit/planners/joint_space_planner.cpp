#include "srf/nodes/moveit/planners/joint_space_planner.hpp"

namespace srf::moveit {

PlanningResult JointSpacePlanner::plan(const PlanningRequest& request) {
  return run(request, false);
}

}  // namespace srf::moveit
