#include <memory>

#include "srf/nodes/moveit/planners/cartesian_planner.hpp"
#include "srf/nodes/moveit/planners/joint_space_planner.hpp"
#include "srf/nodes/moveit/planners/planner_manager.hpp"

namespace srf::moveit {

PlannerRegistry builtin_planners() {
  PlannerRegistry registry;
  registry.add("srf_moveit/CartesianPlanner", [] { return std::make_unique<CartesianPlanner>(); });
  registry.add("srf_moveit/JointSpacePlanner", [] { return std::make_unique<JointSpacePlanner>(); });
  return registry;
}

}  // namespace srf::moveit
