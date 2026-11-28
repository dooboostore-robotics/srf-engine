#pragma once

// 편의 umbrella: 플래너 플러그인은 각각 한 파일 세트를 가진다.
#include "srf/nodes/nav2/planners/global_planner.hpp"
#include "srf/nodes/nav2/planners/navfn_planner.hpp"
#include "srf/nodes/nav2/planners/smac_planner_2d.hpp"
#include "srf/nodes/nav2/planners/smac_planner_hybrid.hpp"
#include "srf/nodes/nav2/planners/theta_star_planner.hpp"

namespace srf::nodes::nav2 {

PlannerRegistry builtin_planners();

}  // namespace srf::nodes::nav2
