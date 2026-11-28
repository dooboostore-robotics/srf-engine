#include <memory>

#include "srf/nodes/moveit/kinematics/arm_chain_kinematics.hpp"
#include "srf/nodes/moveit/kinematics/kinematics_base.hpp"

namespace srf::moveit {

KinematicsRegistry builtin_kinematics() {
  KinematicsRegistry registry;
  registry.add("srf_moveit/ArmChainKinematics",
               [] { return std::make_unique<ArmChainKinematics>(); });
  return registry;
}

}  // namespace srf::moveit
