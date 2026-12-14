#include <memory>

#include "srf/nodes/moveit/controllers/controller_manager.hpp"
#include "srf/nodes/moveit/controllers/simple_controller_manager.hpp"

namespace srf::moveit {

ControllerManagerRegistry builtin_controller_managers() {
  ControllerManagerRegistry registry;
  registry.add("srf_moveit/SimpleControllerManager",
               [] { return std::make_unique<SimpleControllerManager>(); });
  return registry;
}

}  // namespace srf::moveit
