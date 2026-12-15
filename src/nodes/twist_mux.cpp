#include "srf_engine/nodes/twist_mux.hpp"

#include <utility>

namespace srf_engine::nodes {

TwistMux::TwistMux(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Mux(context, std::move(name), std::move(parameters), "cmd_vel_out", "cmd_vel_out", {"navigation", "teleop"},
          {{"navigation", {"cmd_vel_nav", 0.5, 10}}, {"teleop", {"cmd_vel_teleop", 0.5, 100}}}) {}

}  // namespace srf_engine::nodes
