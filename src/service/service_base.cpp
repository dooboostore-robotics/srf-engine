#include "srf_engine/service/service_base.hpp"

#include <cstdint>
#include <string>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine::detail {

void check_node(const ServiceBase& service, const net::AppFilter& to, std::uint64_t self) {
  static const net::detail::NodeName none;
  const auto& node = service.node ? *service.node : none;
  const std::string app = net::app_name(self);
  if (!to.names_node() || to.matches(self, app, node.node, node.id)) return;
  throw i18n::Error("srf-engine.service.another_node_serves_it", service.name.c_str(), net::to_string(to).c_str(), (net::app_tag(app, self) + ":" + (node.node.empty() ? "?" : net::app_tag(node.node, node.id, 6))).c_str());
}

}  // namespace srf_engine::detail
