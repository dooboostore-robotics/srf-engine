#include "srf_engine/topic/delivery.hpp"

#include <cstdint>
#include <limits>
#include <string>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/net/received.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine::detail {

Delivery make_delivery(const void* message, const QoS& qos, double now, const NodeCell& node) {
  Delivery delivery;
  delivery.origin = net::detail::receiving_origin();
  delivery.node = delivery.origin != 0 ? net::detail::receiving_node() : node_of(node);  // App 과 노드는 늘 한 짝
  if (const auto& to = delivery.origin != 0 ? net::detail::receiving_to() : net::detail::publish_target(); to.names_node()) delivery.to = to;
  delivery.sent = now;
  delivery.deadline = qos.deadline;
  double slack = 0.0;
  if (const auto& received = net::detail::receiving_message(); received.message == message && message != nullptr) {
    delivery.age_known = received.age_known;
    if (received.age_known) delivery.sent = now - received.age, slack = received.uncertainty;
  }
  delivery.expires = qos.lifespan > 0.0 ? delivery.sent + qos.lifespan + slack : std::numeric_limits<double>::infinity();
  return delivery;
}

bool from_chosen(const net::AppFilter& from, const Delivery& delivery, std::uint64_t self_id, const std::string& self_name) {
  if (!from.names_node()) return from.matches(delivery.origin);
  static const net::detail::NodeName unknown;
  const auto& node = delivery.node ? *delivery.node : unknown;
  return delivery.origin == 0 ? from.matches_own(self_id, self_name, node.node, node.id) : from.matches(delivery.origin, net::app_name(delivery.origin), node.node, node.id);
}

}  // namespace srf_engine::detail
