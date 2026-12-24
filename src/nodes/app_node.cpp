#include "srf_engine/nodes/app_node.hpp"

#include <exception>
#include <stdexcept>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine::nodes {

namespace {

net::PeerServer server_of(const msgs::ServerRequest& request) {
  if (request.host.empty() || request.host.size() > 255 || request.port == 0) throw i18n::ErrorOf<std::invalid_argument>("wrong address (HOST:PORT)");
  return {request.host + ":" + std::to_string(request.port), request.public_key};
}

template <class Do>
msgs::TriggerResponse answer(const char* what, const msgs::ServerRequest& request, const std::string& done, Do&& run) {
  try {
    const auto server = server_of(request);
    run(server);
    system_log(LogLevel::Info, "srf.app", "%s: %s", what, server.address.c_str());
    return {true, done};
  } catch (const std::exception& error) {  // 받은 글 (주소 · 열쇠) 은 적지 않는다: 열쇠 자리에 비밀키를 넣었을 수 있다
    system_log(LogLevel::Warn, "srf.app", "failed: %s: %s", what, error.what());
    return {false, error.what()};
  }
}

}  // namespace

AppNode::AppNode(Context& context) : Node(context, "app") {
  auto* network = context.peer_network();
  if (network == nullptr || !network->security()) throw i18n::ErrorOf<std::invalid_argument>("AppNode works only in a network with security on (network.security)");
  using Request = msgs::ServerRequest;
  using Response = msgs::TriggerResponse;
  // 열쇠 자리에 비밀키를 잘못 넣을 수 있다: 받은 것을 이벤트에도 싣지 않는다
  add_ = create_service<Request, Response>("app/add_server", [network](const Request& request) {
    return answer("add a server", request, i18n::tr_later("Connected. After a restart of the App, the servers of its settings file are used again"), [network](const auto& server) { network->add_server(server); });
  }, ServiceIntrospection::Metadata);
  remove_ = create_service<Request, Response>("app/remove_server", [network](const Request& request) {
    return answer("remove a server", request, i18n::tr_later("Removed. After a restart of the App, the servers of its settings file are used again"), [network](const auto& server) { network->remove_server(server.address); });
  }, ServiceIntrospection::Metadata);
  move_ = create_service<Request, Response>("app/move_server", [network](const Request& request) {
    return answer("move to a server", request, i18n::tr_later("Moved. It does not go back to the old server when the new one is cut off. After a restart of the App, the servers of its settings file are used again"), [network](const auto& server) { network->move_server(server); });
  }, ServiceIntrospection::Metadata);
}

}  // namespace srf_engine::nodes
