#include "srf_engine/nodes/app_node.hpp"

#include <exception>
#include <stdexcept>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/net/net_peer.hpp"

namespace srf_engine::nodes {

namespace {

net::PeerServer server_of(const msgs::ServerRequest& request) {
  if (request.host.empty() || request.host.size() > 255 || request.port == 0 || request.name.size() > 255) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.common.wrong_address_host_port");
  net::PeerServer out(request.host + ":" + std::to_string(request.port), request.public_key);
  out.name = request.name;
  out.connect = request.connect;
  return out;
}
// 이름이 있으면 이름, 없으면 주소
std::string named(const msgs::ServerRequest& request) { return request.name.empty() ? server_of(request).address : request.name; }

template <class Do>
msgs::TriggerResponse answer(const char* what, const std::string& done, Do&& run) {
  try {
    system_log(LogLevel::Info, "srf.app", "%s: %s", what, std::string(run()).c_str());
    return {true, done};
  } catch (const std::exception& error) {  // 받은 글 (주소 · 열쇠) 은 적지 않는다: 열쇠 자리에 비밀키를 넣었을 수 있다
    system_log(LogLevel::Warn, "srf.app", "failed: %s: %s", what, error.what());
    return {false, error.what()};
  }
}

}  // namespace

AppNode::AppNode(Context& context) : Node(context, "app") {
  auto* network = context.peer_network();
  if (network == nullptr) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.app.appnode_works_only_in_a");
  using Request = msgs::ServerRequest;
  using Response = msgs::TriggerResponse;
  // 열쇠 자리에 비밀키를 잘못 넣을 수 있다: 받은 것을 이벤트에도 싣지 않는다
  const auto serve = [this](const char* name, ServiceIntrospection introspection, const char* what, const char* done, auto run) {
    return create_service<Request, Response>(name, [what, done, run](const Request& request) {
      return answer(what, i18n::english(done), [&] { run(request); return named(request); });
    }, introspection);
  };
  add_ = serve("app/add_server", ServiceIntrospection::Metadata, "add a server", "srf-engine.app.connected_after_a_restart_of", [network](const Request& request) { network->add_server(server_of(request)); });
  if (!network->security()) return;  // 누가 부르는지 확인하지 못한다: "여기로도 붙어라" 만 받고, 붙어 있는 것을 떼거나 옮기거나 중계를 바꾸는 것은 받지 않는다
  remove_ = serve("app/remove_server", ServiceIntrospection::Metadata, "remove a server", "srf-engine.app.removed_after_a_restart_of", [network](const Request& request) { network->remove_server(named(request)); });
  move_ = serve("app/move_server", ServiceIntrospection::Metadata, "move to a server", "srf-engine.app.moved_it_does_not_go", [network](const Request& request) { network->move_server(server_of(request)); });
  connect_ = serve("app/connect_server", ServiceIntrospection::Metadata, "connect to a server", "srf-engine.app.connected_after_a_restart_of", [network](const Request& request) { network->connect_server(named(request)); });
  disconnect_ = serve("app/disconnect_server", ServiceIntrospection::Metadata, "disconnect from a server", "srf-engine.app.disconnected_after_a_restart_of", [network](const Request& request) { network->disconnect_server(named(request)); });
  return_ = serve("app/return_server", ServiceIntrospection::Metadata, "return to the first server", "srf-engine.app.returned", [network](const Request& request) { network->return_server(named(request)); });
  fallback_ = create_service<msgs::FallbackRequest, Response>("app/set_fallback", [network](const msgs::FallbackRequest& request) {
    return answer("change the fallback servers", i18n::english("srf-engine.app.changed_after_a_restart_of"), [&] {
      std::optional<net::PeerFallback> fallback;
      if (!request.servers.empty()) {
        fallback.emplace();
        fallback->servers = request.servers;
        fallback->when.leave.silent = request.silent;
        fallback->when.next = request.next;
        if (request.return_after != 0.0) fallback->when.return_after = request.return_after;
        if (request.slow_over != 0.0) fallback->when.leave.slow = {request.slow_over, request.slow_for};
      }
      network->set_fallback(request.server, fallback);
      return request.server.empty() ? std::string("(told to the attached apps)") : request.server;
    });
  });
  relay_ = create_service<msgs::RelayRequest, Response>("app/set_relay", [network](const msgs::RelayRequest& request) {
    return answer("change the relay", i18n::english("srf-engine.app.changed_after_a_restart_of"), [&] {
      network->set_relay({request.enabled, {request.apps, request.servers, request.all_servers}});
      return request.enabled ? "on" : "off";
    });
  });
}

}  // namespace srf_engine::nodes
