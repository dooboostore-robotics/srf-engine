#include "srf_engine/nodes/app_node.hpp"

#include <exception>
#include <stdexcept>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/net/net_peer.hpp"

namespace srf_engine::nodes {

namespace {

constexpr const char* kUntilRestart = "App 을 다시 켜면 설정 파일의 서버로 돌아간다";

net::PeerServer server_of(const msgs::ServerRequest& request) {
  if (request.host.empty() || request.host.size() > 255 || request.port == 0) throw std::invalid_argument("주소가 잘못됐다 (HOST:PORT)");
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
    system_log(LogLevel::Warn, "srf.app", "%s 못 했다: %s", what, error.what());
    return {false, error.what()};
  }
}

}  // namespace

AppNode::AppNode(Context& context) : Node(context, "app") {
  auto* network = context.peer_network();
  if (network == nullptr || !network->security()) throw std::invalid_argument("AppNode 는 보안 (network.security) 을 켠 네트워크에서만 만든다");
  using Request = msgs::ServerRequest;
  using Response = msgs::TriggerResponse;
  add_ = create_service<Request, Response>("app/add_server", [network](const Request& request) {
    return answer("서버 더하기", request, std::string("붙었다. ") + kUntilRestart, [network](const auto& server) { network->add_server(server); });
  });
  remove_ = create_service<Request, Response>("app/remove_server", [network](const Request& request) {
    return answer("서버 빼기", request, std::string("뺐다. ") + kUntilRestart, [network](const auto& server) { network->remove_server(server.address); });
  });
  move_ = create_service<Request, Response>("app/move_server", [network](const Request& request) {
    return answer("서버 옮기기", request, std::string("옮겼다. 새 서버가 끊겨도 옛 서버로 돌아가지 않는다. ") + kUntilRestart, [network](const auto& server) { network->move_server(server); });
  });
}

}  // namespace srf_engine::nodes
