#pragma once

#include "srf_engine/node.hpp"

namespace srf_engine::nodes {

// 이 App 자신을 다루는 노드 (이름 "app"). App 이 보안 (network.security) 을 켠 네트워크에 있을 때만 스스로 만든다 — App::nodes() 에는 없다.
//   app/add_server · app/remove_server · app/move_server (ServerRequest → TriggerResponse): 켜진 채로 붙어 가는 서버를 바꾼다 (PeerNetwork 의 같은 이름의 함수).
//   app/connect_server · app/disconnect_server (ServerRequest): 아는 서버 (설정의 network.servers) 에 이름으로 붙고 떨어진다
//   app/return_server (ServerRequest): 예비로 옮겨 간 자리를 지금 원래 서버로 돌린다
//   app/set_fallback (FallbackRequest) · app/set_relay (RelayRequest): 예비 서버 · 중계를 바꾼다. 어느 것도 설정 파일은 고치지 않는다: App 을 다시 켜면 파일대로다
//   부를 수 있는 것은 network.clients 의 App 뿐이다. 어느 App 의 것인지는 call_service 의 to 로 고른다.
//   못 하면 success = false 와 짧은 까닭이 온다: 닿지 않음 · 열쇠가 다름 · 받아 주지 않음 · 시간 초과 · 이미 있음 … (자세한 것은 이 App 의 로그에)
class AppNode final : public Node {
 public:
  explicit AppNode(Context& context);
  ~AppNode() override { shutdown(); }

 private:
  ServiceServer add_, remove_, move_, connect_, disconnect_, return_, fallback_, relay_;
};

}  // namespace srf_engine::nodes
