#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace srf_engine::net {

// 메시지 · 요청을 보낸 곳: App · 노드 · 노드의 클래스. id 는 그 App 의 Context::id() (시작할 때 만드는 64비트: 무작위, 보안을 켰으면 아래 절반은 공개키에서), name 은 Context::name().
// node 는 토픽을 낸 · 서비스를 부른 노드. 노드 없이 context() 로 바로 한 것은 "". node_class 는 토픽 메시지에만 찬다. node_id 는 그 노드 하나 (Node::id()): App 을 다시 켜면 바뀐다.
// 보내는 쪽이 스스로 밝히는 값이다 — 표시 · 로그 · 실수 방지 필터용이고 인증이 아니다. PeerNetworkOptions::clients 를 둔 App 이 받은 토픽 · 서비스 · 액션의 App 이름은 토큰으로 확인된 것이다 (노드 이름은 아니다).
struct MessageOrigin {
  std::uint64_t id = 0;  // 0 = 이 App 안에서 발행 · 호출했다
  std::string name;      // 이름을 아는 App (연결된 peer 들이 서로 알려 준다 — 중계로 온 먼 App 도). 이 App 이면 "" (Context::name())
  std::string node;        // 낸 노드의 이름
  std::string node_class;  // 그 노드의 C++ 클래스, 이름공간까지 ("srf_mux::TwistMuxNode" — ROS 2 LoadNode 의 plugin_name 과 같은 꼴)
  std::uint64_t node_id = 0;  // 그 노드의 id (0 = 모른다). 보이는 글은 app_tag(node, node_id, 6) = "lidar_front#3f2a1c"
  [[nodiscard]] bool remote() const { return id != 0; }
};

// 구독 콜백 · 서비스 핸들러 안에서 부른다: 지금 처리 중인 메시지 · 요청을 보낸 곳. 그 밖에서는 빈 값.
[[nodiscard]] MessageOrigin message_origin();

// 이름을 아는 App (hello 로 이름을 알린, 지금까지 연결됐던 App). 모르면 "".
[[nodiscard]] std::string app_name(std::uint64_t id);

// App 을 보이는 글 "이름#id". digits 0 = 앞 6 자리 (아는 App 과 겹치면 겹치지 않을 만큼 길게), 16 = 전부 (기계가 되읽는 꼬리표). id 0 = 이름만
[[nodiscard]] std::string app_tag(std::string_view name, std::uint64_t id, int digits = 0);

}  // namespace srf_engine::net
