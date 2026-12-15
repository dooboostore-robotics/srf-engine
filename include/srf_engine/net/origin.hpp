#pragma once

#include <cstdint>
#include <string>

namespace srf_engine::net {

// 메시지 · 요청을 보낸 App. id 는 그 App 의 Context::id() (시작할 때 무작위 64비트), name 은 Context::name().
// 보내는 쪽이 스스로 밝히는 값이다 — 표시 · 로그 · 실수 방지 필터용이고 인증이 아니다 (인증은 PeerNetworkOptions::token).
struct MessageOrigin {
  std::uint64_t id = 0;  // 0 = 이 App 안에서 발행 · 호출했다
  std::string name;      // 직접 연결된 App 만 안다. 중계로 온 먼 App 은 비어 있다
  [[nodiscard]] bool remote() const { return id != 0; }
};

// 구독 콜백 · 서비스 핸들러 안에서 부른다: 지금 처리 중인 메시지 · 요청을 보낸 App. 그 밖에서는 {0, ""}.
[[nodiscard]] MessageOrigin message_origin();

// 이름을 아는 App (hello 로 이름을 알린, 지금까지 연결됐던 App). 모르면 "".
[[nodiscard]] std::string app_name(std::uint64_t id);

namespace detail {
// 피어에서 받은 토픽을 로컬로 다시 발행하는 동안의 처음 발행자 (thread_local). 구독 큐가 메시지와 같이 담는다.
std::uint64_t& receiving_origin();
// 콜백 · 핸들러가 도는 동안 message_origin() 이 돌려줄 값 (thread_local)
std::uint64_t& handling_origin();
void remember_app(std::uint64_t id, std::string name);

class OriginScope {
 public:
  explicit OriginScope(std::uint64_t id) : previous_(handling_origin()) { handling_origin() = id; }
  ~OriginScope() { handling_origin() = previous_; }
  OriginScope(const OriginScope&) = delete;
  OriginScope& operator=(const OriginScope&) = delete;

 private:
  std::uint64_t previous_;
};
}  // namespace detail

}  // namespace srf_engine::net
