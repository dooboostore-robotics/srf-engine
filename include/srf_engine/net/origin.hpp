#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace srf_engine::net {

// 메시지 · 요청을 보낸 App. id 는 그 App 의 Context::id() (시작할 때 무작위 64비트), name 은 Context::name().
// 보내는 쪽이 스스로 밝히는 값이다 — 표시 · 로그 · 실수 방지 필터용이고 인증이 아니다 (인증은 PeerNetworkOptions::token).
struct MessageOrigin {
  std::uint64_t id = 0;  // 0 = 이 App 안에서 발행 · 호출했다
  std::string name;      // 이름을 아는 App (연결된 peer 들이 서로 알려 준다 — 중계로 온 먼 App 도)
  [[nodiscard]] bool remote() const { return id != 0; }
};

// 구독 콜백 · 서비스 핸들러 안에서 부른다: 지금 처리 중인 메시지 · 요청을 보낸 App. 그 밖에서는 {0, ""}.
[[nodiscard]] MessageOrigin message_origin();

// 이름을 아는 App (hello 로 이름을 알린, 지금까지 연결됐던 App). 모르면 "".
[[nodiscard]] std::string app_name(std::uint64_t id);

// 구독 · 서비스 호출을 특정 App 으로 좁힌다 (보낸 쪽이 밝히는 값 — 실수 방지용이지 인증이 아니다).
//   빈 것 = 모두. 이름은 같은 이름으로 띄운 App 여럿에 맞는다 (id 는 그 실행 하나 — 다시 켜면 바뀐다).
//   subscribe<T>(topic, cb, qos, net::app_named("object_detector")) · services().call<Req, Res>(name, req, net::app_id(id))
struct AppFilter {
  std::uint64_t id = 0;
  std::string name;
  [[nodiscard]] bool any() const { return id == 0 && name.empty(); }
  // app: 보낸 App 의 id. 0 (이 App 안에서 낸 것) 은 빈 필터에만 맞는다
  [[nodiscard]] bool matches(std::uint64_t app) const {
    if (any()) return true;
    if (app == 0) return false;
    return id != 0 ? app == id : app_name(app) == name;
  }
};
[[nodiscard]] inline AppFilter app_named(std::string name) { return AppFilter{0, std::move(name)}; }
[[nodiscard]] inline AppFilter app_id(std::uint64_t id) { return AppFilter{id, {}}; }

namespace detail {
// 피어에서 받은 토픽을 로컬로 다시 발행하는 동안의 처음 발행자 (thread_local). 구독 큐가 메시지와 같이 담는다.
std::uint64_t& receiving_origin();
// 콜백 · 핸들러가 도는 동안 message_origin() 이 돌려줄 값 (thread_local)
std::uint64_t& handling_origin();
void remember_app(std::uint64_t id, std::string name);
// publish(..., to) 가 발행하는 동안만 거는 대상 (thread_local). PeerNetwork 의 발행 훅이 읽어 맞는 peer 에게만 보낸다.
// 원격 서비스 · 액션 호출도 대상을 따로 안 주면 이 값을 쓴다 (웹 viz 가 "보는 로봇" 에게만 부를 때)
AppFilter& publish_target();
std::vector<std::pair<std::uint64_t, std::string>> known_apps();

class PublishTargetScope {
 public:
  explicit PublishTargetScope(const AppFilter& to) : previous_(publish_target()) { publish_target() = to; }
  ~PublishTargetScope() { publish_target() = previous_; }
  PublishTargetScope(const PublishTargetScope&) = delete;
  PublishTargetScope& operator=(const PublishTargetScope&) = delete;

 private:
  AppFilter previous_;
};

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
