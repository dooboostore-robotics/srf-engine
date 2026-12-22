#pragma once

#include <cstdint>
#include <set>
#include <string>
#include <string_view>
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

// 구독 · 발행 · 서비스 호출 · 중계를 특정 App 으로 좁힌다 (보낸 쪽이 밝히는 값 — 실수 방지용이지 인증이 아니다).
//   빈 것 = 모두. 이름은 같은 이름으로 띄운 App 여럿에 맞는다. id 는 그 실행 하나 — App 을 다시 켜면 바뀐다.
//   글로는 "이름" · "이름#id" · "#id" (parse_app). id 는 16 진 앞자리 6 자리 이상이면 된다
//   subscribe<T>(topic, cb, qos, net::app_named("object_detector")) · services().call<Req, Res>(name, req, net::app_id(id))
struct AppFilter {
  std::uint64_t id = 0;  // 앞의 id_digits 자리만 맞춘 값 (나머지 자리는 0)
  std::string name;
  int id_digits = 0;     // 0 = id 를 보지 않는다, 16 = 전부
  [[nodiscard]] bool any() const { return id_digits == 0 && name.empty(); }
  // app: 보낸 App 의 id. 0 (이 App 안에서 낸 것) 은 빈 필터에만 맞는다
  [[nodiscard]] bool matches(std::uint64_t app) const {
    if (any()) return true;
    if (app == 0) return false;
    if (id_digits > 0 && ((app ^ id) >> (4 * (16 - id_digits))) != 0) return false;
    return name.empty() || app_name(app) == name;
  }
};
[[nodiscard]] inline AppFilter app_named(std::string name) { return AppFilter{0, std::move(name), 0}; }
[[nodiscard]] inline AppFilter app_id(std::uint64_t id) { return AppFilter{id, {}, 16}; }

// App 을 고르는 글 → 필터 ("이름" · "이름#id" · "#id"). 비었거나 id 가 16 진 6~16 자리가 아니면 까닭을 적은 std::invalid_argument
[[nodiscard]] AppFilter parse_app(std::string_view text);
// 필터 → 같은 글 (로그 · 오류)
[[nodiscard]] std::string to_string(const AppFilter& app);
// App 을 보이는 글 "이름#id". digits 0 = 앞 6 자리 (아는 App 과 겹치면 겹치지 않을 만큼 길게), 16 = 전부 (기계가 되읽는 꼬리표). id 0 = 이름만
[[nodiscard]] std::string app_tag(std::string_view name, std::uint64_t id, int digits = 0);
// App 이름으로 쓸 수 있나: '#' 이 들면 "이름#id" 로 가를 수 없어 std::invalid_argument
void check_app_name(std::string_view name);

namespace detail {
// 피어에서 받은 토픽을 로컬로 다시 발행하는 동안의 처음 발행자 (thread_local). 구독 큐가 메시지와 같이 담는다.
std::uint64_t& receiving_origin();
// 지금 로컬로 다시 발행하는, 네트워크로 온 메시지의 나이 (thread_local). 토픽 큐가 lifespan 을 잴 때 쓴다.
struct Received {
  const void* message = nullptr;  // 이 메시지에만 (콜백이 같은 스레드에서 낸 다른 메시지에는 쓰지 않는다)
  bool age_known = false;         // 보낸 App 과의 시계 차이를 안다
  double age = 0.0;               // 초
  double uncertainty = 0.0;       // 초
};
Received& receiving_message();
// 콜백 · 핸들러가 도는 동안 message_origin() 이 돌려줄 값 (thread_local)
std::uint64_t& handling_origin();
void remember_app(std::uint64_t id, std::string name);
// publish(..., to) 가 발행하는 동안만 거는 대상 (thread_local). PeerNetwork 의 발행 훅이 읽어 맞는 peer 에게만 보낸다.
// 원격 서비스 · 액션 호출도 대상을 따로 안 주면 이 값을 쓴다 (웹 viz 가 "보는 로봇" 에게만 부를 때)
AppFilter& publish_target();
std::vector<std::pair<std::uint64_t, std::string>> known_apps();
// 명령: id 앞자리에 닿는 App 이 둘 이상 걸리면 후보를 적은 std::invalid_argument (이름만 적은 것은 그 이름 모두라는 뜻이라 막지 않는다)
void refuse_ambiguous(const AppFilter& to, const std::set<std::uint64_t>& reachable);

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
