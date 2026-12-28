#pragma once

#include <atomic>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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

struct NameRegex;

// App 이나 그 App 의 노드를 고르는 한 항목. 글로는 "이름" · "이름#id" · "#id" · "/regex/", 그 뒤에 ":노드" · ":노드#id" · ":#id" · ":/regex/" (읽는 곳은 parse_app 하나)
//   "pak" = 그 App 전체, "pak:lidar_front" = 그 노드만, ":lidar_front" = 어느 App 이든 그 이름의 노드. ":" 앞이 App, 뒤가 노드
//   id 는 16 진 앞자리 6 자리 이상 — 그 실행 하나다 (App 을 다시 켜면 바뀐다). regex 는 이름 전체에 맞아야 한다 (std::regex_match, ECMAScript, 역참조 없이): "/viz/" 는 "viz" 뿐
struct AppEntry {
  std::uint64_t id = 0;  // 앞의 id_digits 자리만 맞춘 값 (나머지 자리는 0)
  std::string name;
  int id_digits = 0;     // 0 = id 를 보지 않는다, 16 = 전부
  std::shared_ptr<const NameRegex> regex;  // 있으면 name 은 적은 글 그대로 ("/pa.*/")
  std::string node{};                              // "" = 노드를 보지 않는다
  std::shared_ptr<const NameRegex> node_regex{};  // 있으면 node 는 적은 글 그대로
  std::uint64_t node_id = 0;                       // id · id_digits 와 같은 꼴
  int node_id_digits = 0;
  [[nodiscard]] bool names_node() const { return !node.empty() || node_id_digits > 0; }
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name) const;  // App 부분만
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name, const std::string& node_name, std::uint64_t node_id = 0) const;
};

// App 고르기: 항목의 목록. 하나라도 맞으면 맞는다. 빈 목록 = 모두. 토픽을 받을 · 보낼 App, 서비스 · 액션의 주인, relay.filter.apps 가 다 이것이다
//   publish(topic, message, qos, {"viz", "/robot.*/"}) · subscribe<T>(topic, cb, qos, {"pak"}) · services().call<Req, Res>(name, req, {"pak#e2a643"})
//   노드까지 고르는 항목 ("pak:lidar_front"): 구독의 from 은 그 노드가 낸 것만, publish 의 to 는 그 App 안의 그 노드의 구독에만 (이 App 의 것도), 서비스 · goal 은 주인이 그 노드가 아니면 오류.
//   App 만 고르는 자리 (relay.filter.apps · network.apps …) 는 refuse_nodes 로 까닭을 적은 오류를 낸다. 노드 이름과 id 는 스스로 밝힌 값이라 실수를 막는 것이지 보안이 아니다
//   여러 항목에 맞는 App 도 하나로 센다. 토픽은 맞는 App 모두에게, 서비스 · goal 은 주인이 둘 이상 맞으면 후보를 적은 std::invalid_argument
//   이름은 보안 (PeerNetworkOptions::security) 을 켰으면 열쇠로 확인된 것이고, 끄면 상대가 스스로 밝힌 것이다 (실수 방지용)
class AppFilter {
 public:
  AppFilter() = default;
  AppFilter(std::initializer_list<std::string_view> texts);  // NOLINT(google-explicit-constructor): {"viz", "/b.*/"}
  explicit AppFilter(const std::vector<std::string>& texts);
  explicit AppFilter(std::vector<AppEntry> entries);
  [[nodiscard]] bool any() const { return entries_ == nullptr; }
  [[nodiscard]] const std::vector<AppEntry>& entries() const;
  // app: 보낸 App 의 id. 0 (이 App 안에서 낸 것) 은 빈 목록에만 맞는다
  [[nodiscard]] bool matches(std::uint64_t app) const;
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name) const;  // 이름을 따로 알 때 (아직 붙지 않은 App)
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name, const std::string& node, std::uint64_t node_id = 0) const;
  // 이 App 의 노드가 낸 것: 노드를 적은 항목만 맞는다 (App 부분은 이 App 의 id · 이름과 견준다). App 만 적은 항목은 다른 App 을 고르는 것이다
  [[nodiscard]] bool matches_own(std::uint64_t self, const std::string& self_name, const std::string& node, std::uint64_t node_id = 0) const;
  [[nodiscard]] bool names_node() const;  // 노드를 적은 항목이 있다
  [[nodiscard]] bool names_apps() const;  // 항목마다 App 을 적었다 (":lidar_front" 가 없다)
  [[nodiscard]] AppFilter apps() const;                  // App 부분만. App 을 적지 않은 항목 (":lidar_front") 이 있으면 모두
  [[nodiscard]] AppFilter at(std::uint64_t app) const;   // 그 App 하나로 좁힌다. 노드 부분은 그대로
  [[nodiscard]] std::uint64_t exact() const;  // id 를 다 적은 항목 하나뿐이면 그 id, 아니면 0

 private:
  std::shared_ptr<const std::vector<AppEntry>> entries_;  // 비었으면 모두. 발행마다 베끼므로 같이 쓴다
};
[[nodiscard]] inline AppFilter app_named(std::string name) { return AppFilter(std::vector<AppEntry>{{0, std::move(name), 0, nullptr}}); }  // 이름 그대로 (regex 로 읽지 않는다)
[[nodiscard]] AppFilter apps_named(const std::vector<std::string>& names);  // 이름들 그대로. 비면 모두
[[nodiscard]] inline AppFilter app_id(std::uint64_t id) { return AppFilter(std::vector<AppEntry>{{id, {}, 16, nullptr}}); }

// 한 항목의 글 → 필터. 비었거나, id 가 16 진 6~16 자리가 아니거나, regex 가 잘못됐으면 까닭을 적은 std::invalid_argument
[[nodiscard]] AppFilter parse_app(std::string_view text);
// 필터 → 같은 글, 여럿이면 " · " 로 잇는다 (로그 · 오류)
[[nodiscard]] std::string to_string(const AppFilter& app);
// App 을 보이는 글 "이름#id". digits 0 = 앞 6 자리 (아는 App 과 겹치면 겹치지 않을 만큼 길게), 16 = 전부 (기계가 되읽는 꼬리표). id 0 = 이름만
[[nodiscard]] std::string app_tag(std::string_view name, std::uint64_t id, int digits = 0);
// App 만 고르는 자리에 노드를 적었으면 std::invalid_argument. where: 그 자리 ("relay.filter.apps")
void refuse_nodes(const AppFilter& apps, const std::string& where);
// App · 노드 이름으로 쓸 수 있나: '#' 이나 ':' 이 들거나 '/' 로 시작하면 고르는 글과 헷갈려 std::invalid_argument
void check_app_name(std::string_view name);
void check_node_name(std::string_view name);

namespace detail {
// 노드 하나의 이름과 클래스. 한 번 만들면 지우지 않아 (이름은 되풀이된다) 포인터로 나른다 — 노드가 사라진 뒤의 latched 메시지에서도 읽힌다.
struct NodeName {
  std::string node, node_class;
  std::uint64_t id = 0;  // Node::id()
  auto operator<=>(const NodeName&) const = default;
};
// 같은 이름 · 클래스 · id 면 같은 포인터. 모두 limit 개가 찼는데 새것이면 nullptr
const NodeName* node_name(std::string node, std::string node_class, std::uint64_t id, std::size_t limit = SIZE_MAX);
// 다시 발행하는 동안의 처음 낸 노드 (receiving_origin 과 짝) · 콜백이 도는 동안의 것 (handling_origin 과 짝). nullptr = 모른다
const NodeName*& receiving_node();
const NodeName*& handling_node();
// 다시 발행하는 동안: 보낸 쪽이 고른 노드 (receiving_origin 과 짝)
AppFilter& receiving_to();
// 노드까지 고른 것을 다른 App 에 보내는 글과 그 되읽기. 받는 App 이 남의 regex 를 돌리므로 묶는다: 항목 256 바이트, 모두 4096 바이트, regex 에 "{" (되풀이 수) 없이. 어기면 std::invalid_argument
std::string wire_text(const AppFilter& to);
AppFilter read_wire(const std::string& text);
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
// 지금 서비스를 부르는 노드 (thread_local). Node::call_service 가 걸고, 부르는 쪽이 꺼내 가며 비운다 — 그 핸들러 안에서 다시 부르는 것까지 이 노드의 것이 되지 않게
const NodeName*& calling_node();
// id 의 이름을 적는다. confirmed: 키로 확인한 이름 — 소문 (hello · __apps) 은 이것을 못 바꾼다 (그 App 이 사라진 뒤에도: 큐에 남은 메시지의 이름이 바뀌지 않게). 이름이 바뀌었으면 true
bool remember_app(std::uint64_t id, std::string name, bool confirmed = false);
// publish(..., to) 가 발행하는 동안만 거는 대상 (thread_local). PeerNetwork 의 발행 훅이 읽어 맞는 peer 에게만 보낸다.
// 원격 서비스 · 액션 호출도 대상을 따로 안 주면 이 값의 App 부분을 쓴다 (웹 viz 가 "보는 로봇" 에게만 부를 때)
AppFilter& publish_target();
// 이 스레드의 원격 서비스 · 액션 호출이 답 기다리기를 그만둘지 (thread_local, nullptr = 끝까지 기다린다). true 가 되면 기다리던 호출은 0.05 초 안에,
//   그 뒤의 호출은 보내지 않고 std::runtime_error 로 끝난다. 이미 보낸 요청은 서버가 그대로 한다 — 화면을 닫을 때 (srf_viz::qt::run_in_background)
const std::atomic<bool>*& call_stop();
std::vector<std::pair<std::uint64_t, std::string>> known_apps();
// 명령: id 앞자리에 닿는 App 이 둘 이상 걸리면 후보를 적은 std::invalid_argument (이름만 적은 것은 그 이름 모두라는 뜻이라 막지 않는다)
void refuse_ambiguous(const AppFilter& to, const std::set<std::uint64_t>& reachable);
// 서비스 · goal: 고른 주인이 둘 이상이면 후보를 적은 std::invalid_argument — 아무 하나나 부르지 않는다
void refuse_many(const std::string& service, const AppFilter& to, const std::set<std::uint64_t>& owners);

class PublishTargetScope {
 public:
  explicit PublishTargetScope(const AppFilter& to) : previous_(publish_target()) { publish_target() = to; }
  ~PublishTargetScope() { publish_target() = previous_; }
  PublishTargetScope(const PublishTargetScope&) = delete;
  PublishTargetScope& operator=(const PublishTargetScope&) = delete;

 private:
  AppFilter previous_;
};

// 콜백 하나가 도는 동안. 받은 메시지를 같은 스레드에서 (inline) 처리하는 콜백이 내는 것은 이 App 의 것이므로 receiving_origin 도 비워 둔다
class OriginScope {
 public:
  explicit OriginScope(std::uint64_t id, const NodeName* node = nullptr)
      : previous_(std::exchange(handling_origin(), id)), previous_node_(std::exchange(handling_node(), node)),
        receiving_(std::exchange(receiving_origin(), 0)), receiving_node_(std::exchange(receiving_node(), nullptr)) {}
  ~OriginScope() { handling_origin() = previous_, handling_node() = previous_node_, receiving_origin() = receiving_, receiving_node() = receiving_node_; }
  OriginScope(const OriginScope&) = delete;
  OriginScope& operator=(const OriginScope&) = delete;

 private:
  std::uint64_t previous_;
  const NodeName* previous_node_;
  std::uint64_t receiving_;
  const NodeName* receiving_node_;
};
}  // namespace detail

}  // namespace srf_engine::net
