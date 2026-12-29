#pragma once

#include <cstdint>
#include <initializer_list>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "srf_engine/net/app_entry.hpp"
#include "srf_engine/net/message_origin.hpp"

namespace srf_engine::net {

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
  [[nodiscard]] AppFilter either(const AppFilter& other) const;  // 둘 가운데 하나에라도 맞으면. 하나라도 비면 (모두) 모두
  [[nodiscard]] std::uint64_t exact() const;  // id 를 다 적은 항목 하나뿐이면 그 id, 아니면 0

 private:
  std::shared_ptr<const std::vector<AppEntry>> entries_;  // 비었으면 모두. 발행마다 베끼므로 같이 쓴다
};

[[nodiscard]] inline AppFilter app_named(std::string name) { return AppFilter(std::vector<AppEntry>{{0, std::move(name), 0, nullptr}}); }  // 이름 그대로 (regex 로 읽지 않는다)
[[nodiscard]] AppFilter apps_named(const std::vector<std::string>& names);  // 이름들 그대로. 비면 모두
[[nodiscard]] inline AppFilter app_id(std::uint64_t id) { return AppFilter(std::vector<AppEntry>{{id, {}, 16, nullptr}}); }

[[nodiscard]] inline AppFilter no_app() { return app_id(0); }  // 아무 App 에도 맞지 않는다 (빈 목록은 모두다)

// 한 항목의 글 → 필터. 비었거나, id 가 16 진 6~16 자리가 아니거나, regex 가 잘못됐으면 까닭을 적은 std::invalid_argument
[[nodiscard]] AppFilter parse_app(std::string_view text);

// 필터 → 같은 글, 여럿이면 " · " 로 잇는다 (로그 · 오류)
[[nodiscard]] std::string to_string(const AppFilter& app);

// App 만 고르는 자리에 노드를 적었으면 std::invalid_argument. where: 그 자리 ("relay.filter.apps")
void refuse_nodes(const AppFilter& apps, const std::string& where);

// App · 노드 이름으로 쓸 수 있나: '#' 이나 ':' 이 들거나 '/' 로 시작하면 고르는 글과 헷갈려 std::invalid_argument
void check_app_name(std::string_view name);
void check_node_name(std::string_view name);

}  // namespace srf_engine::net

namespace srf_engine::net::detail {

// 노드까지 고른 것을 다른 App 에 보내는 글과 그 되읽기. 받는 App 이 남의 regex 를 돌리므로 묶는다: 항목 256 바이트, 모두 4096 바이트, regex 에 "{" (되풀이 수) 없이. 어기면 std::invalid_argument
std::string wire_text(const AppFilter& to);
AppFilter read_wire(const std::string& text);

// 명령: id 앞자리에 닿는 App 이 둘 이상 걸리면 후보를 적은 std::invalid_argument (이름만 적은 것은 그 이름 모두라는 뜻이라 막지 않는다)
void refuse_ambiguous(const AppFilter& to, const std::set<std::uint64_t>& reachable);

// 서비스 · goal: 고른 주인이 둘 이상이면 후보를 적은 std::invalid_argument — 아무 하나나 부르지 않는다
void refuse_many(const std::string& service, const AppFilter& to, const std::set<std::uint64_t>& owners);

}  // namespace srf_engine::net::detail
