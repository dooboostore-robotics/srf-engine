#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/parameter/param_value.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_engine {

// App 설정 파일 (보통 <App 폴더>/configs/app.yaml) — App 코드가 직접 load 한다 (엔진이 몰래 읽지 않는다). 설정 파일 목록이다:
//   extends: ../base/app.yaml               (yaml::load 의 상속)
//   configs: {realsense: ./realsense.yaml}  이름 → 파일. ./ · ../ 는 app.yaml 기준, 앞에 아무것도 없으면 base 기준
//   base: ../                               ./ 없이 적은 경로의 기준 폴더. 안 적으면 프로젝트 폴더 (configs/ 를 가진 폴더). 프로그램이 load(path, base) 로 주면 그것이 먼저다
//   packages: {<이름>: <경로>}               package:// 풀기용.
//   lang: ./lang                           이 App 의 글 (default.yaml · ko.yaml …). 라이브러리의 글 위에 더한다. App 이 lang() 을 Options::lang 으로 넘긴다
//   network:
//     security: true                         켬: 모든 연결을 열쇠로 확인하고 clients 의 App 만 붙는다 (비면 아무도). 기본은 끔: 같은 네트워크의 누구나 붙어 명령할 수 있다. false 면 아래의 것들은 적혀 있어도 쓰지 않는다. 아래의 것을 적고 이 줄을 안 적으면 App 이 뜨지 않는다
//     secret_key_file: ../secrets/robot.key         이 App 의 비밀키 파일 (srf key new 로 만든다, 경로는 configs 와 같다). 비밀은 여기 하나뿐이고 나머지는 모두 공개키다
//     encrypt: true                          키로 확인한 연결을 암호화한다 (기본). 붙는 양쪽이 같아야 한다
//     clients:                               이 App 에 붙을 수 있는 App 과 그 공개키. 위에서부터 이름이 처음 맞는 줄 하나
//       - {name: pc, public_key: "mC4v…8Xs="}
//       - {name: "/srf_.*/", public_key: ["mC4v…8Xs=", "mC4v…8Xs="]}   키가 여럿이면 그중 하나 (기계마다 하나)
//     servers:                               이 App 이 아는 서버들: 내가 붙인 이름 → 주소와 공개키
//       leader1:
//         host: 192.168.0.10
//         port: 9100                         안 적으면 9000
//         public_key: "mC4v…8Xs="
//         connect: true                      뜰 때 붙는다. 안 적으면 주소만 안다 (예비로 · app/connect_server 로 붙는다)
//         fallback:                          이 서버가 안 되면 대신 (PeerFallback). 안 적으면 이 서버에 다시 붙기만 한다
//           servers: [leader2]               차례대로
//           when:
//             leave: {silent: 3, slow: {over: 0.2, for: 10}}   언제 떠나나: 3 초 소식이 없으면 (기본) · 왕복 0.2 초 넘는 것이 10 초 이어지면 (안 적으면 안 본다)
//             next: 3                        언제 다음 예비로: 하나에 3 초 (기본) 붙어 보고 안 되면
//             return: 10                     언제 제자리로: 원래 서버가 10 초 내내 살아 있으면. 안 적으면 옮긴 데에 머문다
//       leader2: {host: 192.168.0.11, public_key: "mC4v…8Xs="}
//     fallback: {servers: [leader2]}         이 App 이 안 되면 갈 곳: 이 App 에 붙어 온 App 들에게 알려 준다. 받은 쪽은 자기 것보다 먼저 쓴다 (양쪽 다 보안을 켰을 때만)
//     relay:                                 이 App 에 붙은 App 들 사이를 잇는가 (PeerRelay). 안 적으면 프로그램이 정한 대로 (보통 안 잇는다)
//       enabled: true
//       filter: {apps: [viz], servers: true} 이 App 들 · 내가 붙어 간 서버들과 오가는 것만. servers 는 true (모두) 나 [leader1] (그 자리에 지금 있는 App). 안 적으면 모두 잇는다
//     apps: {pak: "mC4v…8Xs="}               다른 App 을 거쳐 닿는 App 과 그 공개키
// 노드에 자동으로 넣지 않는다 — App 코드가 config() 에서 값을 꺼내 자기 노드에 넘긴다.
//   auto app = srf_engine::AppConfig::load(path);
//   if (const auto realsense = app.config("realsense")) serial = (*realsense)["serial"].as_string(serial);
// shortcut: 부모 app.yaml 에서 받은 경로도 불러온 app.yaml 기준으로 푼다 — 부모 기준이 필요해지면 load 에서 경로를 고친다
class AppConfig {
 public:
  AppConfig() = default;  // 빈 설정
  static AppConfig load(const std::string& path, const std::string& base = {});  // 못 읽거나 맨 위가 맵이 아니면 std::runtime_error

  // configs.<name> 파일을 yaml::load 로 읽은 값 (부를 때마다 읽는다, extends 상속). 목록에 없으면 nullopt, 있는데 못 읽으면 예외
  [[nodiscard]] std::optional<Json> config(const std::string& name) const;
  [[nodiscard]] std::map<std::string, std::string> packages() const;  // 이름 → 경로 (값이 문자열이 아니면 예외)
  [[nodiscard]] std::string lang() const;                           // 글의 폴더. 안 적었으면 빈 글
  [[nodiscard]] const std::string& base() const { return base_; }  // 경로의 기준 폴더. 아무도 안 정했으면 빈 글 (파일마다 자기 프로젝트)
  [[nodiscard]] yaml::Paths paths() const { return {packages(), base_}; }  // 설정 파일을 읽을 때 함께 넘긴다
  // network.clients → PeerNetworkOptions::clients. 공개키가 잘못됐으면 예외
  [[nodiscard]] std::vector<net::PeerClient> clients() const;
  // network.servers → PeerNetworkOptions::servers (port 를 안 적으면 9000, public_key 는 security 를 켰으면 있어야 한다)
  [[nodiscard]] std::vector<net::PeerServer> servers() const;
  [[nodiscard]] std::optional<net::PeerFallback> fallback() const;  // network.fallback. 안 적었으면 nullopt
  [[nodiscard]] std::optional<net::PeerRelay> relay() const;        // network.relay. 안 적었으면 nullopt
  // network 절을 options 에: clients · servers · apps 는 뒤에 더하고 (options 에 이미 있는 주소의 서버는 공개키 · 이름 · 예비의 빈 것만 채운다), fallback · relay 는 적혀 있으면 바꾸고, secret_key_file 은 options.secret_key 가 비었을 때만 (명령줄의 --secret-key-file 이 먼저다)
  //   security: 명령줄의 --security (security_argument). 주면 파일보다 먼저다. 끄면 secret_key_file 을 읽지 않는다. 어디에도 말이 없으면 options.security 그대로 (비었으면 끔, 열쇠 · clients 가 있으면 App 이 뜰 때 오류)
  void add_network(net::PeerNetworkOptions& options, std::optional<bool> security = {}) const;
  // 문을 열지 않으면 (opens = false) 준 것으로 정하는 도구 (srf 명령 · viz) 의 것: 명령줄의 --security > 명령줄로 준 열쇠 (options 에 이미 있다) 가 있으면 켬 > 파일의 security > 파일에 열쇠가 있나.
  //   문을 열면 (--peer-port …) add_network 와 같다: 말이 없으면 끔, 열쇠 · clients 를 줬으면 오류. 어느 쪽이든 켠 채 꺼진 App 에 붙거나 그 반대면 붙지 않고 까닭을 로그에 적는다
  void add_tool_network(net::PeerNetworkOptions& options, bool opens, std::optional<bool> security = {}) const;
  [[nodiscard]] std::optional<bool> security() const;  // network.security. 안 적었으면 nullopt

 private:
  std::filesystem::path path_;
  std::string base_;
  Json root_;
};

// 설정 (yaml · json 맵) → 노드 파라미터: 중첩 맵은 점 이름 (matcher: {tracking_device: cpu} → "matcher.tracking_device").
//   bool · 문자열 · 정수 (소수점 아래가 없는 수 → int64, double 파라미터는 넓혀 받는다) · 실수 · 같은 종류의 리스트 (수가 섞이면 double 리스트).
//   null 은 건너뛴다. 빈 리스트 · 섞인 리스트 · 리스트 안의 맵은 std::runtime_error (어느 키인지 적는다)
[[nodiscard]] std::map<std::string, ParamValue> to_parameters(const Json& config);
// 파일 하나를 노드 파라미터로: to_parameters(yaml::load(path)) — extends 상속 포함. App 코드가 노드를 만들 때 넘긴다 (노드는 yaml 을 모른다)
[[nodiscard]] std::map<std::string, ParamValue> load_parameters(const std::string& path);

// URDF 의 메시 경로 → 파일 경로: package://<패키지>/<경로> → packages[<패키지>]/<경로>, file://x → x, 그 밖 (평범한 경로) → 그대로.
//   목록에 없는 패키지 · 경로가 없는 package:// 는 nullopt. 파일이 있는지는 보지 않는다 (packages 는 보통 AppConfig::packages() · Context::packages())
[[nodiscard]] std::optional<std::string> resolve_package_uri(const std::map<std::string, std::string>& packages, const std::string& uri);

}  // namespace srf_engine
