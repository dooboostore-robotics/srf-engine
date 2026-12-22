#pragma once

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine {

// App 설정 파일 (보통 <App 폴더>/configs/app.yaml) — App 코드가 직접 load 한다 (엔진이 몰래 읽지 않는다). 설정 파일 목록이다:
//   extends: ../base/app.yaml               (yaml::load 의 상속)
//   configs: {realsense: realsense.yaml}    이름 → 파일 (app.yaml 기준 상대 경로)
//   packages: {<이름>: <경로>}               package:// 풀기용 (상대 경로는 app.yaml 기준)
//   network:                                 토큰은 파일로만 (값을 직접 적으면 load 가 오류로 알린다). 상대 경로는 app.yaml 기준
//     token_file: ../secrets/token           이 App 에 붙어 오려면 알아야 하는 토큰
//     servers:                               이 App 이 붙을 서버들과 그 서버의 토큰
//       - {host: 192.168.0.10, port: 9100, token_file: ../secrets/viz.token}
// 노드에 자동으로 넣지 않는다 — App 코드가 config() 에서 값을 꺼내 자기 노드에 넘긴다.
//   auto app = srf_engine::AppConfig::load(path);
//   if (const auto realsense = app.config("realsense")) serial = (*realsense)["serial"].as_string(serial);
// shortcut: 부모 app.yaml 에서 받은 경로도 불러온 app.yaml 기준으로 푼다 — 부모 기준이 필요해지면 load 에서 경로를 고친다
class AppConfig {
 public:
  AppConfig() = default;  // 빈 설정
  static AppConfig load(const std::string& path);  // 못 읽거나 맨 위가 맵이 아니면 std::runtime_error

  // configs.<name> 파일을 yaml::load 로 읽은 값 (부를 때마다 읽는다, extends 상속). 목록에 없으면 nullopt, 있는데 못 읽으면 예외
  [[nodiscard]] std::optional<Json> config(const std::string& name) const;
  [[nodiscard]] std::map<std::string, std::string> packages() const;  // 이름 → 경로 (값이 문자열이 아니면 예외)
  // network.token_file 의 토큰 → PeerNetworkOptions::token. 안 적었으면 "" (인증 없음), 적었는데 못 읽거나 비었으면 예외
  [[nodiscard]] std::string token() const;
  // network.servers → PeerNetworkOptions::servers (port 를 안 적으면 9000, token_file 을 안 적으면 인증 없이 붙는다)
  [[nodiscard]] std::vector<net::PeerServer> servers() const;
  // 위 둘을 options 에: token 은 비어 있을 때만 (명령줄이 이긴다), servers 는 뒤에 더한다
  void add_network(net::PeerNetworkOptions& options) const;

 private:
  std::filesystem::path path_;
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
