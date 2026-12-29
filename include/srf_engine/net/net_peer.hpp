#pragma once

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "srf_engine/net/keys.hpp"

namespace srf_engine {
class Context;
class Json;
}

namespace srf_engine::net {

// 피어 규격 번호. 프레임의 꼴이 바뀌면 올린다 — 다른 번호끼리는 붙지 않는다 (까닭과 역사: net_peer.cpp)
inline constexpr int kPeerProtocolVersion = 20;
// 이 App 에 붙을 수 있는 App: 그 이름 (PeerNetworkOptions::name) 이나 "/regex/" (이름 전체에 맞는 App 들) 하나 이상과, 그 App 의 공개키 ("mC4v…8Xs=", keys.hpp). 기계가 여럿이면 키도 여럿 — 그중 하나면 된다
struct PeerClient {
  std::vector<std::string> names;  // id ("이름#id") 는 안 된다: App 을 켤 때마다 바뀐다
  std::vector<std::string> public_keys;
};

// 어느 서버가 안 되면 그 자리에 대신 붙을 서버들 (예비) 과 언제 그럴지
struct PeerFallback {
  std::vector<std::string> servers;  // PeerNetworkOptions::servers 의 이름. 차례대로, 끝까지 안 되면 처음의 서버부터 다시
  struct When {
    struct Leave {  // 언제 떠나나
      double silent = 3.0;  // 초: 그 서버의 소식이 (닿지 않거나, 끊겼거나, 답이 없어) 이만큼 없으면. 1 이상
      struct Slow {
        double over = 0.0;     // 초: 왕복이 이것을 넘는 채로
        double lasting = 0.0;  // 초: 이만큼 이어지면 (설정의 for). 재어 보니 덜 걸리는 예비가 있을 때만 옮긴다
        bool operator==(const Slow&) const = default;
      };
      std::optional<Slow> slow;  // 없으면 느린 것은 보지 않는다
      bool operator==(const Leave&) const = default;
    } leave;
    double next = 3.0;  // 초: 언제 다음 서버로 — 하나에 이만큼 붙어 보고 (1 초마다 다시) 안 되면. 1 이상
    // 초: 언제 제자리로 (설정의 return) — 원래 서버가 이만큼 내내 살아 있으면 (leave.slow 를 적었으면 그 반보다 빨라야 한다). 없으면 옮긴 데에 머문다, return_server 로 시킬 때까지
    std::optional<double> return_after;
    bool operator==(const When&) const = default;
  } when;
  bool operator==(const PeerFallback&) const = default;
};

// 아는 서버 하나: 주소 "host:port" 와 그 서버의 공개키. 다른 App 이 거기 있으면 붙지 않는다. security 를 켰으면 꼭 있어야 한다
//   이름은 이 App 이 부르는 자리의 이름이다 (그 App 의 이름과 달라도 된다. 비면 주소): 예비가 대신 붙어도 자리는 그대로다
struct PeerServer {
  std::string address;
  std::string public_key;
  std::string name;
  bool connect = true;  // 뜰 때 붙는다. false = 주소만 안다 (예비로, 또는 connect_server 로 붙는다). 설정 파일은 connect: true 를 적은 것만 붙는다
  std::optional<PeerFallback> fallback;
  PeerServer() = default;
  PeerServer(std::string address_value, std::string public_key_value = {}) : address(std::move(address_value)), public_key(std::move(public_key_value)) {}  // NOLINT(google-explicit-constructor)
  PeerServer(const char* address_value) : address(address_value) {}                                                                                          // NOLINT(google-explicit-constructor)
};

// 이 App 에 붙은 App 들 사이를 잇는가, 무엇을 (PeerNetworkOptions::relay)
struct PeerRelay {
  bool enabled = false;
  struct Filter {
    std::vector<std::string> apps;
    std::vector<std::string> servers;
    bool all_servers = false;
    [[nodiscard]] bool any() const { return apps.empty() && servers.empty() && !all_servers; }
  } filter;
};

// 바로 붙지 않아도 (중계를 거쳐) 말을 걸 App 하나: 고르는 글 (parse_app) 과 그 App 의 공개키. regex 면 그 이름들을 대는 App 이 모두 이 열쇠의 주인이어야 한다
struct PeerApp {
  std::string app;
  std::string public_key;
};

// App/Context가 다른 SRF 프로세스와 토픽을 주고받기 위한 peer 설정.
//   - host 지정 + port=0: 임시 포트로 서버를 열고 port()로 실제 포트를 확인
//   - servers: 연결할 서버 목록 (끊기면 1초마다 재연결)
struct PeerNetworkOptions {
  std::string name = "srf";
  // 로컬 listen 주소. 비우면 이쪽으로 들어오는 연결은 받지 않는다.
  // 예: "0.0.0.0", "10.2.150.138"
  std::string host;
  std::uint16_t port = 0;  // host가 있을 때 listen 포트. 0이면 임시 포트.
  // 연결할 원격 SRF 서버 목록. "host:port" 또는 add_server(host, port, 그 서버의 공개키) 사용.
  std::vector<PeerServer> servers;

  // 원격에서 받은 토픽 이름을 로컬 이름으로 바꾼다.
  // 예: teleop Viz의 cmd_vel → 로봇의 cmd_vel_teleop
  std::map<std::string, std::string> receive_remap;

  // 원격 서비스를 불러 놓고 아무 기척이 없을 때 기다리는 끝 (초). 큰 요청 · 답이 (중계를 거쳐서라도) 가고 있는 동안은 세지 않는다: 그것이 멈춘 뒤부터 센다
  double rpc_timeout_sec = 5.0;

  // 이 App 이 안 되면 갈 곳: 이 App 에 붙어 온 App 들에게 알려 준다 (이름은 servers 의 것. 주소와 공개키도 함께 간다). 받은 App 은 자기 설정의 것보다 먼저 쓴다.
  //   양쪽이 security 를 켰을 때만 받는다: 아무나 보낸 주소로 옮겨 가지 않게
  std::optional<PeerFallback> fallback;

  // relay: 이 App 에 붙은 App 들 사이를 잇는가 (토픽 · 구독 · 서비스 · 액션). 기본 끔 — 잇는 App (srf app run router, 다른 App 이 붙는 viz) 만 켠다.
  //   끄면 이 App 은 연결된 peer 와만 직접 주고받는다 — 로봇 여러 대가 한 viz 에 붙을 때 viz 가 로봇끼리 명령 (cmd_vel 등) 을 넘기지 않게.
  //   꺼도 App 을 알아보는 정보 (srf/apps: 이름 · id · 토픽 목록 · 연결, 시계 차이) 는 늘 넘긴다 — 명령이 섞이는 것을 막는 것이지 목록을 숨기는 것이 아니다.
  // filter.apps: 이을 App 들 (origin.hpp 의 AppFilter 와 같은 글: "viz" · "viz#e2a643" · "#e2a643" · "/robot.*/"). 잘못된 글은 뜰 때 std::invalid_argument
  // filter.servers · all_servers: 이 App 이 붙어 간 서버 (자리의 이름 · 모든 자리). 예비로 바뀌면 그 자리에 지금 있는 App 이다
  //   apps 와 servers 가 다 비면 모두 잇는다.
  //   보낸 App 이나 받는 App 이 이 목록에 있을 때만 넘긴다: {"viz"} 면 로봇 ↔ viz 는 되고 로봇 ↔ 로봇은 막힌다 (새로 붙은 로봇도).
  //   바로 붙은 이웃이 아니라 처음 보낸 App · 마지막 받는 App 으로 본다 — 중계 App 이 여럿 이어져 있어도 같다. id 는 App 을 다시 켜면 바뀐다.
  PeerRelay relay;

  // 토픽 본문과 서비스의 요청 · 답을 연결 위에서 압축한다 (무손실 — 받는 쪽이 원본 바이트 그대로 풀어 구독자에게 준다). 0 = 끔, 1~ = zstd 레벨. 기본 1: 점 · 화소는 앞손질을 해서 zlib 5 보다 작고 10 배쯤 빠르다.
  //   JPEG 처럼 이미 눌린 것과 작아지지 않는 것은 그대로 보낸다. 끈 쪽과의 연결은 양쪽 다 압축하지 않는다 (hello 의 pack=none). 중계는 눌린 그대로 넘긴다.
  int compression_level = 1;
  std::size_t compression_min_size = 1024;  // 이보다 작은 본문 (토픽 · 서비스의 요청과 답) 은 압축하지 않는다 (바이트)

  // 보안. 켜면 모든 연결이 서로 열쇠로 확인하고, clients 에 적은 App 만 붙는다. 끄면 (기본) 같은 네트워크의 누구나 붙어 명령할 수 있다: 확인도 암호화도 하지 않고, 적혀 있는 열쇠 · clients 는 쓰지 않는다 (남겨 두었다가 다시 켤 수 있다).
  //   안 정하면 끔이다. 그런데 아래의 보안 칸을 하나라도 적었으면 (security_written) 뜰 때 · add_server 때 std::invalid_argument: 막은 줄 알고 여는 일이 없게, 켤지 끌지 적는다
  //   켠 App 과 끈 App 은 서로 붙지 않는다 — 저절로 낮추지 않는다
  std::optional<bool> security;
  bool in_file = false;  // 설정 파일에 보안 칸이 적혀 있다 — 값이 비었어도 (clients: []). AppConfig::add_network 가 켠다
  // 아래는 모두 security 를 켰을 때의 것이다.
  // 이 App 의 비밀키 (글 "secret_key:…" — read_secret_key_file · secret_key_argument). clients · servers · apps 가 하나라도 있으면 있어야 한다. 밖으로 나가지 않는다
  std::string secret_key;
  // 이 App 에 붙을 수 있는 App 들. 보안을 켜고 비우면 아무도 못 붙는다.
  //   - 목록에 있고 그 키를 가진 App 만 붙는다. 위에서부터 이름이 처음 맞는 줄 하나만 쓴다: 그 줄의 키가 아니면 거절이다.
  //   - 몇 번 중계를 거쳐 와도 그렇게 확인된 App 의 것만 처리한다 (토픽 · 구독 · 서비스 · 액션 · 파라미터). 구독자도 목록에 있어야 받는다.
  //   "/regex/" 줄의 키를 가진 App 은 그 줄에 맞는 어느 이름으로도 붙을 수 있다. 위의 줄에 가려 안 쓰이는 이름은 뜰 때 std::invalid_argument
  //   영상 · 점 구름 (Image · PointCloud2) 의 내용은 중계하는 App 이 바꿀 수 있다 (머리만 도장으로 지킨다, docs/peer-network.md)
  std::vector<PeerClient> clients;
  // 내가 말을 걸 App 들의 공개키 (중계 너머의 App 도). 바로 붙는 서버의 것은 servers 에 적으면 되고, 둘 다 걸리면 servers 가 먼저다.
  //   apps 끼리는 id 를 적은 것이 이름만 적은 것보다, 그다음은 먼저 적은 것이 이긴다. id 는 App 을 다시 켜면 바뀌니 이름을 적는 것이 보통이다
  std::vector<PeerApp> apps;
  // 확인한 연결을 암호화한다 (ChaCha20-Poly1305). 양쪽이 다르면 붙지 않는다 (조용히 낮추지 않는다). 중계하는 App 은 내용을 본다
  bool encrypt = true;

  // 메시지 하나의 상한 (압축을 푼 크기, 바이트). 넘는 것은 보내지 않고 오류 로그 · diagnostics "network/lost" 로 알린다. 받는 쪽도 이 상한으로 막는다 — 양쪽에서 같이 올린다.
  //   앱은 나누지 않는다: 지도의 면 · 스플랫 같은 수십 MB 도 메시지 하나로 내면 통신층이 나누고, 받는 쪽이 다 모아 콜백을 한 번 부른다. 받는 중인 것은 incoming()
  std::size_t max_message_size = 256u * 1024u * 1024u;

  // 큰 메시지가 명령을 막지 않게.
  //   fragment_threshold: 이 크기를 넘는 프레임은 64 KiB 조각으로 나눠 작은 프레임과 번갈아 보낸다 (0 = 끔 — 그래도 한 프레임의 상한 32 MiB 의 반을 넘으면 나눈다).
  //   socket_send_buffer: 커널 송신 버퍼 (0 = OS 기본/자동). 작을수록 이미 커널에 쌓인 큰 데이터 뒤에서
  //                       명령이 덜 기다린다. 빠른 유선/loopback에서는 OS 기본이 처리량에 유리하다.
  std::size_t fragment_threshold = 128 * 1024;
  std::size_t socket_send_buffer = 0;

  // 다른 App 의 시계가 내 것과 이만큼 (초) 넘게 어긋나면 clocks() 의 off · diagnostics "network/clock" WARN · viz 의 경고색.
  //   시계를 고치지는 않는다 — PC 들의 시계는 chrony 로 맞춘다 (docs/clock-sync.md)
  double clock_warn_sec = 0.05;

  // 자동 발견: 대기 중(host 지정)이면 1초마다 UDP로 이름·포트를 알린다 (srf app list, --server auto).
  bool announce = true;
  std::uint16_t discovery_port = 9099;

  // 이쪽이 말을 건 App 들 (servers · apps: 공개키로 확인했다) 과 토픽을 주고받을까. 기본 끔.
  //   끄면 "어느 App 의 것" 이라고 적은 구독 (net::app_named) 만 받고, 내 토픽은 clients 의 App 에게만 간다: 로봇이 붙어 간 서버가 cmd_vel 을 보내 로봇을 몰거나 카메라를 보지 못하게.
  //   스스로 붙어 가서 보고 시키는 App (viz · srf 명령 · 검출기) 이 켠다. 이 App 을 부르는 것 (서비스 · 액션 · 파라미터) 은 어느 쪽이든 clients 에 있어야 한다.
  bool trust_known_apps = false;

  void add_client(std::string client, std::string public_key) { clients.push_back({{std::move(client)}, {std::move(public_key)}}); }
  void add_app(std::string app, std::string public_key) { apps.push_back({std::move(app), std::move(public_key)}); }
  void add_server(std::string server_host, std::uint16_t server_port, std::string public_key = {}) {
    servers.emplace_back(std::move(server_host) + ":" + std::to_string(server_port), std::move(public_key));
  }

  // 보안 칸을 하나라도 적었나. 문을 열지 않고 붙기만 하는 도구 (srf 명령 · --peer-port 없는 viz) 는 이것으로 security 를 정한다: 적은 것이 없으면 끔
  [[nodiscard]] bool security_written() const {
    return in_file || !secret_key.empty() || !clients.empty() || !apps.empty() || std::any_of(servers.begin(), servers.end(), [](const PeerServer& server) { return !server.public_key.empty(); });
  }
  [[nodiscard]] bool security_on() const { return security.value_or(false); }
  [[nodiscard]] bool listen_enabled() const { return !host.empty(); }
  bool standby = false;  // 붙을 서버도 여는 문도 없이 켠다: 켜진 뒤에 add_server · listen 을 부르는 App (viz)
  [[nodiscard]] bool enabled() const { return listen_enabled() || !servers.empty() || standby; }
};

// 같은 네트워크에서 알림(비콘)을 보내는 SRF 앱. net::discover()가 돌려준다.
struct DiscoveredPeer {
  std::string name;
  std::string host;
  std::uint16_t port = 0;
  int version = 0;
  bool auth = false;  // 보안을 켰다: 목록 (clients) 의 App 만 받는다
  std::uint64_t id = 0;  // App id — 붙지 못하는 App (목록에 없음 · 규격이 다름) 도 "이름#id" 로 보이고, 붙어서 안 App 과 하나로 묶는다
};

// 지금 연결된 App (hello 로 알린 이름 · id, 연결 주소).
struct PeerInfo {
  std::string name;
  std::uint64_t id = 0;
  std::string endpoint;
};

// 조각으로 받고 있는 큰 메시지 (아직 구독자에게 가지 않았다). 크기는 선 위의 것 (압축된 채)
struct IncomingMessage {
  std::string topic;
  std::string app;       // 낸 App 의 이름
  std::uint64_t id = 0;  // 그 id
  std::size_t received = 0, total = 0;
};

// 다른 App 의 시계 (그 PC 의 시스템 시계) 가 내 것과 얼마나 다른가. 2 초마다 잰다 (ClockFilter). 거쳐서 닿는 App 은 연결마다의 차이를 더한다.
struct ClockOffset {
  std::string name;
  std::uint64_t id = 0;
  double offset = 0.0;       // 초. + = 그 App 의 시계가 앞선다
  double uncertainty = 0.0;  // 초. 참값은 offset ± 이 안에 있다
  int hops = 0;              // 0 = 직접 연결
  bool simulated = false;    // 시뮬 시간으로 도는 App: 차이를 매기지 않는다 (offset · uncertainty 는 0)
  bool off = false;          // 불확실도를 빼고도 clock_warn_sec 넘게 어긋났다
};
// "+1.23 s (±4 ms)" · "-12 ms (±0.3 ms)" · "simulated time": 로그 · 진단의 글, 화면은 simulated 를 보고 자기 말로 적는다
[[nodiscard]] std::string to_string(const ClockOffset& clock);

// 자기 소개 (srf/apps) 의 servers 하나 · relay.filter 를 사람이 읽는 글로 (srf app info · viz): "leader1 10.0.0.2:9000 → 10.0.0.3:9000 (leader2)" = 예비로 옮겼다, 괄호는 예비들 · "viz, servers"
[[nodiscard]] std::string server_text(const Json& server);
[[nodiscard]] std::string relay_filter_text(const Json& relay);

// seconds 동안 비콘을 모아 돌려준다 (중복 제거). 같은 기계의 앱도 찾는다.
[[nodiscard]] std::vector<DiscoveredPeer> discover(double seconds = 1.5, std::uint16_t port = 9099);

// 여러 SRF 프로세스 사이의 토픽 mesh.
// 로컬 TopicRegistry publish를 가로채 discover/subscribe된 peer에게 보내고,
// peer에서 온 토픽은 로컬 토픽으로 다시 발행한다 → 그 피어 말고 다른 피어에게는 중계된다 (사슬·별로 전체에 퍼진다).
// 고리(A–B–C–A)에서는 처음 발행자 ID·순번(origin, seq)으로 이미 본 프레임을 버려 한 번씩만 전달한다.
// 자세한 설명: documents/peer-network.md
//
// 서비스/액션/파라미터 RPC도 같은 연결 위에 올라간다. 서비스는 type-erased payload로
// 포워딩되고, 액션은 send_goal/cancel_goal 서비스 + /_action/event 이벤트로 전달된다.
class PeerNetwork {
 public:
  struct Impl;

  PeerNetwork(Context& context, PeerNetworkOptions options);
  ~PeerNetwork();

  PeerNetwork(const PeerNetwork&) = delete;
  PeerNetwork& operator=(const PeerNetwork&) = delete;

  void start();
  void shutdown();

  [[nodiscard]] bool running() const;
  [[nodiscard]] std::uint16_t port() const;
  [[nodiscard]] std::vector<std::string> peer_endpoints() const;
  // 연결된 App 의 이름 · id · 주소. 메시지 · 요청을 보낸 App 은 콜백 안에서 net::message_origin().
  [[nodiscard]] std::vector<PeerInfo> peers() const;

  // 닿는 App 들의 시계 차이 (아직 못 잰 App 은 없다). 이 App 이 시뮬 시간으로 돌면 비어 있다.
  [[nodiscard]] std::vector<ClockOffset> clocks() const;

  // 지금 조각으로 받고 있는 큰 메시지 (화면의 "받는 중 40 %"). 연결마다 하나까지
  [[nodiscard]] std::vector<IncomingMessage> incoming() const;

  // 켜진 채로 서버를 더하고 · 빼고 · 옮긴다. 실행 중에만이다: 설정 파일은 그대로라 App 을 다시 켜면 돌아간다. 다른 App 이 시키는 문은 nodes::AppNode.
  //   add · move 는 서로 확인하고 붙을 때까지 (3 초까지) 기다린다. 못 붙으면 넣지 않고 까닭을 던진다 (std::exception: 닿지 않음 · 열쇠가 다름 · 받아 주지 않음 · 시간 초과 · 이미 있음 …)
  //   move 는 서버가 하나일 때만: 새 서버에 붙은 뒤에 옛 서버를 끊고, 못 붙으면 옛 서버를 그대로 둔다. 옮긴 뒤 새 서버가 끊겨도 옛 서버로 돌아가지 않는다
  //   이름이 있는 서버 (설정의 servers): connect = false 로 더하면 주소만 적어 둔다. connect · disconnect 는 적어 둔 것에 붙고 떨어진다 (적어 둔 것은 남는다)
  void add_server(const PeerServer& server);
  void remove_server(const std::string& server);  // 이름이나 "host:port". 끊고 다시 붙지 않고, 적어 둔 것도 지운다
  void move_server(const PeerServer& server);     // 자리의 이름과 예비는 그대로, 주소만 바뀐다
  void connect_server(const std::string& name);
  void disconnect_server(const std::string& name);
  void return_server(const std::string& name);  // 예비로 옮겨 간 자리를 지금 원래 서버로. 못 붙으면 있던 데에 그대로
  // 그 서버의 예비를 바꾼다 (nullopt = 없앤다). 이름이 비면 이 App 의 것 (PeerNetworkOptions::fallback): 붙어 온 App 들에게 바로 알린다
  void set_fallback(const std::string& name, const std::optional<PeerFallback>& fallback);
  void set_relay(const PeerRelay& relay);
  // 켜진 채로 문을 연다 (port 0 = OS 가 고른다, port() 로 안다): 그때부터 다른 App 이 이 App 에 붙어 올 수 있다. 이미 열려 있으면 그대로 둔다. 같은 네트워크에 알리지는 (announce) 않는다. 못 열면 std::exception
  void listen(const std::string& host, std::uint16_t port = 0);
  [[nodiscard]] bool security() const;  // PeerNetworkOptions::security
  [[nodiscard]] std::string public_key() const;  // 이 App 의 공개키 (보안을 켰을 때만, 아니면 빈 글): 상대의 network.clients 에 적을 것

  // 네트워크에서 받은 토픽을 로컬로 발행하는 중인지 (재브로드캐스트 방지).
  [[nodiscard]] static bool receiving();

  // 원격 피어가 알린 토픽 → 타입 이름 (예: "scan" → "sensor_msgs/LaserScan"). 연결할 때 받고,
  // request_remote_topics()로 다시 요청하면 잠시 뒤 갱신된다 (srf topic list, srf bag record -a).
  [[nodiscard]] std::map<std::string, std::string> remote_topics() const;
  void request_remote_topics();

  // 원격 피어가 광고한 서비스 이름 (디버깅/진단용).
  [[nodiscard]] std::vector<std::string> remote_services() const;

  // 중계 고리에서 다른 길로 다시 온 토픽 프레임 수 (버렸다). 고리가 없으면 0, 있으면 늘지만 끝없이 늘지는 않는다.
  [[nodiscard]] std::uint64_t duplicates_dropped() const;
  // 이 App 의 id (= Context::id(), 토픽 프레임의 origin)
  [[nodiscard]] std::uint64_t origin_id() const;

 private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace srf_engine::net
