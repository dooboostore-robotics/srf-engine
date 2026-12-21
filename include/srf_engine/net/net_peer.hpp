#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace srf_engine {
class Context;
}

namespace srf_engine::net {

// App/Context가 다른 SRF 프로세스와 토픽을 주고받기 위한 peer 설정.
//   - host 지정 + port=0: 임시 포트로 서버를 열고 port()로 실제 포트를 확인
//   - servers: 연결할 "host:port" 목록 (끊기면 1초마다 재연결)
struct PeerNetworkOptions {
  std::string name = "srf";
  // 로컬 listen 주소. 비우면 이쪽으로 들어오는 연결은 받지 않는다.
  // 예: "0.0.0.0", "10.2.150.138"
  std::string host;
  std::uint16_t port = 0;  // host가 있을 때 listen 포트. 0이면 임시 포트.
  // 연결할 원격 SRF 서버 목록. "host:port" 또는 add_server(host, port) 사용.
  std::vector<std::string> servers;

  // 원격에서 받은 토픽 이름을 로컬 이름으로 바꾼다.
  // 예: teleop Viz의 cmd_vel → 로봇의 cmd_vel_teleop
  std::map<std::string, std::string> receive_remap;

  // 원격 서비스 호출 타임아웃 (초).
  double rpc_timeout_sec = 5.0;

  // 받은 토픽을 다른 peer 에게 중계하고 (그쪽의 구독도 이어 알린다) 서로 닿게 하는가. 기본 켬.
  //   끄면 이 App 은 연결된 peer 와만 직접 주고받는다 — 로봇 여러 대가 한 viz 에 붙을 때 viz 가 로봇끼리 토픽 (cmd_vel 등) 을 넘기지 않게.
  bool relay = true;

  // 토픽 본문을 연결 위에서 zlib 으로 압축한다 (무손실 — 받는 쪽이 원본 바이트 그대로 풀어 구독자에게 준다). 0 = 끔, 1~9 = zlib 레벨 (1 이 빠르고 9 가 더 작다). 기본 5 — 시뮬레이터 실제 토픽 측정: 5 와 9 는 크기가 거의 같고 9 는 느리다 (2D 지도 1.7 → 15.5 ms).
  //   느린 링크 (Wi-Fi · 원격) 에서 큰 토픽 (지도 · 포인트클라우드 · depth) 이득이다. 빠른 유선 · loopback 에서는 CPU 만 먹는다.
  //   압축해도 작아지지 않는 프레임은 그대로 보낸다. 상대가 이 방식을 풀 줄 모르거나 (hello 의 pack 목록에 없다) 끈 (0 → pack=none) 쪽에는 압축하지 않는다 — 0 은 그 연결에서 양쪽 모두 zlib 을 안 탄다.
  int compression_level = 5;
  // 방식의 옵션들 (방식마다 다르다; zlib): 전략 (0 기본 · 1 filtered · 2 huffman_only · 3 rle · 4 fixed — 점 · 격자처럼 반복이 많은 자료는 3 이 빠를 수 있다) · 메모리 레벨 (1~9, 클수록 빠르고 더 쓴다)
  int compression_strategy = 0;
  int compression_mem_level = 8;
  std::string compression = "zlib";  // 압축 방식 (지금은 zlib 뿐). 프레임마다 방식 번호가 들어가고 hello 에서 서로 지원하는 방식을 알려 맞춘다 (compression_level 0 이면 pack=none)
  std::size_t compression_min_size = 1024;  // 이보다 작은 본문은 압축하지 않는다 (바이트)

  // 접근 토큰 (선택). 비우면 인증 없이 붙는다. 설정하면 같은 토큰을 가진 피어만 붙는다
  // (HMAC-SHA256 챌린지-응답이라 토큰 자체는 네트워크로 나가지 않는다). 통신 내용을 암호화하지는 않는다.
  std::string token;

  // 큰 메시지가 명령을 막지 않게 (느린 링크용 조절값, 기본은 둘 다 끔).
  //   둘은 같이 켠다: 조각만 켜면 이득 없이 큰 메시지 왕복만 느려진다 (리눅스 1 MiB RTT 1.7 → 2.5 ms).
  //   예: fragment_threshold = 128 * 1024, socket_send_buffer = 128 * 1024
  //   fragment_threshold: 이 크기를 넘는 프레임은 64 KiB 조각으로 나눠 작은 프레임과 번갈아 보낸다 (0 = 끔).
  //   socket_send_buffer: 커널 송신 버퍼 (0 = OS 기본/자동). 작을수록 이미 커널에 쌓인 큰 데이터 뒤에서
  //                       명령이 덜 기다린다. 빠른 유선/loopback에서는 OS 기본이 처리량에 유리하다.
  std::size_t fragment_threshold = 0;
  std::size_t socket_send_buffer = 0;

  // 자동 발견: 대기 중(host 지정)이면 1초마다 UDP로 이름·포트를 알린다 (srf discover, --robot auto).
  bool announce = true;
  std::uint16_t discovery_port = 9099;

  void add_server(std::string server_host, std::uint16_t server_port) {
    servers.push_back(std::move(server_host) + ":" + std::to_string(server_port));
  }

  [[nodiscard]] bool listen_enabled() const { return !host.empty(); }
  [[nodiscard]] bool enabled() const { return listen_enabled() || !servers.empty(); }
};

// 같은 네트워크에서 알림(비콘)을 보내는 SRF 앱. net::discover()가 돌려준다.
struct DiscoveredPeer {
  std::string name;
  std::string host;
  std::uint16_t port = 0;
  int version = 0;
  bool auth = false;  // 토큰이 필요하다
};

// 지금 연결된 App (hello 로 알린 이름 · id, 연결 주소).
struct PeerInfo {
  std::string name;
  std::uint64_t id = 0;
  std::string endpoint;
};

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
