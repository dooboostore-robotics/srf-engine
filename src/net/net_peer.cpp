#include "srf_engine/util/hash.hpp"
#include "srf_engine/net/net_peer.hpp"

#include "srf_engine/log/log.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <random>
#include <mutex>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/net/topic_detail.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/net/clock_filter.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/json.hpp"
#include "pack.hpp"
#include "session.hpp"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace srf_engine::net {

namespace {

// 피어 토픽 프레임. payload = [u16 depth (0 = KEEP_ALL)][u8 durability][u64 origin][u32 seq][f64 sent][f64 lifespan][f64 deadline][메시지].
//   sent: 처음 발행한 App 의 시각 (Context::now — 받는 쪽이 시계 차이로 고쳐 나이를 잰다). lifespan · deadline: 발행자의 QoS (초, 0 = 없음)
//   depth·durability: 발행자의 QoS를 그대로 실어 보내, 받는 쪽이 토픽 이름으로 QoS를 추측하지 않게 한다.
//   origin·seq: 처음 발행한 프로세스(PeerNetwork)의 무작위 ID와 그 안의 순번. 받은 토픽은 다른 피어에게
//     중계되므로(사슬·별 구성에서 전체로 퍼진다) 고리(A–B–C–A)에서 같은 메시지가 계속 돌 수 있다 →
//     이미 본 (origin, seq)와 자기 origin 이 되돌아온 것은 버린다. 중계할 때는 원래 origin·seq 를 그대로.
constexpr std::uint8_t kPeerTopic = kFramePeerTopic;
constexpr std::uint8_t kPeerTopicPacked = kFramePeerTopicPacked;
constexpr std::size_t kSeenPerOrigin = 4096;  // origin 마다 기억하는 최근 순번 수 (그보다 늦게 도는 중복은 없다고 본다)
constexpr std::uint8_t kPeerControl = kFramePeerControl;
// 피어 프로토콜 버전. 프레임 형식이 바뀌면 올린다. 다르면 연결 직후 분명한 오류와 함께 끊는다.
// (1: 버전 없던 시절, 2: QoS 헤더 + hello/토큰 핸드셰이크)
// v3: 토큰 인증을 HMAC-SHA256(토큰, nonce) + 상수 시간 비교로 (v2: SHA-256(토큰+nonce), 문자열 비교)
// v4: 피어 토픽에 origin·seq (중계 고리에서 중복·무한 순환을 막는다)
// v5: 중계 — 구독을 다른 peer 에게 이어 알리고 (A ← B ← C 에서 C 의 구독이 A 까지), 서비스 광고에 거리, 액션 이벤트에 origin·seq
// v6: 토큰 응답에 역할 (accept/connect — 같은 nonce 를 되돌려 보내는 반사 공격 막기), 구독 광고에 거리, RPC 봉투에 거친 수
// v8: __links (App 연결 지도 — 닿지 않게 된 App 의 latched 값 지우기), latched · KEEP_LAST 를 App 마다
// v9: __ping · __pong 에 시스템 시계의 네 시각 (시계 차이), __clocks (거쳐 닿는 App 들의 시계 차이)
// v10: 피어 토픽 헤더에 보낸 시각 · lifespan · deadline
// v11: 알림 (비콘) 에 App id. 구독 광고에 구독한 App, RPC 봉투에 부른 App, 특정 App 에게 보낸 토픽을 그 App 까지 중계 (relay)
// v12: 토큰을 바로 쓰지 않고 쓰임마다 다른 키로 갈라 쓴다. 붙어 온 쪽이 먼저 토큰을 안다는 것을 보인다
//   · 토큰 있는 App 과 끝에서 끝까지 확인하는 세션 (session.hpp). 받는 App 을 적은 토픽은 "토픽\\0" 뒤에 App 마다 id 와 도장
// v13: 본문 압축이 zlib 에서 앞손질 + zstd 로 (pack.hpp). 중계는 풀지 않고 넘긴다. depth 를 따로 누르지 않는다
// v14: 토픽 머리 끝에 낸 노드의 번호 (u32). 번호의 이름 · 클래스는 __nodes 로 한 번
// v15: SaveMap 의 답에 message (지도는 저장했지만 빠진 것의 까닭)
// v16: RPC 의 "아직 가는 중" 알림 (kRpcProgress), RPC 본문의 압축 (봉투의 packed 칸), 지도 파일 · 재구성 메시를 한 번에 받는 서비스
// v17: 토큰 대신 App 마다 열쇠 한 쌍 (keys.hpp, Noise_IK). 받는 App 이 이름과 공개키를 적어 두고 (clients), 붙는 App 도 상대의 공개키를 안다. 키로 확인한 연결은 암호화한다. 영상 · 점 구름의 머리에도 도장
// v18: 서비스를 부른 노드 (RPC 봉투), 서비스가 불린 것을 알리는 토픽 <서비스>/_service_event (Kind::ServiceEvent)
// v19: 노드 id (__nodes · RPC 봉투), 고른 노드에게만 보내기 (토픽 뒤의 "\1글", RPC 봉투의 to), 공개키를 앞말 없이 base64 만
//   (번호는 그대로) __fallback: 붙어 온 App 에게 이 App 이 안 되면 갈 서버를 알린다. 모르는 App 은 흘려 넘긴다
// v20: 구독 광고 (__subscribe · 세션 안의 목록) 의 줄 끝에 그 구독이 받을 App (wire_text). 맞지 않는 App 은 보내지 않는다
//   지금 값은 kPeerProtocolVersion (net_peer.hpp)
constexpr int kMaxHops = 8;  // 이보다 먼 구독 · 서비스는 광고하지 않고, RPC 는 이만큼 넘게 중계하지 않는다 (고리에서 사라진 것이 계속 돌지 않게)
constexpr std::size_t kMaxPendingPerHost = 4;  // 한 주소에서 핸드셰이크 중인 연결 상한 (한 곳이 전체 상한을 다 쥐지 않게)
constexpr auto kSeenIdle = std::chrono::seconds(60);
constexpr std::size_t kMaxKnownTopics = 16384;  // 다른 App 들이 알린 토픽 이름 · 중계하며 기억하는 latched 토픽 (연결마다)
constexpr std::size_t kMaxKnownApps = 4096;  // 이름표 상한 (인증된 peer 라도 끝없이 늘리지 못하게)
constexpr const char* kGraphServicePrefix = "srf/apps/";  // + 앱 id (16 진수, 이름은 겹칠 수 있다) — srf app graph 가 부르는 App 몫 (전부)
constexpr const char* kSessionTopic = "srf/session";       // 모든 App 이 구독 광고에 싣는 이름 (내는 토픽은 아니다): 이 App 에게 가는, 중계가 허락하는 길
constexpr const char* kLockedTopic = "srf/session/locked";  // clients 를 둔 App 이 같이 싣는 이름: 목록에 없는 App 이 왜 조용한지 알려 주려고 (이것을 믿고 무엇을 허락하지는 않는다)
constexpr const char* kAppsTopic = "srf/apps";           // App 마다 kAppsEvery 마다 내는 자기 소개 (가볍게: 토픽 · 서비스 목록 빼고) — 살아 있는지
constexpr auto kAppsEvery = std::chrono::seconds(2);  // 이만큼 조용한 origin 의 중복 기록은 지운다 (앱을 다시 켜면 새 origin)
// 피어 하나의 보내기 큐 상한. 넘치면 KEEP_LAST 토픽 프레임부터 버리고,
// 버릴 수 없는 프레임(KEEP_ALL 토픽, RPC, 제어)은 자리가 날 때까지 발행자를 잠깐 기다리게 한다.
constexpr std::size_t kMaxQueue = 4096;
constexpr std::size_t kMaxQueueBytes = 64u * 1024u * 1024u;
constexpr std::size_t kMaxControlBytes = 16u * 1024u * 1024u;  // 밀린 제어 프레임: 이만큼 (또는 kMaxQueue 개) 밀리면 읽지 않는 상대다
// 핸드셰이크 전 연결 막기 (붙어 놓고 아무것도 안 하는 연결이 스레드 · 메모리를 쥐지 않게). 확인하지 않는 App 은 hello 한 번에 ready 라 걸리지 않는다
constexpr std::uint32_t kMaxHandshakeFrame = 4096;            // 인증 전 프레임 상한 (hello · auth 는 수백 바이트)
constexpr auto kHandshakeTimeout = std::chrono::seconds(5);   // 이 안에 ready 가 안 되면 끊는다
constexpr std::size_t kMaxPendingPeers = 16;                  // 핸드셰이크 중인 들어온 연결 수 상한
constexpr auto kBackpressureTimeout = std::chrono::seconds(2);
constexpr std::size_t kWriteBatch = 256;
// 줄에서 한 번에 꺼내는 양과, 커널이 아직 내보내지 않은 채 쥐는 양 (TCP_NOTSENT_LOWAT): 꺼낸 것은 늦어도 버리거나 새것으로 바꿀 수 없으니 작게 둔다
constexpr std::size_t kWriteTurn = 16u * 1024u;
constexpr int kUnsent = 32 * 1024;
constexpr auto kProgressEvery = std::chrono::milliseconds(200);  // 큰 RPC 가 가는 동안 기다리는 쪽에 알리는 간격 (rpc_timeout_sec 보다 훨씬 짧게)
constexpr std::size_t kAlwaysFragment = kMaxFrame / 2;  // fragment_threshold 를 꺼도 이보다 크면 조각으로 (프레임 하나의 상한을 넘지 않게)
// 큰 프레임(PeerNetworkOptions::fragment_threshold 초과)은 32 KiB 조각으로 나눠, 작은 줄이 빌 때 (아니면 작은 것이 kSmallPerFragment 개나 kSmallBytesPerFragment 나갈 때마다) 하나씩 보낸다.
// 그래서 1 MiB 이미지를 보내는 중에도 명령(cmd_vel 등)은 조각 하나만큼만 기다린다.
constexpr std::uint8_t kPeerFragment = kFramePeerFragment;
constexpr std::size_t kFragmentSize = 32u * 1024u;
constexpr std::size_t kSmallPerFragment = 128, kSmallBytesPerFragment = 128u * 1024u;  // 바이트도 센다: 작은 줄에는 큰 것보다 조금 작은 카메라 영상도 선다
// 큐가 비어 있으면 이 크기 이하 프레임은 발행 스레드가 논블로킹으로 직접 보낸다 (쓰기 스레드를 깨우는 지연 제거).
constexpr std::size_t kDirectWriteMax = 64u * 1024u;
// 직전 직접 쓰기 후 이 시간 안에 다음 프레임이 오면 몰아 보내는 중이다: 큐에 넣어 쓰기 스레드가 묶어 보내게 한다.
constexpr auto kDirectWriteGap = std::chrono::microseconds(20);

bool peer_debug() {
  static const bool enabled = std::getenv("SRF_PEER_DEBUG") != nullptr;
  return enabled;
}

// peer에서 받은 프레임을 로컬에 publish할 때, 그 publish에서 파생된 응답(상태/목록)이
// peer로 다시 나가지 못하게 막던 문제를 고친다. 이제 "원래 보낸 peer"에게만 되돌려 보내지 않는다.
thread_local const void* t_origin_peer = nullptr;
thread_local std::string t_origin_topic;
// 지금 로컬로 다시 발행하는 피어 토픽의 처음 발행자·순번 (중계할 때 그대로 싣는다)
// 처음 발행자 id 는 net::detail::receiving_origin() (thread_local) — 구독 큐도 이 값을 메시지와 같이 담는다 (net::message_origin)
thread_local std::uint32_t t_origin_seq = 0;

struct ReceiveGuard {
  ReceiveGuard(const void* peer, std::string topic, std::uint64_t origin = 0, std::uint32_t seq = 0, const detail::NodeName* node = nullptr, AppFilter to = {})
      : previous_peer(t_origin_peer), previous_topic(t_origin_topic), previous_id(detail::receiving_origin()), previous_seq(t_origin_seq), previous_node(detail::receiving_node()), previous_to(std::exchange(detail::receiving_to(), std::move(to))) {
    t_origin_peer = peer;
    t_origin_topic = std::move(topic);
    detail::receiving_origin() = origin;
    detail::receiving_node() = node;
    t_origin_seq = seq;
  }
  ~ReceiveGuard() {
    t_origin_peer = previous_peer;
    t_origin_topic = previous_topic;
    detail::receiving_origin() = previous_id;
    detail::receiving_node() = previous_node;
    detail::receiving_to() = std::move(previous_to);
    t_origin_seq = previous_seq;
  }
  const void* previous_peer;
  std::string previous_topic;
  std::uint64_t previous_id;
  std::uint32_t previous_seq;
  const detail::NodeName* previous_node;
  AppFilter previous_to;
};

std::string endpoint_text(const std::string& host, std::uint16_t port) {
  return host + ":" + std::to_string(port);
}
// inet_ntoa 는 macOS 에서 모든 스레드가 버퍼 하나를 같이 써서 글자가 섞인다
std::string host_text(const in_addr& address) {
  char out[INET_ADDRSTRLEN] = {};
  (void)::inet_ntop(AF_INET, &address, out, sizeof(out));
  return out;
}

bool parse_endpoint(const std::string& text, std::string& host, std::uint16_t& port) {
  const std::size_t colon = text.rfind(':');
  if (colon == std::string::npos) {
    host = text;
    port = 9000;
    return !host.empty();
  }
  host = text.substr(0, colon);
  try {
    const int value = std::stoi(text.substr(colon + 1));
    if (value <= 0 || value > 65535) {
      return false;
    }
    port = static_cast<std::uint16_t>(value);
  } catch (...) {
    return false;
  }
  return !host.empty();
}

// 붙지 못한 까닭 (add_server · move_server 가 부른 쪽에 주는 짧은 갈래 — 자세한 것은 로그에)
constexpr const char* kUnreachable = "닿지 않음 (주소 · 포트에 듣는 App 이 없다)";
constexpr const char* kOtherKey = "열쇠가 다름 (그 서버의 공개키가 준 것과 다르다)";
constexpr const char* kRefused = "받아 주지 않음 (그 서버의 network.clients · security · encrypt 와 srf 버전을 본다)";
constexpr const char* kItself = "자기 자신이다";
constexpr const char* kTimedOut = "시간 초과";
constexpr auto kAttachTimeout = std::chrono::seconds(3);  // 부르는 쪽의 rpc_timeout_sec (5 초) 보다 짧게: 까닭이 답으로 간다

// stop 이 참이 되면 그만둔다 (닿지 않는 주소는 OS 가 몇 분을 기다린다). shortcut: 이름 찾기 (getaddrinfo) 는 못 끊는다, DNS 가 느린 곳에서 빼기 · 끄기가 늦으면 주소로 적거나 getaddrinfo_a 로
int connect_to(const std::string& host, std::uint16_t port, const std::function<bool()>& stop) {
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* result = nullptr;
  const std::string service = std::to_string(port);
  if (::getaddrinfo(host.c_str(), service.c_str(), &hints, &result) != 0) {
    return -1;
  }
  int fd = -1;
  for (addrinfo* entry = result; entry != nullptr; entry = entry->ai_next) {
    fd = ::socket(entry->ai_family, entry->ai_socktype, entry->ai_protocol);
    if (fd < 0) {
      continue;
    }
    const int flags = ::fcntl(fd, F_GETFL, 0);
    (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int error = ::connect(fd, entry->ai_addr, entry->ai_addrlen) == 0 ? 0 : errno;
    while (error == EINPROGRESS && !stop()) {
      pollfd waiting{fd, POLLOUT, 0};
      if (::poll(&waiting, 1, 100) <= 0) continue;
      socklen_t size = sizeof(error);
      if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size) != 0) error = errno;
    }
    if (error == 0) {
      (void)::fcntl(fd, F_SETFL, flags);
      break;
    }
    ::close(fd);
    fd = -1;
  }
  ::freeaddrinfo(result);
  return fd;
}

// 이 PC 안에서 듣는 모두에게 가는 주소. macOS 의 lo0 은 127.255.255.255 를 버린다: 거기서는 lo0 안의 멀티캐스트 무리
#ifdef __APPLE__
constexpr std::uint32_t kThisPc = 0xefff4d63;  // 239.255.77.99
#else
constexpr std::uint32_t kThisPc = 0x7fffffff;
#endif

void configure_socket(int fd) {
  int enabled = 1;
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
  timeval timeout{};
  timeout.tv_sec = 1;
  (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  // 상대가 전원째 꺼지면 FIN 이 안 와 recv 가 영영 기다린다 (viz 가 "robot connected" 로 남았다, 2026-12-09) — 2 s 조용하면 1 s 마다 3 번 물어 끊는다
  (void)::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &enabled, sizeof(enabled));
#ifdef TCP_NOTSENT_LOWAT  // 커널이 아직 내보내지 않은 것을 이만큼만 쌓게 한다: 없으면 큰 메시지의 조각이 몇 MB 먼저 들어가 cmd_vel 이 느린 Wi-Fi 에서 그 뒤에 선다 (전송 중인 양은 묶지 않아 빠른 연결의 속도는 그대로다)
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NOTSENT_LOWAT, &kUnsent, sizeof(kUnsent));
#endif
  int idle = 2, interval = 1, count = 3;
#ifdef TCP_KEEPIDLE  // 리눅스
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
#else                // macOS: 같은 뜻의 이름이 TCP_KEEPALIVE
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPALIVE, &idle, sizeof(idle));
#endif
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
  unsigned int unacked_ms = 10000;  // 보낸 것이 10 s 넘게 확인 안 되면 끊는다 (keepalive 는 보낼 것이 쌓여 있으면 안 돈다)
#ifdef TCP_USER_TIMEOUT  // 리눅스
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &unacked_ms, sizeof(unacked_ms));
#else                    // macOS: 재전송이 이 초만큼 확인 안 되면 끊는다 (TCP_RXT_CONNDROPTIME, 초 단위)
  int unacked_s = static_cast<int>(unacked_ms / 1000);
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_RXT_CONNDROPTIME, &unacked_s, sizeof(unacked_s));
#endif
}

std::vector<std::string> split(const std::string& text, char separator) {
  std::vector<std::string> parts;
  for (std::size_t from = 0; from <= text.size();) {
    const std::size_t end = std::min(text.find(separator, from), text.size());
    if (end > from) parts.push_back(text.substr(from, end - from));
    from = end + 1;
  }
  return parts;
}

std::vector<std::string> split_lines(const std::string& text) {
  std::vector<std::string> lines;
  std::stringstream stream(text);
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      lines.push_back(line);
    }
  }
  return lines;
}

std::string join_lines(const std::vector<std::string>& lines) {
  std::string out;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    if (index != 0) {
      out.push_back('\n');
    }
    out += lines[index];
  }
  return out;
}

void write_qos(RpcWriter& writer, QoS qos, std::uint64_t origin, std::uint32_t seq, double sent, std::uint32_t node) {
  const std::size_t depth = qos.depth.value_or(0);
  writer.u16(static_cast<std::uint16_t>(depth > 0xFFFFu ? 0xFFFFu : depth));
  writer.u8(qos.latched() ? 1U : 0U);
  writer.u32(static_cast<std::uint32_t>(origin & 0xFFFFFFFFu));
  writer.u32(static_cast<std::uint32_t>(origin >> 32));
  writer.u32(seq);
  writer.f64(sent);
  writer.f64(qos.lifespan);
  writer.f64(qos.deadline);
  writer.u32(node);
}

// 헤더의 origin·seq (little endian, write_qos 와 같은 순서)
std::pair<std::uint64_t, std::uint32_t> read_origin(const Frame& frame) {
  const auto u32 = [&](std::size_t at) {
    std::uint32_t value = 0;
    for (int i = 0; i < 4; ++i) value |= static_cast<std::uint32_t>(frame.payload[at + static_cast<std::size_t>(i)]) << (8 * i);
    return value;
  };
  return {static_cast<std::uint64_t>(u32(3)) | (static_cast<std::uint64_t>(u32(7)) << 32), u32(11)};
}

QoS read_qos(const Frame& frame) {
  RpcReader reader(frame.payload);
  const std::uint16_t depth = reader.u16();
  const bool latched = reader.u8() != 0;
  QoS qos{depth == 0 ? std::nullopt : std::optional<std::size_t>(depth), latched ? Durability::TransientLocal : Durability::Volatile};
  (void)reader.u32(), (void)reader.u32(), (void)reader.u32();  // origin · seq (read_origin)
  (void)reader.f64();                                          // sent (read_sent)
  const auto seconds = [](double value) { return std::isfinite(value) && value > 0.0 ? value : 0.0; };
  qos.lifespan = seconds(reader.f64());
  qos.deadline = seconds(reader.f64());
  return qos;
}

double read_sent(const Frame& frame) {
  RpcReader reader(frame.payload.data() + 15, sizeof(double));
  return reader.f64();
}

// 낸 노드의 번호 (보낸 App 이 붙인 것 — __nodes). 0 = 노드 없이 냈다
// 광고 (__subscribe · __services) 한 줄의 거리. 0 은 알린 App 자신의 것 (own) 뿐이고 이어 알린 것은 1 부터다: 그래서 바로 붙은 App 이 늘 먼저다 —
//   음수나 "내가 그 App 이다" 로 남의 토픽 · 서비스가 가는 길을 가로채지 못하게, 아니면 그 줄을 버린다
std::optional<int> read_hops(std::string_view text, bool own) {
  int hops = -1;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), hops);
  if (error != std::errc{} || end != text.data() + text.size() || hops > kMaxHops || (own ? hops != 0 : hops < 1)) return std::nullopt;
  return hops;
}

std::uint32_t read_node(const Frame& frame) {
  RpcReader reader(frame.payload.data() + kQosHeaderSize - sizeof(std::uint32_t), sizeof(std::uint32_t));
  return reader.u32();
}

bool is_topic(const Frame& frame) { return (frame.type == kPeerTopic || frame.type == kPeerTopicPacked) && frame.payload.size() >= kQosHeaderSize; }

// 보내기 큐에 같은 토픽을 몇 개까지 둘지 = 발행자 depth (KEEP_LAST). 0이면 제한 없음.
std::size_t queue_keep(const Frame& frame) {
  if (!is_topic(frame)) return 0;
  return static_cast<std::size_t>(frame.payload[0]) | (static_cast<std::size_t>(frame.payload[1]) << 8);
}

// 기다리는 latched (KEEP_LAST): 새 것이 옛 것을 대신할 때만 버린다. 한 번 놓치면 다시 오지 않는다 (지도 · 면 · robot_description).
//   큐의 바이트 상한에 넣지 않는다 — 토픽 · 낸 노드마다 depth 개까지라 느린 상대에게도 그만큼만 쌓이고, 본문은 latched 에 둔 것을 같이 가리킨다
bool must_arrive(const Frame& frame) { return queue_keep(frame) > 0 && frame.payload[2] != 0; }

bool is_rpc(const Frame& frame) { return frame.type == kFrameRpcRequest || frame.type == kFrameRpcResponse; }
// 큐의 바이트 상한에 세는가. RPC 도 뺀다: 지도 파일 하나 (수십 MB) 가 가는 동안 명령이 "큐가 가득" 으로 버려지지 않게 (부르는 쪽 수만큼만 쌓인다)
bool counts(const Frame& frame) { return !must_arrive(frame) && !is_rpc(frame); }
std::uint32_t rpc_id(const Frame& frame) { return RpcReader(frame.payload.data(), frame.payload.size()).u32(); }  // 봉투의 첫 칸
bool rpc_packed(const Frame& frame) { return frame.payload.size() > 5 && frame.payload[5] != 0; }  // 번호 (4) · 상태 (1) 다음 칸
constexpr const char* kBrokenRpc = "압축을 풀 수 없다 (깨졌거나, 푼 크기가 max_message_size 를 넘는다)";
std::shared_ptr<const Frame> rpc_progress(std::uint32_t id) {
  RpcEnvelope envelope;
  envelope.request_id = id, envelope.status = kRpcProgress;
  return std::make_shared<const Frame>(Frame{kFrameRpcResponse, {}, Kind::Rpc, encode_rpc_envelope(envelope)});
}

// 받는 App 을 적은 토픽 프레임: topic = "토픽\0" + App 마다 id (8 바이트) + App 마다 도장 (kSealSize). 가운데 App 은 적힌 App 쪽으로만 넘긴다 (받을 수 없는 App 에게 새지 않게).
//   본문 밖에 두므로 압축과 상관없다. 도장의 번호가 0 이면 도장 없이 받는 App 만 적은 것이다
//   노드까지 골랐으면 토픽 뒤에 고른 글이 붙는다: "토픽\1글" (detail::wire_text). 도장이 덮고 큐의 열쇠에도 들며, 가운데 App 은 그대로 넘기고 받는 App 이 자기 노드의 구독에만 준다
using Address = std::vector<std::pair<std::uint64_t, Seal>>;
std::string addressed_topic(const std::string& topic, const Address& to) {
  RpcWriter writer;
  for (const auto& [app, seal] : to) writer.u64(app);
  for (const auto& [app, seal] : to) write_seal(writer, seal);
  return topic + '\0' + std::string(writer.data.begin(), writer.data.end());
}
std::optional<std::pair<std::string, Address>> read_address(const std::string& text) {
  const auto nul = text.find('\0');
  if (nul == std::string::npos) return std::nullopt;
  RpcReader reader(reinterpret_cast<const std::uint8_t*>(text.data()) + nul + 1, text.size() - nul - 1);
  Address to(reader.remaining() / (8 + kSealSize));
  for (auto& [app, seal] : to) app = reader.u64();
  for (auto& [app, seal] : to) seal = read_seal(reader);
  return std::pair{text.substr(0, nul), std::move(to)};
}
// 토픽의 맨이름: 고른 노드 · 받는 App 을 뗀 것
std::string bare_topic(const std::string& topic) { return topic.substr(0, topic.find_first_of(std::string_view("\0\1", 2))); }
// 보내기 큐에서 같은 토픽인가를 볼 때의 이름: 받는 App 까지 (App 마다 다른 명령이 서로 밀어내지 않게), 매번 다른 도장은 빼고
std::string queue_topic(const std::string& topic) {
  const auto nul = topic.find('\0');
  return nul == std::string::npos ? topic : topic.substr(0, nul + 1 + (topic.size() - nul - 1) / (8 + kSealSize) * 8);
}
// 머리 (종류 · 토픽 · 낸 App · 순번 · 시각) 만 도장이 덮는 큰 센서 토픽: 3.7 MB 구름 30 Hz 를 지금의 SHA-256 으로 해시하면 코어 하나를 넘는다
//   shortcut: 남의 이름으로 지어내지는 못해도 길 가운데 App 이 내용은 바꿀 수 있다 — 빠른 해시를 정하면 (libsodium · CPU 의 SHA 명령) 여기를 없앤다
bool sealed_by_head(const Frame& frame) { return frame.type != kFrameActionEvent && (frame.kind == Kind::Image || frame.kind == Kind::PointCloud); }
// 서비스 · 액션이 불린 것을 알리는 프레임인가
bool tells_calls(const Frame& frame) { return frame.type == kFrameActionEvent || bare_topic(frame.topic).ends_with(SERVICE_EVENT_SUFFIX); }
std::string_view view(const std::vector<std::uint8_t>& data) { return {reinterpret_cast<const char*>(data.data()), data.size()}; }

// KEEP_LAST 를 세는 열쇠 = 토픽 + 낸 App (origin, 헤더는 압축해도 그대로): 중계하는 App 이 여러 로봇의 같은 latched 토픽 (slam_status …) 을
//   한 큐에 넣어도 서로 밀어내지 않게 — 토픽만 보면 나중에 붙은 App 이 로봇 하나 것만 받았다
//   그 App 의 노드마다 센다 (ROS 의 depth 는 발행자마다): 한 App 의 노드가 모두 내는 토픽 (diagnostics · latched) 에서 서로 밀어내지 않게. counts_by_node 와 같은 규칙 —
//   depth 1 인 명령만 App 마다다. 노드 이름 대신 프레임의 번호로 가린다: 이름표가 늦게 와도 넣을 때와 뺄 때의 열쇠가 같다
//   번호는 상대가 주는 것이라 묶는다: 그 뒤의 노드들은 하나로 센다 (latched 는 큐의 상한에 들지 않는다)
constexpr std::uint32_t kMaxKnownNodes = 16384;
std::string keep_key(const Frame& frame) {
  return queue_topic(frame.topic) + '\0' + std::to_string(read_origin(frame).first) + (must_arrive(frame) || queue_keep(frame) > 1 ? ":" + std::to_string(std::min(read_node(frame), kMaxKnownNodes)) : "");
}
// 한 App 의 같은 토픽인가 (노드는 달라도): 도장의 번호를 함께 쓰니 서로 앞지르면 안 된다 — 받는 쪽은 번호가 밀린 것을 잠깐만 기다리고 버린다 (Sessions::verify)
bool same_channel(const Frame& a, const Frame& b) { return is_topic(a) && is_topic(b) && read_origin(a).first == read_origin(b).first && queue_topic(a.topic) == queue_topic(b.topic); }
// 이것이 먼저 닿아야 뒤의 토픽을 읽는다: 노드 이름표 · 새 세션
bool introduces(const Frame& frame) { return frame.type == kFrameSession || (frame.type == kPeerControl && frame.topic == "__nodes"); }
// 같은 토픽의 두 프레임이 같은 이름표 · 같은 세션으로 읽히나
bool introduced_alike(const Frame& a, const Frame& b) {
  if (read_node(a) != read_node(b)) return false;
  const auto one = read_address(a.topic), other = read_address(b.topic);
  return !one || !other || std::equal(one->second.begin(), one->second.end(), other->second.begin(), other->second.end(), [](const auto& x, const auto& y) { return x.second.session == y.second.session; });
}
bool newer(std::uint32_t a, std::uint32_t b) { return static_cast<std::int32_t>(a - b) > 0; }  // 순번이 한 바퀴 돌아도

}  // namespace

// 어느 App 의 시계 − 내 시계
struct ClockEntry {
  double offset = 0.0, uncertainty = 0.0;
  int hops = 0;
  bool simulated = false;
};

// 어떤 App 이 어떤 토픽을 구독한다는 광고
struct Wanted {
  int hops = 0;     // 0 = 그 peer 의 것, 1 = 그 peer 너머
  std::string text; // from 의 글. 비면 모두
  AppFilter from;   // 누가 낸 것을 받나
  bool readable = true;  // 아니면 from 은 "아무도" 이고, 다음 광고 때 다시 읽어 본다
  bool operator==(const Wanted& other) const { return hops == other.hops && text == other.text; }
};

struct Peer : public std::enable_shared_from_this<Peer> {
  Peer(PeerNetwork::Impl& owner_value, int fd_value, std::string endpoint_value, bool keyed_value, std::optional<Key> server_public_key_value = {})
      : owner(owner_value), fd(fd_value), endpoint(std::move(endpoint_value)), keyed(keyed_value), server_public_key(server_public_key_value) {}
  // fd는 읽기·쓰기 스레드가 모두 끝난 뒤(마지막 참조가 사라질 때) 닫는다.
  // close()는 shutdown만 해서, 아직 쓰는 중인 스레드가 재사용된 fd 번호에 쓰는 일이 없게 한다.
  ~Peer() {
    if (fd >= 0) {
      ::close(fd);
    }
  }

  void start();
  void join_threads();  // 읽기·쓰기 스레드를 기다린다 (start와 겹쳐도 안전)
  void send(const Frame& frame);
  // 큐가 버릴 수 없는 프레임으로 가득일 때: 자리를 기다린다 (2 초까지) · 버리고 센다 · 상한을 넘겨 줄을 세운다 (액션의 결과: 부른 쪽이 기다리는 하나)
  enum class WhenFull { wait, drop, queue };
  void send(std::shared_ptr<const Frame> frame, WhenFull when_full = WhenFull::wait);
  void close();
  void stop_sending();  // 더 보내지 않는다. 이미 온 것은 읽기 스레드가 마저 처리하고, 상대가 닫으면 닫는다
  void read_loop();
  void write_loop();

  PeerNetwork::Impl& owner;
  const int fd;
  std::string endpoint;
  const bool keyed;  // 키로 서로 확인하는 연결: 붙어 간 것은 그 서버의 공개키를 적었을 때, 붙어 온 것은 이 App 이 clients 를 두었을 때
  const std::optional<Key> server_public_key;  // 붙어 간 것: 적어 둔 서버의 공개키
  std::string place;                                 // 붙어 간 것: 어느 서버 자리로 (Server::name, peers_mutex)
  std::optional<std::vector<PeerServer>> handed;     // 붙어 간 서버가 알려 준 예비 (servers_mutex). 빈 목록 = 없앴다
  PeerFallback::When handed_when;
  std::atomic<bool> alive{true};
  std::atomic<bool> retired{false};
  std::atomic<const char*> why{nullptr};  // 붙지 못했으면 그 갈래 (kUnreachable …)
  std::mutex threads_mutex;  // reader/writer 핸들 (start의 대입과 reaper의 join이 겹치지 않게)
  std::thread reader;
  std::thread writer;
  std::mutex queue_mutex;
  std::condition_variable queue_cv;   // 쓰기 스레드: 보낼 것이 생겼다
  std::condition_variable space_cv;   // 발행자: 큐에 자리가 났다
  // 줄의 한 자리. 번호는 자리의 것이라, 프레임이 앞자리로 옮겨 가도 줄의 번호는 늘 커지는 차례다
  struct Place {
    std::shared_ptr<const Frame> frame;
    std::uint64_t number = 0;  // 작은 줄: 설 때마다 1 씩 는다. 큰 줄: 작은 줄에서 이 번호까지 나간 뒤에 시작한다 (after_locked)
    const Frame& operator*() const { return *frame; }
    const Frame* operator->() const { return frame.get(); }
  };
  std::deque<Place> queue;  // 작은 프레임 (먼저 나간다)
  std::deque<Place> bulk;   // 큰 프레임 (조각으로 나간다)
  std::uint64_t last_number = 0;
  std::unordered_map<std::string, std::size_t> bulk_per_topic;  // bulk(+보내는 중)에 있는 토픽별 수: 같은 토픽은 순서를 지키려고 뒤에 선다
  std::shared_ptr<const Frame> sending;  // 지금 조각으로 보내는 큰 프레임
  std::size_t sending_offset = 0;
  std::uint32_t sending_id = 0;
  std::uint32_t next_fragment_id = 1;
  struct Assembly {
    Frame frame;
    std::size_t total = 0;
  };
  std::unordered_map<std::uint32_t, Assembly> assembling;  // 받는 조각 (읽기 스레드만)
  std::mutex incoming_mutex;
  std::optional<IncomingMessage> incoming;  // assembling 의 모습 (화면용)
  void drop_assembly() {
    assembling.clear();
    std::lock_guard<std::mutex> lock(incoming_mutex);
    incoming.reset();
  }
  std::set<std::string> replaced;  // 보내다 새 것으로 갈아탄 토픽 (keep_key): 하나를 끝까지 보낼 때까지 또 갈아타지 않는다 — 느린 연결에서 자주 바뀌는 지도가 영영 안 가지 않게 (queue_mutex)
  std::uint64_t events_lost = 0;   // lost 가운데 서비스 · 액션이 불린 것을 알리는 것 (queue_mutex): 녹화가 몇 개를 못 받았는지 적는다
  std::uint64_t lost = 0;          // 버리면 안 되는데 못 보낸 것 (queue_mutex): dropped 와 달리 KEEP_LAST 로 새 것에 밀린 것은 세지 않는다
  std::size_t queued_bytes = 0;
  std::size_t queued_control = 0, queued_control_bytes = 0;  // 그중 제어 프레임
  std::unordered_map<std::string, std::size_t> queued_per_topic;  // KEEP_LAST 대기 프레임 수 (keep_key: 토픽 + 낸 App)
  std::chrono::steady_clock::time_point told_progress{};  // 쓰기 스레드만
  std::uint64_t dropped = 0;
  std::atomic<std::uint64_t> tx_bytes{0};  // 보내려고 큐에 넣은 바이트 (뒤에 KEEP_LAST 로 밀려 버린 것도 셈 — dropped 참고) — srf app graph
  std::atomic<std::uint64_t> rx_bytes{0};  // 받은 바이트
  // srf/apps: 2 초마다 잰다 (reap 스레드가 쓰고 아무 스레드나 읽는다). rtt 는 데이터와 같은 큐를 탄다 — 밀려 있으면 그만큼 크다
  std::atomic<double> rtt_ms{-1.0};       // 왕복 지연 (EWMA, -1 = 아직 모름)
  std::atomic<double> rtt_last_ms{-1.0};  // 마지막 한 번
  ClockFilter clock;                              // 이 연결의 시계 차이 표본 (clocks_mutex)
  bool clock_simulated = false;                   // 상대가 시뮬 시간으로 돈다 (clocks_mutex)
  std::map<std::uint64_t, ClockEntry> clocks_heard;  // 상대가 알린, 그쪽 시계를 기준으로 한 다른 App 들의 차이 (clocks_mutex)
  std::atomic<double> tx_rate{0.0}, rx_rate{0.0};  // 바이트/초 (지난 구간)
  std::uint64_t tx_seen = 0, rx_seen = 0;           // 지난 구간 끝의 누적 (reap 스레드만)
  std::atomic<long long> doubted_ns{0};             // 살아 있나 물어본 때 (0 = 안 물었다)
  std::atomic<long long> heard_ns{0};               // 마지막으로 무엇이든 받은 때
  std::atomic<long long> answered_ns{0};            // 답이 온 마지막 __ping 을 보낸 때: 그 앞에 보낸 것은 상대에게 갔다
  std::atomic<bool> leaving{false};                 // 곧 끊는다 (뺀 서버)
  std::atomic<bool> muted{false};       // 더 보내지 않는다 (queue_mutex 안에서 켠다)
  bool writing = false;                 // 누군가(발행 스레드 또는 쓰기 스레드) 소켓에 쓰는 중
  std::chrono::steady_clock::time_point last_direct_write{};
  std::vector<std::uint8_t> pending;    // 직접 쓰기에서 소켓 버퍼가 차 못 보낸 나머지 (가장 먼저 보낸다)

  // queue_mutex를 잡은 채로 부른다.
  using Lane = std::deque<Place>;
  void erase_locked(Lane& from, Lane::iterator it);
  [[nodiscard]] bool replace_locked(Lane& lane, Lane::iterator oldest, const std::shared_ptr<const Frame>& frame);  // true: frame 이 그 자리에 섰다 (아직 세지 않았다)
  [[nodiscard]] bool bulky_locked(const Frame& frame) const;  // 큰 줄에 설 것인가
  void count_locked(const Frame& frame, bool in_bulk);
  void uncount_locked(const Frame& frame, bool in_bulk);
  void push_locked(std::shared_ptr<const Frame> frame);
  void finished_locked(const Frame& frame);  // 큐에서 빠진 프레임의 집계를 내린다
  [[nodiscard]] std::uint64_t after_locked(const Frame& large) const;  // 지금 작은 줄에 있는, large 보다 먼저 가야 할 마지막 것의 번호 (없으면 0)
  [[nodiscard]] bool late_locked(const Frame& frame);  // 보낼 차례가 왔지만 lifespan 이 이미 지났다: 버리고 센다
  [[nodiscard]] bool full_locked(std::size_t times = 1) const {
    return queue.size() + bulk.size() >= times * kMaxQueue || queued_bytes >= times * kMaxQueueBytes;
  }
  // 보낼 것이 하나도 안 남았나
  [[nodiscard]] bool sent_all() {
    std::lock_guard<std::mutex> lock(queue_mutex);
    return !has_work_locked() && !writing;
  }
  [[nodiscard]] bool has_work_locked() const {
    return !queue.empty() || !bulk.empty() || !pending.empty() || sending != nullptr;
  }
  std::mutex subscription_mutex;
  std::set<std::string> subscriptions;              // 이 peer 가 원하는 토픽 (보낼지 볼 때)
  std::map<std::pair<std::string, std::uint64_t>, Wanted> subscription_apps;  // (토픽, 구독한 App) → 거리와 받을 App — 이어 알릴 때 · 누구에게 가는지 볼 때
  std::string advertised_subscriptions;  // 이 peer 에게 마지막으로 보낸 __subscribe (subscription_mutex) — 바뀔 때만 다시 보낸다
  std::mutex services_mutex;
  std::map<std::pair<std::string, std::uint64_t>, int> services;   // 이 peer 로 닿는 (서비스, 주인 App id) → 거리 (0 = 그 peer 의 것, 1 = 그 peer 가 중계)
  std::atomic<bool> services_told{false};  // 이 peer 의 __services 가 한 번은 왔다 (비었어도)
  std::string advertised_services;       // 이 peer 에게 마지막으로 보낸 __services (services_mutex)
  bool discovered = false;

  // 핸드셰이크 (읽기 스레드만 쓴다). ready가 되기 전에는 토픽·구독·서비스를 주고받지 않는다.
  std::atomic<bool> ready{false};
  std::string hello;  // 이쪽이 보낸 hello 글 (스레드가 뜨기 전에 정한다)
  std::optional<Handshake> noise;             // __hello 뒤에 (읽기 스레드만)
  std::optional<CipherState> seal, open;      // 보내는 · 받는 방향. __auth 2 뒤에 한 번 정한다
  bool sealing = false;                       // 지금부터 쓰는 것은 암호 기록이다 (queue_mutex). 이미 쓰고 있던 것은 잡을 때의 값을 쓴다
  bool opening = false;                       // 지금부터 오는 것은 암호 기록이다 (읽기 스레드만)
  std::atomic<bool> encrypted{false};
  bool inbound = false;     // 상대가 붙어 왔다 (accept) — 확인할 때의 역할
  bool hello_ok = false;    // 상대 hello를 받았고 버전이 맞다
  std::atomic<bool> remote_packs{false};  // 상대가 압축을 쓴다 (hello 의 pack=zstd). 아니면 풀어서 보낸다
  bool auth_ok = false;     // 상대를 키로 확인했다 (keyed 일 때)
  // 상대 App (hello 로 받는다, ready 전에 쓰고 ready 뒤에는 읽기만)
  std::string remote_name;
  std::uint64_t remote_id = 0;
  Key remote_key{};  // keyed 일 때
  const std::chrono::steady_clock::time_point created = std::chrono::steady_clock::now();
  [[nodiscard]] bool usable() const { return connected() && !muted.load(); }  // 이리로 보내도 된다
  // 아직 이어져 있다: 보내는 쪽이 끊겼어도 (muted) 이미 온 것을 읽는 동안은 그 App 의 열쇠 · 시계 차이 · 남긴 값을 버리지 않는다
  [[nodiscard]] bool connected() const { return alive.load() && ready.load(); }
};

std::string as_bytes(const srf_engine::hash::Sha256& digest) { return {digest.begin(), digest.end()}; }

struct PeerNetwork::Impl {
  Impl(Context& context_value, PeerNetworkOptions options_value)
      : context(context_value), options(std::move(options_value)) {
    check_security_said(options.security_written());
    for (const auto& server : options.servers) {  // 스레드가 뜨기 전에 알린다
      if (!server.public_key.empty()) (void)parse_public_key(server.public_key, "서버 " + server.address);
      else if (options.security_on()) throw std::invalid_argument("서버 " + server.address + " 의 공개키가 없다: 보안이 켜져 있으면 (network.security) 누구인지 확인하고 붙는다 — network.servers 의 public_key · --server-public-key. 확인 없이 붙으려면 양쪽 모두 끈다 (network.security: false)");
    }
    for (const auto& entry : options.apps) {
      app_keys.emplace_back(parse_app(entry.app), parse_public_key(entry.public_key, "App '" + entry.app + "'"));
      refuse_nodes(app_keys.back().first, "network.apps");  // 열쇠는 App 의 것이다
    }
    for (auto& server : options.servers) {
      if (server.name.empty()) server.name = server.address;
      if (std::none_of(known.begin(), known.end(), [&](const PeerServer& other) { return other.name == server.name; })) known.push_back(server);
    }
    for (const auto& server : known)
      if (server.fallback) check_fallback(server.name, *server.fallback);
    if (options.fallback) check_fallback({}, *options.fallback);
    check_relay(options.relay);
    relay_rules = rules_of(options.relay);
    if (options.security_on() && !(options.clients.empty() && options.servers.empty() && options.apps.empty())) check_own_key();
    std::stable_sort(app_keys.begin(), app_keys.end(), [](const auto& a, const auto& b) { return (a.first.entries().front().id_digits > 0) > (b.first.entries().front().id_digits > 0); });  // id 를 적은 것이 먼저
  }
  ~Impl() { shutdown(); }

  void check_security_said(bool written) const {
    if (written && !options.security)
      throw std::invalid_argument("열쇠나 보안 칸 (network 의 secret_key_file · clients · apps · encrypt · 서버의 public_key) 을 적었는데 보안을 켤지 끌지 적지 않았다: 켜려면 network.security: true (명령줄은 --security on), 적은 것을 쓰지 않고 누구나 붙게 두려면 false (off)");
  }

  Context& context;
  PeerNetworkOptions options;
  std::atomic<bool> stopping{false};
  int listen_fd = -1;
  std::atomic<std::uint16_t> bound_port{0};  // 0 = 문을 열지 않았다
  std::mutex listen_mutex;                   // 문을 여는 것과 닫는 것 (켜진 채로도 연다: listen)
  std::thread accept_thread;
  // 붙어 가는 서버의 자리 하나. 스레드 하나가 붙고, 끊기면 다시 붙고, 안 되면 예비로 옮긴다 (servers_mutex: name · home · at · trying · peer · handed)
  struct Server {
    std::string name;
    PeerServer home, at;                         // 원래 서버 · 지금 붙은 (붙으려는) 서버
    std::string trying;                          // 옮길 수 있나 붙어 보는 예비의 주소: 두 자리가 한 서버로 몰리지 않게
    std::optional<std::vector<PeerServer>> handed;  // 붙었던 서버가 알려 준 예비: 설정의 것보다 먼저
    PeerFallback::When handed_when;
    std::atomic<bool> leave{false};              // 뺐다: 끊고 다시 붙지 않는다
    std::atomic<bool> done{false};               // 스레드가 끝났다
    std::atomic<const char*> why{nullptr};       // 마지막으로 못 붙은 까닭
    std::shared_ptr<Peer> peer;                  // 지금 연결
    enum class Homing { none, asked, failed };
    std::atomic<Homing> homing{Homing::none};    // 제자리로 돌아가라고 시켰다 (return_server)
    bool fresh = false;                          // 붙으면서 known 에 처음 적었다: 못 붙으면 그것도 지운다
    std::thread thread;
  };
  std::mutex servers_mutex;
  std::vector<PeerServer> known;  // 아는 서버들 (이름마다 하나, 붙어 있든 아니든) 과 그 예비 (servers_mutex)
  std::vector<std::shared_ptr<Server>> servers, left_servers;  // 지금 것, 뺐는데 스레드가 아직 도는 것
  std::thread reaper_thread;
  std::thread announce_thread;
  std::mutex announce_mutex;
  std::condition_variable announce_cv;
  mutable std::mutex peers_mutex;
  std::vector<std::shared_ptr<Peer>> peers;
  std::mutex retired_mutex;
  std::condition_variable retired_cv;
  std::atomic<bool> new_topic{false};  // 이 App 이 처음 내는 토픽이 생겼다
  std::atomic<bool> way_cut{false};  // 보내는 쪽이 끊긴 연결이 생겼다
  std::deque<std::shared_ptr<Peer>> retired;
  std::mutex subscriptions_mutex;
  std::map<std::string, Wanted> subscriptions;  // 토픽 → 받을 App (이 App 안의 구독을 합친 것)
  std::mutex update_mutex;  // 구독을 읽어 subscriptions 에 적기까지: 겹치면 옛것이 새것을 덮는다. subscriptions_mutex 보다 먼저
  std::mutex latched_mutex;
  // TransientLocal 토픽의 마지막 프레임들 (발행자 depth만큼). 나중에 구독한 피어에게 다시 보낸다.
  // tf_static처럼 발행자마다 메시지가 따로인 토픽도 depth 안에서 모두 남는다.
  //   누구에게 가든 낸 App 이 직접 준다 (deliver): 가운데 App 은 남겨 두지 않는다 — 옛 값을 주거나 두 번 주지 않게
  struct Kept {
    std::shared_ptr<const Frame> frame;
    AppFilter to;  // publish(..., to) 로 고른 App 에게만
    std::string node;  // 낸 노드 ("" = 모른다): depth 는 노드마다다
  };
  std::map<std::string, std::deque<Kept>> latched;
  std::set<std::string> missing_codecs;  // 코덱 없는 타입 경고는 한 번만
  std::map<std::string, std::string> remote_topics;  // 원격이 알린 토픽 → 타입 이름 (latched_mutex)
  // 중계 고리 막기: 이 프로세스의 ID·순번, origin 마다 최근에 본 순번 (seen_mutex)
  const std::uint64_t origin_id = context.id();  // 이 App 의 id (Context 가 시작할 때 만든다)
  static double steady_seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  std::vector<std::pair<AppFilter, Key>> app_keys;  // options.apps 를 읽은 것 (id 를 적은 것 먼저)
  const Door door{options.clients};
  const KeyPair keys = key_pair(options.secret_key.empty() ? Key{} : parse_secret_key(options.secret_key, "이 App 의 비밀키"));  // 비밀키가 없으면 쓰이지 않는다
  Sessions sessions{origin_id, options.name, keys, door, steady_seconds};
  void check_own_key() const {
    if (options.secret_key.empty()) throw std::invalid_argument("보안이 켜져 있는데 (network.security) 이 App 의 비밀키가 없다 — srf key new FILE 로 만들고 network.secret_key_file · --secret-key-file 로 준다. 확인 없이 쓰려면 양쪽 모두 끈다 (network.security: false)");
    if (options.name.size() > kMaxMatchedName) throw std::invalid_argument("키를 쓰는 App 의 이름은 " + std::to_string(kMaxMatchedName) + " 바이트까지다");
  }
  std::atomic<std::uint32_t> next_seq{1};
  std::mutex seen_mutex;
  struct Seen {
    std::unordered_set<std::uint64_t> set;
    std::deque<std::uint64_t> order;
    std::chrono::steady_clock::time_point last;
  };
  std::unordered_map<std::uint64_t, Seen> seen, confirmed_seen;  // 도장으로 확인된 것은 따로: 확인 안 된 순번이 섞이지 않게
  // 이 App 이 받은 latched (토픽 · 낸 App · 낸 노드마다): 길이 바뀔 때 다시 주는 것 (replay_around) 을 한 번만 받는다. seen 과 달리 다른 토픽이 많이 와도, 오래 조용해도 잊지 않는다
  struct SeenLatched {
    Seen seen;
    bool kept = true;  // 이 App 안에 남겼다. 아니면 그 토픽을 새로 구독할 때 다시 받아야 한다 (update_subscriptions 가 지운다)
  };
  std::map<std::tuple<std::string, std::uint64_t, std::uint32_t>, SeenLatched> latched_seen;  // seen_mutex
  std::unordered_set<std::uint64_t> heard;  // 프레임을 받은 적 있는 App 들 (seen_mutex) — 닿지 않게 되면 그 App 이 남긴 값을 지운다
  std::atomic<std::uint64_t> duplicates{0};
  // 처음 보는 (origin, seq) 면 기억하고 true. 이미 봤거나 내가 발행한 것이 되돌아왔으면 false.
  //   to: 받는 App 을 적은 프레임이면 그 App 들과 도장 (갈래마다 받는 App 이 다르고, 다시 준 latched 는 도장이 다르다 — 같은 순번이어도 다른 것이다)
  bool first_time(std::uint64_t origin, std::uint32_t number, const Address& to = {}, bool confirmed = false) {
    if (origin == origin_id) return false;
    std::uint64_t seq = number;
    for (const auto& [app, seal] : to) {
      std::uint64_t tag = 0;
      std::memcpy(&tag, seal.tag.data(), sizeof(tag));
      for (const std::uint64_t part : {app, std::uint64_t{seal.session}, seal.number, tag}) seq = (seq ^ part) * 0x100000001b3ULL;
    }
    std::lock_guard<std::mutex> lock(seen_mutex);
    heard.insert(origin);
    return remember((confirmed ? confirmed_seen : seen)[origin], seq);
  }
  //   같은 노드가 나중에 낸 것을 depth 개 받았으면 옛것도 버린다: 남긴 것을 다시 주는 사이 (큰 지도) 새것이 앞질러 와도 새것이 남게
  bool first_latched(const Frame& frame, bool kept) {
    const auto [origin, number] = read_origin(frame);
    if (origin == origin_id) return false;
    std::lock_guard<std::mutex> lock(seen_mutex);
    heard.insert(origin);
    std::tuple key{frame.topic, origin, read_node(frame)};
    if (latched_seen.size() >= kMaxKnownNodes && !latched_seen.contains(key)) std::get<0>(key) = bare_topic(frame.topic), std::get<2>(key) = 0;  // 상대가 주는 번호라 묶는다: 넘으면 노드를 가리지 않는다
    auto& entry = latched_seen[key];
    const std::size_t keep = queue_keep(frame);
    if (keep > 0 && static_cast<std::size_t>(std::count_if(entry.seen.order.begin(), entry.seen.order.end(), [number = number](std::uint64_t seq) { return newer(static_cast<std::uint32_t>(seq), number); })) >= keep) return false;
    const bool first = remember(entry.seen, number);
    if (first && !kept) entry.kept = false;  // 다시 온 것은 버리므로, 그 사이 남겨도 되는 App 이 됐어도 (세션이 막 열렸다) 남은 것은 없다
    return first;
  }
  static bool remember(Seen& entry, std::uint64_t seq) {
    entry.last = std::chrono::steady_clock::now();
    if (!entry.set.insert(seq).second) return false;
    entry.order.push_back(seq);
    if (entry.order.size() > kSeenPerOrigin) {
      entry.set.erase(entry.order.front());
      entry.order.pop_front();
    }
    return true;
  }
  std::mutex active_mutex;
  std::condition_variable active_cv;
  int active_threads = 0;

  // ---- RPC ----
  std::atomic<std::uint32_t> next_rpc_id{1};
  struct PendingRpc {
    std::chrono::steady_clock::time_point heard{};  // 마지막 기척: 부른 때 · 큰 요청이나 답이 가고 있다는 알림
    bool done = false;
    bool ok = false;
    std::string response_type;
    std::vector<std::uint8_t> payload;
    std::string error;
    std::uint64_t server = 0;  // 도장을 찍어 보냈으면 그 App 과 그 도장: 답도 확인한다
    Seal seal;
    std::vector<std::weak_ptr<Peer>> asked;  // 요청을 보낸 연결: 답은 여기서만 받는다 (번호는 1 부터라 짐작할 수 있다)
  };
  std::mutex rpc_mutex;
  std::condition_variable rpc_cv;
  std::unordered_map<std::uint32_t, PendingRpc> rpc_pending;
  // 중계한 서비스 요청: 내가 붙인 id → 요청한 peer · 그쪽 id (rpc_mutex). 응답이 안 오면 expire_relayed_rpcs 가 지운다
  struct RelayedRpc {
    std::weak_ptr<Peer> requester, asked;  // 요청한 연결, 넘긴 연결 (답은 여기서만 받는다)
    std::uint32_t request_id = 0;
    std::chrono::steady_clock::time_point deadline;
  };
  std::unordered_map<std::uint32_t, RelayedRpc> rpc_relayed;
  std::optional<ServiceServer> graph_service;
  std::mutex published_mutex;
  std::unordered_set<std::string> published;

  static std::string hex_id(std::uint64_t id) {
    char text[17];
    std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(id));
    return text;
  }

  // srf app graph 한 앱 몫: 앱 · 직접 연결 (방향 · 바이트 · 큐) · 내는 토픽 · 구독 · 서비스 (full=false: srf/apps 토픽 — 목록들 빼고)
  std::string graph_json(bool full = true) {
    Json out = Json::object();
    out["app"] = options.name;
    out["id"] = hex_id(origin_id);
    out["protocol"] = kPeerProtocolVersion;
    out["listen"] = static_cast<int>(bound_port.load());
    // 이 App 이 처리하는 것이 모두 clients 의 App 이 보낸 것으로 확인된 것인가 (누구를 적었는지는 알리지 않는다) — 셸처럼 아무에게나 주면 안 되는 것이 본다
    out["authenticated"] = locked();
    out["relay"] = relay_json(*relay_now());
    // 받는 것 (구독 + 서비스, 이 소개 서비스와 AppNode 의 것은 빼고) 의 수: 0 이면 명령을 보낼 데가 없는 App 이다 (중계만 하는 router) — viz 가 저절로 대상으로 고르지 않는다
    std::size_t receives = 0;
    for (const auto& name : service_names()) receives += about_app(name) || app_service(name) ? 0 : 1;
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      receives += subscriptions.size();
    }
    out["receives"] = static_cast<double>(receives);
    Json servers = Json::array();
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      for (const auto& server : known) {
        Json one = Json::object();
        one["name"] = server.name;
        one["address"] = server.address;
        const auto place = std::find_if(this->servers.begin(), this->servers.end(), [&](const auto& other) { return other->name == server.name; });
        one["connect"] = place != this->servers.end();
        if (place != this->servers.end()) one["at"] = (*place)->at.address;  // 예비로 옮겼으면 address 와 다르다
        if (const bool handed = place != this->servers.end() && (*place)->handed && !(*place)->handed->empty(); handed || server.fallback) {
          std::vector<std::string> names;
          if (handed) for (const auto& each : *(*place)->handed) names.push_back(each.address);
          one["fallback"] = fallback_json(handed ? names : server.fallback->servers, handed ? (*place)->handed_when : server.fallback->when);
          one["fallback"]["handed"] = handed;  // 그 서버가 알려 준 것이다
        }
        servers.push(one);
      }
    }
    out["servers"] = servers;
    Json links = Json::array();
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) {
        if (!peer || !peer->alive.load()) continue;
        Json link = Json::object();
        link["app"] = peer->remote_name;
        link["id"] = hex_id(peer->remote_id);
        link["endpoint"] = peer->endpoint;
        link["dir"] = peer->inbound ? "in" : "out";
        link["ready"] = peer->ready.load();
        link["encrypted"] = peer->encrypted.load();
        link["rtt_ms"] = peer->rtt_ms.load();
        link["rtt_last_ms"] = peer->rtt_last_ms.load();
        link["tx_rate"] = peer->tx_rate.load();
        link["rx_rate"] = peer->rx_rate.load();
        link["tx_bytes"] = static_cast<double>(peer->tx_bytes.load(std::memory_order_relaxed));
        link["rx_bytes"] = static_cast<double>(peer->rx_bytes.load(std::memory_order_relaxed));
        {
          std::lock_guard<std::mutex> queue_lock(peer->queue_mutex);
          link["queued"] = static_cast<double>(peer->queue.size() + peer->bulk.size());
          link["queued_bytes"] = static_cast<double>(peer->queued_bytes);
          link["dropped"] = static_cast<double>(peer->dropped);
          link["lost"] = static_cast<double>(peer->lost);
          link["events_lost"] = static_cast<double>(peer->events_lost);
        }
        links.push(link);
      }
    }
    out["links"] = links;
    // 이 App 이 본 다른 App 들의 시계 차이 (viz 의 Apps 화면은 자기 App 의 것을 쓴다)
    out["simulated"] = !context.time_source().realtime();
    Json clocks = Json::array();
    for (const auto& clock : clock_offsets()) {
      Json entry = Json::object();
      entry["app"] = clock.name;
      entry["id"] = hex_id(clock.id);
      entry["offset"] = clock.offset;
      entry["uncertainty"] = clock.uncertainty;
      entry["hops"] = clock.hops;
      entry["simulated"] = clock.simulated;
      entry["off"] = clock.off;
      entry["text"] = to_string(clock);
      clocks.push(entry);
    }
    out["clocks"] = clocks;
    if (!full) return out.dump();
    const auto list = [](const auto& names) {
      Json array = Json::array();
      for (const auto& name : names) array.push(std::string(name));
      return array;
    };
    {
      std::lock_guard<std::mutex> lock(published_mutex);
      out["publishes"] = list(std::set<std::string>(published.begin(), published.end()));
    }
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      std::vector<std::string> names;
      for (const auto& [topic, ad] : subscriptions) names.push_back(topic);
      out["subscribes"] = list(names);
    }
    std::vector<std::string> services;
    for (const auto& name : service_names())
      if (name.rfind(kGraphServicePrefix, 0) != 0) services.push_back(name);
    out["services"] = list(services);
    out["endpoints"] = endpoints_json(context.topics().endpoints());  // 발행자 · 구독마다 노드 · QoS · 센 것 (topic_detail 이 읽는다)
    return out.dump();
  }

  // 구독 · 서비스 광고는 계산 → 비교 → 보내기를 한 번에 (두 스레드가 겹쳐 오래된 목록이 나중에 나가지 않게)
  std::mutex advertise_mutex;
  struct RpcTask {
    std::shared_ptr<Peer> peer;
    std::uint32_t request_id = 0;
    std::string service;
    std::string request_type;
    std::vector<std::uint8_t> payload;
    std::uint64_t caller = 0;
    const detail::NodeName* caller_node = nullptr;
    Seal seal;  // 요청의 도장 (확인된 것) — 답에 쓴다
  };
  struct RpcLane {
    std::thread worker;
    std::mutex mutex;
    std::condition_variable cv;
    std::deque<RpcTask> queue;
  };
  // 서비스는 온 차례로 하나씩. AppNode 의 것은 서버에 붙기를 몇 초 기다리므로 줄을 따로 둔다: 그동안에도 멈추기 · 파라미터가 돈다
  RpcLane rpc_lane, app_lane;
  std::mutex own_lanes_mutex;
  std::map<std::string, std::unique_ptr<RpcLane>> own_lanes;  // CallbackGroup::Reentrant 인 서비스마다 하나 (첫 요청에 생긴다)
  // 끝나는 중이면 nullptr
  RpcLane* lane_for(const std::string& service) {
    if (app_service(service)) return &app_lane;
    if (!context.services().reentrant(service)) return &rpc_lane;
    std::lock_guard<std::mutex> lock(own_lanes_mutex);
    if (stopping.load()) return nullptr;
    auto& lane = own_lanes[service];
    if (!lane) {
      lane = std::make_unique<RpcLane>();
      lane->worker = std::thread([this, mine = lane.get()] { rpc_loop(*mine); });
    }
    return lane.get();
  }
  static bool app_service(const std::string& name) { return name.rfind("app/", 0) == 0; }  // AppNode 의 것

  void thread_started() {
    std::lock_guard<std::mutex> lock(active_mutex);
    ++active_threads;
  }

  void thread_finished() {
    std::lock_guard<std::mutex> lock(active_mutex);
    --active_threads;
    if (active_threads == 0) {
      active_cv.notify_all();
    }
  }

  bool enabled() const { return options.enabled(); }
  bool started = false;
  std::uint64_t publish_hook_id = 0;

  bool loopback_only() const { return options.host.rfind("127.", 0) == 0; }

  void start() {
    if (started || !enabled()) {
      return;
    }
    started = true;
    if (!locked()) {
      const bool outside = options.listen_enabled() && !loopback_only();
      system_log(outside ? LogLevel::Warn : LogLevel::Info, "srf.net", "보안 꺼짐 (켜려면 network.security: true)%s", outside ? ": 이 네트워크의 누구나 붙어 명령할 수 있다" : "");
    } else {
      if (options.clients.empty() && (options.listen_enabled() || !options.trust_known_apps))  // 보기만 하는 App 은 비어 있는 것이 보통이다
        system_log(LogLevel::Error, "srf.net", "보안이 켜져 있고 clients 가 비어 아무도 붙을 수 없다: network.clients 에 적거나 network.security: false");
      system_log(LogLevel::Info, "srf.net", "network.clients 에 적은 App 의 것만 처리한다. 막지 못하는 것 — 중계하는 App 이 내용을 보는 것 · 카메라 영상 · 점 구름의 내용을 바꾸는 것%s", options.encrypt ? "" : ", 엿보기 (network.encrypt 를 껐다)");
      for (const auto& client : options.clients)
        if (client.names.size() > 1 || client.names.front().front() == '/') system_log(LogLevel::Info, "srf.net", "network.clients '%s': 이 줄의 키를 가진 App 은 여기에 맞는 어느 이름으로도 붙을 수 있다 (서로인 척할 수 있다)", client.names.front().c_str());
    }
    if (options.fallback && !options.security_on()) system_log(LogLevel::Warn, "srf.net", "보안이 꺼져 있어 network.fallback 을 붙어 온 App 들에게 알리지 않는다");
    if (!options.relay.enabled && !options.relay.filter.any()) system_log(LogLevel::Info, "srf.net", "relay.enabled 가 꺼져 있어 relay.filter 를 쓰지 않는다 (켜질 때까지)");
    publish_hook_id = context.topics().add_publish_hook([this](const std::string& topic, std::type_index type,
                                             const std::shared_ptr<const void>& message, QoS qos, const srf_engine::detail::Delivery& delivery) {
      on_publish(topic, type, message, qos, delivery);
    });
    context.topics().set_subscription_hook([this] { update_subscriptions(); });
    context.topics().set_remote_subscriptions([this](const std::string& topic) { return locked() ? listeners(topic).size() : advertised_by(topic.c_str()).size(); });
    update_subscriptions();
    context.services().set_remote_call(
        [this](const std::string& name, std::type_index request_type, const void* request,
               std::type_index response_type, const AppFilter& to) {
          return remote_call(name, request_type, request, response_type, to);
        });
    context.services().set_remote_owners([this](const std::string& name, const AppFilter& to) { return owners(name, to); });
    context.services().set_change_hook([this] { advertise_services(); });
    rpc_lane.worker = std::thread([this] { rpc_loop(rpc_lane); });
    app_lane.worker = std::thread([this] { rpc_loop(app_lane); });
    // srf app graph: 앱마다 자기 연결 · 토픽 · 서비스를 알려 주는 서비스. 이름에 앱 id — 앱마다 다르다 (중계로 어느 앱에서든 다 부를 수 있다)
    graph_service.emplace(context.services().create_service<msgs::Empty, msgs::String>(
        std::string(kGraphServicePrefix) + hex_id(origin_id), [this](const msgs::Empty&) { return msgs::String{graph_json()}; }, ServiceIntrospection::Metadata));

    if (options.listen_enabled()) {
      {
        std::lock_guard<std::mutex> lock(listen_mutex);
        open_door(options.host, options.port);
      }
      if (options.announce) {
        announce_thread = std::thread([this] { announce_loop(); });
        system_log(LogLevel::Info, "srf.net", "UDP %u로 위치를 알린다 (srf app list 로 보인다, 끄려면 announce=false)",
                   static_cast<unsigned>(options.discovery_port));
      }
    }

    for (const auto& server : options.servers) {
      try {
        if (server.connect) (void)open_place(server);
      } catch (const std::exception& error) {
        system_log(LogLevel::Error, "srf.net", "서버 %s: %s", server.address.c_str(), error.what());
      }
    }
    reaper_thread = std::thread([this] { reap_loop(); });
  }

  // 소켓을 열고 받기 시작한다. listen_mutex 를 쥐고 부른다
  void open_door(const std::string& host, std::uint16_t port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) throw std::runtime_error("PeerNetwork: socket() failed");
    const auto fail = [fd](const std::string& why) {
      ::close(fd);
      throw std::runtime_error("PeerNetwork: " + why);
    };
    int enabled = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    if (!host.empty() && host != "0.0.0.0" && host != "*" && ::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1) fail("잘못된 bind 주소: " + host);
    address.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) fail("bind failed (port " + std::to_string(port) + ")");
    if (::listen(fd, 16) != 0) fail("listen failed");
    socklen_t length = sizeof(address);
    listen_fd = fd;
    bound_port = ::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0 ? ntohs(address.sin_port) : port;
    accept_thread = std::thread([this] { accept_loop(); });
  }
  void listen(const std::string& host, std::uint16_t port) {
    if (!started) throw std::runtime_error("네트워크가 꺼진 App 이다");
    std::lock_guard<std::mutex> lock(listen_mutex);
    if (stopping.load()) throw std::runtime_error("App 이 꺼지는 중이다");
    if (listen_fd >= 0) return;
    open_door(host, port);
    const bool outside = host.rfind("127.", 0) != 0;
    system_log(outside && !locked() ? LogLevel::Warn : LogLevel::Info, "srf.net", "port %u is open now%s", static_cast<unsigned>(bound_port.load()),
               locked() ? ": the Apps in network.clients may connect" : outside ? ": security is off, anyone on this network may connect and send commands" : "");
  }

  void shutdown() {
    if (stopping.exchange(true)) {
      return;
    }
    if (publish_hook_id != 0) {
      context.topics().remove_publish_hook(publish_hook_id);
      publish_hook_id = 0;
    }
    context.topics().set_subscription_hook({});
    context.topics().set_remote_subscriptions({});
    context.services().set_remote_call({});
    context.services().set_remote_owners({});
    context.services().set_change_hook({});
    graph_service.reset();
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      for (auto& [id, pending] : rpc_pending) {
        (void)id;
        pending.done = true;
        pending.ok = false;
        pending.error = "PeerNetwork 종료";
      }
    }
    rpc_cv.notify_all();
    std::vector<RpcLane*> lanes{&rpc_lane, &app_lane};
    {
      std::lock_guard<std::mutex> lock(own_lanes_mutex);  // 이 뒤의 lane_for 는 stopping 을 본다
      for (auto& [service, lane] : own_lanes) lanes.push_back(lane.get());
    }
    for (RpcLane* lane : lanes) {
      {
        std::lock_guard<std::mutex> lock(lane->mutex);
        lane->queue.clear();
      }
      lane->cv.notify_all();
      if (lane->worker.joinable()) lane->worker.join();
    }
    // accept 스레드는 poll 주기(200 ms) 안에 stopping을 보고 끝난다. 끝난 뒤에 소켓을 닫는다 (fd를 읽는 중에 바꾸지 않는다).
    {
      std::lock_guard<std::mutex> lock(listen_mutex);  // 이 뒤의 listen 은 stopping 을 보고 거절한다
      if (accept_thread.joinable()) accept_thread.join();
    }
    announce_cv.notify_all();
    if (announce_thread.joinable()) {
      announce_thread.join();
    }
    if (listen_fd >= 0) {
      ::close(listen_fd);
      listen_fd = -1;
    }
    std::vector<std::shared_ptr<Server>> connecting;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);  // 이 뒤의 add_server 는 stopping 을 보고 거절한다
      connecting.swap(servers);
      connecting.insert(connecting.end(), left_servers.begin(), left_servers.end());
      left_servers.clear();
    }
    for (const auto& server : connecting) server->thread.join();
    // 마지막에 낸 것 (나간다고 알리는 진단) 이 아직 큐에 있으면 보내고 닫는다. 느린 상대는 0.2 초까지만 기다린다
    for (const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(200); std::chrono::steady_clock::now() < until && sending_any();) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    // 상대가 다 읽고 닫을 때까지 (0.2 초까지) 읽는다: 바로 닫으면 그 사이 상대가 보낸 것 때문에 연결이 깨져 (RST) 아직 안 간 마지막 말이 사라진다
    const auto each_alive = [this](const auto& use) {
      std::lock_guard<std::mutex> lock(peers_mutex);
      bool any = false;
      for (const auto& peer : peers) if (peer && peer->alive.load()) any = true, use(*peer);
      return any;
    };
    each_alive([](Peer& peer) { if (peer.sent_all()) peer.stop_sending(); });
    for (const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(200); std::chrono::steady_clock::now() < until && each_alive([](Peer&) {});) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) {
        if (peer) {
          peer->close();
        }
      }
    }
    {
      std::unique_lock<std::mutex> lock(active_mutex);
      active_cv.wait(lock, [this] { return active_threads == 0; });
    }
    std::vector<std::shared_ptr<Peer>> all;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      all.swap(peers);
    }
    for (const auto& peer : all) {
      retire(peer);
    }
    retired_cv.notify_all();
    if (reaper_thread.joinable()) {
      reaper_thread.join();
    }
    // reaper가 stopping을 보고 먼저 끝난 경우 남은 스레드를 여기서 정리한다.
    {
      std::lock_guard<std::mutex> lock(retired_mutex);
      for (const auto& peer : retired) {
        peer->join_threads();
      }
      retired.clear();
    }
  }

  bool running() const { return !stopping.load(); }

  bool sending_any() const {
    std::lock_guard<std::mutex> lock(peers_mutex);
    return std::any_of(peers.begin(), peers.end(), [](const auto& peer) {
      if (!peer || !peer->alive.load()) return false;
      std::lock_guard<std::mutex> queue_lock(peer->queue_mutex);
      return peer->writing || peer->has_work_locked();
    });
  }

  std::vector<std::string> peer_endpoints() const {
    std::vector<std::string> result;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (peer && peer->usable()) {
        result.push_back(peer->endpoint);
      }
    }
    return result;
  }

  std::vector<PeerInfo> peers_info() const {
    std::vector<PeerInfo> result;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (peer && peer->usable()) {
        result.push_back(PeerInfo{peer->remote_name, peer->remote_id, peer->endpoint});
      }
    }
    return result;
  }

  std::map<std::string, std::string> remote_topic_types() {
    std::lock_guard<std::mutex> lock(latched_mutex);
    return remote_topics;
  }

  void request_remote_topics() {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (peer && peer->usable()) {
        send_control(*peer, "__discover_request", "");
      }
    }
  }

  std::vector<std::string> remote_services() const {
    std::set<std::string> names;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (!peer || !peer->usable()) {
        continue;
      }
      std::lock_guard<std::mutex> service_lock(peer->services_mutex);
      for (const auto& entry : peer->services) names.insert(entry.first.first);
    }
    return {names.begin(), names.end()};
  }

  void accept_loop() {
    while (!stopping.load()) {
      // poll로 기다려 종료 플래그를 스스로 본다 (macOS는 리슨 소켓 shutdown으로 accept가 깨지 않는다).
      pollfd waiting{listen_fd, POLLIN, 0};
      const int ready = ::poll(&waiting, 1, 200);
      if (ready <= 0 || (waiting.revents & POLLIN) == 0) {
        continue;
      }
      sockaddr_in address{};
      socklen_t length = sizeof(address);
      const int fd = ::accept(listen_fd, reinterpret_cast<sockaddr*>(&address), &length);
      if (fd < 0) {
        if (stopping.load()) {
          return;
        }
        continue;
      }
      if (stopping.load()) {
        ::close(fd);
        return;
      }
      {
        std::lock_guard<std::mutex> lock(peers_mutex);
        const std::string host = host_text(address.sin_addr) + ":";
        std::size_t pending = 0, from_host = 0;
        for (const auto& p : peers)
          if (p && p->alive.load() && !p->ready.load()) ++pending, from_host += p->endpoint.rfind(host, 0) == 0;
        if (pending >= kMaxPendingPeers || from_host >= kMaxPendingPerHost) {
          ::close(fd);  // 핸드셰이크 중인 연결이 이미 가득 (전체 · 이 주소): 받지 않는다
          continue;
        }
      }
      configure_socket(fd);
      if (options.socket_send_buffer > 0) {
        const int send_buffer = static_cast<int>(options.socket_send_buffer);
        (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
      }
      auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(host_text(address.sin_addr), ntohs(address.sin_port)), options.security_on());
      peer->inbound = true;
      add_peer(peer);
      send_hello(*peer);  // start 보다 먼저 큐에: 읽기 스레드가 상대 hello 를 먼저 처리하면 내 hello 앞에 다른 프레임이 나가 거절된다
      peer->start();
    }
  }

  // ---- 붙어 가는 서버의 자리 · 예비 ----
  struct Endpoint {
    std::string host;
    std::uint16_t port = 0;
    std::optional<Key> key;
  };
  // 잘못된 것은 여기서 던진다
  Endpoint endpoint_of(const PeerServer& given) const {
    Endpoint out;
    if (!parse_endpoint(given.address, out.host, out.port) ||
        std::any_of(given.address.begin(), given.address.end(), [](unsigned char c) { return c <= ' ' || c == 0x7f; }))
      throw i18n::ErrorOf<std::invalid_argument>("srf-engine.common.wrong_address_host_port");
    check_security_said(!given.public_key.empty());
    if (options.security_on()) {
      out.key = parse_public_key(given.public_key, "서버 " + given.address);
      check_own_key();
    }
    return out;
  }
  static bool same_place(const PeerServer& a, const PeerServer& b) {
    std::string host, other_host;
    std::uint16_t port = 0, other_port = 0;
    return parse_endpoint(a.address, host, port) && parse_endpoint(b.address, other_host, other_port) && host == other_host && port == other_port;
  }
  // 이름이나 주소로. servers_mutex 를 쥐고 부른다
  std::vector<PeerServer>::iterator find_known(const std::string& server) {
    const auto by_name = std::find_if(known.begin(), known.end(), [&](const PeerServer& other) { return other.name == server; });
    return by_name != known.end() ? by_name : std::find_if(known.begin(), known.end(), [&](const PeerServer& other) { return same_place(other, server); });
  }
  std::shared_ptr<Server> find_place(const std::string& name) {
    const auto at = std::find_if(servers.begin(), servers.end(), [&](const auto& other) { return other->name == name; });
    return at == servers.end() ? nullptr : *at;
  }
  // name: 그 예비를 둘 서버 (빈 글 = 붙어 온 App 들에게 알려 줄 것). servers_mutex 를 쥐고 부른다 (만들 때는 아직 혼자다)
  void check_fallback(const std::string& name, const PeerFallback& fallback) const {
    const std::string where = name.empty() ? "fallback" : "서버 '" + name + "' 의 fallback";
    if (fallback.servers.empty()) throw std::invalid_argument(where + ".servers 가 비었다: 대신 붙을 서버의 이름을 적는다");
    for (const auto& each : fallback.servers) {
      const auto at = std::find_if(known.begin(), known.end(), [&](const PeerServer& other) { return other.name == each; });
      if (at == known.end()) throw std::invalid_argument(where + ".servers: '" + each + "' 는 servers 에 없는 이름이다");
      if (each == name) throw std::invalid_argument(where + ".servers 에 자기 자신이 있다");
      (void)endpoint_of(*at);
    }
    check_when(where, fallback.when);
  }
  static void check_when(const std::string& where, const PeerFallback::When& when) {
    const auto within = [](double value, double low) { return value >= low && value <= 3600.0; };  // NaN 도 거른다
    if (!within(when.leave.silent, 1.0)) throw std::invalid_argument(where + ".when.leave.silent 는 1 ~ 3600 초다");
    if (when.leave.slow && (!within(when.leave.slow->over, 0.001) || !within(when.leave.slow->lasting, 1.0))) throw std::invalid_argument(where + ".when.leave.slow 는 over 0.001 ~ 3600 초, for 1 ~ 3600 초다");
    if (!within(when.next, 1.0)) throw std::invalid_argument(where + ".when.next 는 1 ~ 3600 초다");
    if (when.return_after && !within(*when.return_after, 1.0)) throw std::invalid_argument(where + ".when.return 은 1 ~ 3600 초다");
  }

  void learn_locked(const PeerServer& given) {
    if (std::any_of(known.begin(), known.end(), [&](const PeerServer& other) { return other.name == given.name || same_place(other, given); })) throw std::invalid_argument("이미 있음 (" + given.name + ")");
    if (given.fallback) check_fallback(given.name, *given.fallback);
    known.push_back(given);
  }
  // 자리를 만들고 붙기 시작한다 (붙기를 기다리지 않는다)
  //   adding: 모르던 서버여야 하고, known 에도 적는다
  std::shared_ptr<Server> open_place(PeerServer given, bool adding = false) {
    (void)endpoint_of(given);  // 스레드 안에서는 받을 곳이 없다
    auto server = std::make_shared<Server>();
    if (given.name.empty()) given.name = given.address;
    server->name = given.name;
    server->fresh = adding;
    server->home = server->at = given;
    std::lock_guard<std::mutex> lock(servers_mutex);
    if (stopping.load()) throw std::runtime_error("App 이 꺼지는 중이다");
    if (std::any_of(servers.begin(), servers.end(), [&](const auto& other) { return other->name == server->name || same_place(other->home, given) || same_place(other->at, given); }))
      throw std::invalid_argument("이미 있음 (" + given.address + ")");
    if (adding) learn_locked(given);
    std::erase_if(left_servers, [](const auto& old) { return old->done.load() && (old->thread.join(), true); });
    server->thread = std::thread([this, server] {
      connect_loop(*server);
      server->done = true;
    });
    servers.push_back(server);
    return server;
  }
  // 자리를 없애고 끊게 한다. 이미 없앤 것이면 false. servers_mutex 를 쥐고 부른다
  bool drop_locked(const std::shared_ptr<Server>& server) {
    if (std::erase(servers, server) == 0) return false;
    left_servers.push_back(server);
    server->leave = true;
    return true;
  }
  // 자리를 만들고, 서로 확인하고 붙을 때까지 기다린다. 못 붙으면 없애고 까닭을 던진다
  std::shared_ptr<Server> attach_place(const PeerServer& given, bool adding = false) {
    if (!started) throw std::runtime_error("네트워크가 꺼진 App 이다");
    const auto server = open_place(given, adding);
    const auto until = std::chrono::steady_clock::now() + kAttachTimeout;
    const char* why = nullptr;
    while (!stopping.load() && !server->leave.load()) {
      {
        std::lock_guard<std::mutex> lock(servers_mutex);
        if (server->peer && server->peer->usable()) return server;
      }
      if ((why = server->why.load()) != nullptr) break;
      if (std::chrono::steady_clock::now() >= until) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::lock_guard<std::mutex> lock(servers_mutex);
    const bool mine = drop_locked(server);
    if (mine && server->fresh) std::erase_if(known, [&](const PeerServer& other) { return other.name == server->name; });
    throw std::runtime_error(stopping.load() ? "App 이 꺼지는 중이다" : !mine ? "붙는 동안 뺐다" : why != nullptr ? why : kTimedOut);
  }
  void add_server(PeerServer given) {
    if (given.name.empty()) given.name = given.address;
    if (given.connect) {
      (void)attach_place(given, true);
      return;
    }
    (void)endpoint_of(given);
    std::lock_guard<std::mutex> lock(servers_mutex);
    learn_locked(given);
  }
  void remove_server(const std::string& name) {
    std::lock_guard<std::mutex> lock(servers_mutex);
    const auto at = find_known(name);
    if (at == known.end()) throw std::invalid_argument("그런 서버가 없다");
    const auto uses = [&](const std::optional<PeerFallback>& fallback) { return fallback && std::count(fallback->servers.begin(), fallback->servers.end(), at->name) != 0; };
    for (const auto& other : known)
      if (uses(other.fallback)) throw std::invalid_argument("'" + other.name + "' 의 fallback 이 쓰고 있다: 그것부터 바꾼다");
    if (uses(options.fallback)) throw std::invalid_argument("이 App 이 알려 주는 fallback 이 쓰고 있다: 그것부터 바꾼다");
    if (const auto place = find_place(at->name)) drop_locked(place);
    known.erase(at);
  }
  void move_server(PeerServer to) {
    std::shared_ptr<Server> old;
    PeerServer before;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      if (servers.size() != 1) throw std::invalid_argument("붙어 가는 서버가 하나일 때만 옮긴다 (지금 " + std::to_string(servers.size()) + " 개) — 더하기 · 빼기를 쓴다");
      old = servers.front();
      const auto at = find_known(old->name);
      before = at == known.end() ? old->home : *at;
    }
    to.name = to.address, to.fallback.reset();
    const auto fresh = attach_place(to);
    std::shared_ptr<Peer> peer;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      drop_locked(old);
      if (before.name != before.address) to.name = before.name;  // 자리의 이름은 그대로, 주소만 바뀐다
      to.fallback = before.fallback;
      std::erase_if(known, [&](const PeerServer& other) { return other.name == before.name || other.name == to.name; });
      known.push_back(to);
      fresh->name = to.name;
      peer = fresh->peer;
    }
    if (peer) {
      std::lock_guard<std::mutex> lock(peers_mutex);
      peer->place = to.name;
    }
    renew_relay();
  }
  void connect_server(const std::string& name) {
    PeerServer server;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      const auto at = find_known(name);
      if (at == known.end()) throw std::invalid_argument("그런 서버가 없다");
      server = *at;
    }
    (void)attach_place(server);
  }
  // 예비로 옮겨 간 자리를 지금 원래 서버로. 붙을 때까지 기다린다. 못 붙으면 있던 데에 그대로 두고 던진다
  void return_server(const std::string& name) {
    std::shared_ptr<Server> place;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      const auto at = find_known(name);
      if (at == known.end()) throw std::invalid_argument("그런 서버가 없다");
      if (!(place = find_place(at->name))) throw std::invalid_argument("붙어 있지 않다");
      if (same_place(place->at, place->home)) throw std::invalid_argument("이미 제자리다");
    }
    place->homing = Server::Homing::asked;
    const auto until = std::chrono::steady_clock::now() + kAttachTimeout + std::chrono::seconds(1);
    while (!stopping.load() && !place->leave.load() && place->homing.load() != Server::Homing::failed && std::chrono::steady_clock::now() < until) {
      {
        std::lock_guard<std::mutex> lock(servers_mutex);
        if (same_place(place->at, place->home)) return void(place->homing = Server::Homing::none);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    place->homing = Server::Homing::none;
    throw std::runtime_error("원래 서버에 붙지 못했다: 있던 데에 그대로 있다 (까닭은 로그에)");
  }
  void disconnect_server(const std::string& name) {
    std::lock_guard<std::mutex> lock(servers_mutex);
    const auto at = find_known(name);
    if (at == known.end()) throw std::invalid_argument("그런 서버가 없다");
    const auto place = find_place(at->name);
    if (!place) throw std::invalid_argument("붙어 있지 않다");
    drop_locked(place);
  }
  void set_fallback(const std::string& name, const std::optional<PeerFallback>& fallback) {
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      if (name.empty()) {
        if (!options.security_on()) throw std::invalid_argument("보안을 켠 App 만 예비를 알려 준다 (network.security): 받는 쪽이 누구의 말인지 확인하지 못한다");
        if (fallback) check_fallback({}, *fallback);
        options.fallback = fallback;
      } else {
        const auto at = find_known(name);
        if (at == known.end()) throw std::invalid_argument("그런 서버가 없다");
        if (fallback) check_fallback(at->name, *fallback);
        at->fallback = fallback;
        return;
      }
    }
    std::vector<std::shared_ptr<Peer>> to;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) if (peer && peer->inbound && peer->usable()) to.push_back(peer);
    }
    tell_fallback(to, true);
  }

  static Json fallback_json(const std::vector<std::string>& servers, const PeerFallback::When& when) {  // app.yaml 과 같은 꼴
    Json out = Json::object(), list = Json::array(), times = Json::object(), leave = Json::object();
    for (const auto& server : servers) list.push(server);
    leave["silent"] = when.leave.silent;
    if (when.leave.slow) {
      Json slow = Json::object();
      slow["over"] = when.leave.slow->over;
      slow["for"] = when.leave.slow->lasting;
      leave["slow"] = slow;
    }
    times["leave"] = leave;
    times["next"] = when.next;
    if (when.return_after) times["return"] = *when.return_after;
    out["servers"] = list;
    out["when"] = times;
    return out;
  }
  // __fallback: 이 App 이 안 되면 갈 서버들을 붙어 온 App 에게. 받는 쪽은 이 App 을 공개키로 확인했을 때만 듣는다. empty_too: 없앤 것도 알린다
  void tell_fallback(const std::vector<std::shared_ptr<Peer>>& to, bool empty_too = false) {
    if (!options.security_on()) return;
    Json out = Json::object();
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      if (!options.fallback && !empty_too) return;
      const auto fallback = options.fallback.value_or(PeerFallback{});
      out = fallback_json({}, fallback.when);
      Json list = Json::array();
      for (const auto& name : fallback.servers) {
        const auto at = find_known(name);
        if (at == known.end()) continue;
        Json one = Json::object();
        one["address"] = at->address;
        one["public_key"] = at->public_key;
        list.push(one);
      }
      out["servers"] = list;
    }
    const std::string text = out.dump();
    for (const auto& peer : to) send_control(*peer, "__fallback", text);
  }
  void on_fallback(Peer& peer, const std::string& text) {
    if (peer.inbound || !options.security_on() || !peer.auth_ok) return;  // 내가 고르고 공개키로 확인한 서버의 말만
    const auto json = Json::parse(text);
    std::vector<PeerServer> list;
    PeerFallback::When when;
    try {
      if (!json || !(*json)["servers"].is_array() || (*json)["servers"].as_array().size() > 16) throw std::invalid_argument("모양이 다르다");
      for (const auto& one : (*json)["servers"].as_array()) {
        list.emplace_back(one["address"].as_string(), one["public_key"].as_string());
        list.back().name = list.back().address;
        (void)endpoint_of(list.back());
        if (parse_public_key(list.back().public_key, "서버 " + list.back().address) == keys.open) list.pop_back();  // 조장끼리 서로를 예비로 알릴 때: 나 자신에게 붙을 수는 없다
      }
      const Json &times = (*json)["when"], &leave = times["leave"];
      when.leave.silent = leave["silent"].as_double(when.leave.silent);
      if (leave["slow"].is_object()) when.leave.slow = {leave["slow"]["over"].as_double(), leave["slow"]["for"].as_double()};
      when.next = times["next"].as_double(when.next);
      if (times["return"].is_number()) when.return_after = times["return"].as_double();
      check_when("fallback", when);
    } catch (const std::exception& error) {
      system_log(LogLevel::Warn, "srf.net", "'%s' 이 알려 준 예비 서버를 쓰지 않는다: %s", peer.remote_name.c_str(), error.what());
      return;
    }
    std::lock_guard<std::mutex> lock(servers_mutex);
    peer.handed = std::move(list);
    peer.handed_when = when;
    system_log(LogLevel::Info, "srf.net", "'%s' 이 예비 서버 %zu 개를 알려 줬다", peer.remote_name.c_str(), peer.handed->size());
    for (const auto& server : servers)
      if (server->peer.get() == &peer) server->handed = peer.handed, server->handed_when = when;
  }

  // 이 자리의 지금 예비: 지금 것 다음부터 한 바퀴 (원래 서버도 든다). 이미 다른 자리가 붙은 서버는 뺀다. servers_mutex 를 쥐고 부른다
  std::pair<std::vector<PeerServer>, PeerFallback::When> others_locked(const Server& place) {
    std::vector<PeerServer> ring{place.home};
    PeerFallback::When when;
    const auto add = [&](const PeerServer& server) {
      if (std::none_of(ring.begin(), ring.end(), [&](const PeerServer& other) { return same_place(other, server); })) ring.push_back(server);
    };
    if (place.handed && !place.handed->empty()) {
      when = place.handed_when;
      for (const auto& server : *place.handed) add(server);
    } else if (const auto mine = find_known(place.name); mine != known.end() && mine->fallback) {
      when = mine->fallback->when;
      for (const auto& name : mine->fallback->servers)
        if (const auto at = find_known(name); at != known.end()) add(*at);
    }
    const auto now = std::find_if(ring.begin(), ring.end(), [&](const PeerServer& other) { return same_place(other, place.at); });
    if (now != ring.end()) std::rotate(ring.begin(), now + 1, ring.end()), ring.pop_back();  // 지금 것은 뺀다. 목록이 바뀌어 거기 없으면 처음부터
    std::erase_if(ring, [&](const PeerServer& server) {
      return std::any_of(servers.begin(), servers.end(), [&](const auto& other) { return other.get() != &place && (same_place(other->at, server) || (!other->trying.empty() && same_place(other->trying, server))); });
    });
    return {std::move(ring), when};
  }

  // 붙어 본다 (서로 확인하기를 기다리지 않는다). 닿지 않으면 nullptr
  std::shared_ptr<Peer> dial(const PeerServer& to, const std::string& place, const std::function<bool()>& stop) {
    const auto [host, port, key] = endpoint_of(to);
    const int fd = connect_to(host, port, stop);
    if (fd < 0) return nullptr;
    configure_socket(fd);
    if (options.socket_send_buffer > 0) {
      const int send_buffer = static_cast<int>(options.socket_send_buffer);
      (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
    }
    auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(host, port), key.has_value(), key);
    peer->place = place;
    add_peer(peer);
    send_hello(*peer);  // start 보다 먼저 (accept 쪽과 같은 까닭)
    peer->start();
    return peer;
  }

  // 밀린 것을 보내고 떠난다. 닫는 것은 부른 쪽이 한다
  void say_goodbye(const std::shared_ptr<Peer>& peer) {
    if (stopping.load() || !peer->connected()) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // "빼라" 는 요청의 답이 이 연결로 갈 수 있다: 큐에 들 틈
    long long until = steady_ns() + 10'000'000'000;
    const auto wait = [&](const auto& done) {
      while (!done() && !stopping.load() && peer->alive.load() && steady_ns() < until) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };
    const auto flush = [&] {  // 큐가 비면 묻고 답을 기다린다: 그때까지 낸 것은 상대에게 갔다 (커널 · 길의 버퍼에 있던 것도). 걸린 시간을 돌려준다
      const long long began = steady_ns();
      wait([&] { return peer->sent_all(); });
      const long long asked = send_ping(*peer);
      wait([&] { return peer->answered_ns.load() >= asked; });
      return steady_ns() - began;
    };
    // 밀린 것부터 보낸다. 바로 다른 길로 돌리면 새것이 앞질러, 1 초 넘게 늦은 것은 받는 쪽이 버린다 (Sessions::kLate)
    while (flush() > 300'000'000 && !stopping.load() && peer->alive.load() && steady_ns() < until) {}
    peer->leaving = true;  // 이제 새로 내는 것은 다른 길로, 가던 것만 마저
    until = steady_ns() + 2'000'000'000;
    (void)flush();
  }

  // 예비를 차례로 붙어 본다. 되면 이 자리를 옮기고 그 연결을, 아니면 nullptr. below: 왕복이 이것 (ms) 보다 덜 걸려야 한다 (0 = 붙기만 하면). home_only: 원래 서버만 (제자리로)
  std::shared_ptr<Peer> move_over(Server& server, const char* why, double below, const std::function<bool()>& stop, bool home_only = false) {
    std::vector<PeerServer> others;
    PeerFallback::When when;
    std::string name;
    {
      std::lock_guard<std::mutex> lock(servers_mutex);
      std::tie(others, when) = others_locked(server);
      if (home_only) std::erase_if(others, [&](const PeerServer& other) { return !same_place(other, server.home); });
      name = server.name;
    }
    for (const auto& to : others) {
      if (stop()) break;
      {
        std::lock_guard<std::mutex> lock(servers_mutex);
        if (std::any_of(servers.begin(), servers.end(), [&](const auto& other) { return other.get() != &server && (same_place(other->at, to) || (!other->trying.empty() && same_place(other->trying, to))); })) continue;
        server.trying = to.address;
      }
      // 갈 데가 급하면 (지금 서버가 죽었다) 그 서버를 when.next 동안 1 초마다 다시 해 본다. 지금 것이 살아 있으면 한 번만
      const bool again = below == 0.0 && !home_only;
      const long long until = steady_ns() + (home_only ? std::chrono::nanoseconds(kAttachTimeout).count() : static_cast<long long>(when.next * 1e9));
      const std::function<bool()> late = [&] { return stop() || steady_ns() >= until; };
      std::shared_ptr<Peer> peer;
      while (true) {
        peer = dial(to, name, late);
        while (peer && peer->alive.load() && !peer->usable() && !late()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if ((peer && peer->usable()) || !again || late()) break;
        if (peer && !stopping.load()) peer->close();
        for (const long long next = steady_ns() + 1'000'000'000; !late() && steady_ns() < next;) std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      bool good = peer && peer->usable();
      for (int i = 0; good && below > 0.0 && i < 3; ++i) {  // 세 번 물어 모두 빨라야 한다
        const long long asked = send_ping(*peer), limit = asked + static_cast<long long>(below * 1e6);
        while (peer->alive.load() && !stop() && peer->answered_ns.load() < asked && steady_ns() < limit) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        good = peer->alive.load() && peer->answered_ns.load() >= asked && steady_ns() < limit;
      }
      std::lock_guard<std::mutex> lock(servers_mutex);
      server.trying.clear();
      if (!good || stop()) {
        if (peer && !stopping.load()) peer->close();
        continue;
      }
      system_log(LogLevel::Warn, "srf.net", "서버 '%s': %s 에서 %s 로 옮겼다 (%s)", server.name.c_str(), server.at.address.c_str(), to.address.c_str(), why);
      server.at = to;
      server.peer = peer;
      if (peer->handed) server.handed = peer->handed, server.handed_when = peer->handed_when;
      return peer;
    }
    return nullptr;
  }

  void connect_loop(Server& server) {
    const std::function<bool()> stop = [&] { return stopping.load() || server.leave.load(); };
    const auto pause = [&](std::chrono::milliseconds time) {
      for (const auto until = std::chrono::steady_clock::now() + time; !stop() && std::chrono::steady_clock::now() < until;) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    };
    std::mt19937_64 random(origin_id);
    const auto spread = [&](double most) { return std::chrono::milliseconds(static_cast<long long>(1e3 * std::uniform_real_distribution<double>(0.0, most)(random))); };  // 한 서버의 App 들이 한꺼번에 옮겨 가지 않게
    long long word = steady_ns();  // 이 자리의 소식을 마지막으로 들은 때
    std::shared_ptr<Peer> next;    // 옮겨 붙은 연결
    while (!stop()) {
      auto peer = std::exchange(next, nullptr);
      if (!peer) {
        PeerServer at;
        std::string name;
        {
          std::lock_guard<std::mutex> lock(servers_mutex);
          at = server.at, name = server.name;
        }
        const long long began = steady_ns();
        peer = dial(at, name, [&] { return stop() || (steady_ns() - began > 3'000'000'000 && steady_ns() - word > 3'000'000'000 && has_others(server)); });
        if (peer) {
          std::lock_guard<std::mutex> lock(servers_mutex);
          server.peer = peer;
          if (peer->handed) server.handed = peer->handed, server.handed_when = peer->handed_when;
        }
      }
      if (peer) word = std::max(word, peer->ready.load() ? steady_ns() : word);
      long long asked = 0, slow_since = 0;
      long long slow_wait = 0;  // 이 App 만의 덧붙은 기다림
      long long back_since = 0, back_look = 0, back_wait = 0;  // 원래 서버가 이때부터 내내 살아 있다 · 다음에 볼 때
      bool silent = false;
      while (peer && !stop() && peer->alive.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (peer->usable()) word = std::max(word, peer->heard_ns.load());
        PeerFallback::When when;
        PeerServer home;
        bool away = false;
        {
          std::lock_guard<std::mutex> lock(servers_mutex);
          auto [others, given] = others_locked(server);
          if (others.empty()) continue;
          when = given, home = server.home;
          away = std::any_of(others.begin(), others.end(), [&](const PeerServer& other) { return same_place(other, home); });  // 원래 서버가 아닌 데에 있다
        }
        if (server.homing.load() == Server::Homing::asked) {
          if (away && (next = move_over(server, "시켜서 제자리로", 0.0, stop, true))) break;
          server.homing = Server::Homing::failed;
        }
        const long long now = steady_ns(), limit = static_cast<long long>(when.leave.silent * 1e9);
        if (peer->usable() && now - std::max(peer->heard_ns.load(), asked) > limit / 3) asked = send_ping(*peer);  // 조용한 것이 할 말이 없어서인지 묻는다
        if (now - word > limit) {
          pause(spread(1.0));
          if (stop() || (peer->usable() && peer->heard_ns.load() > word)) continue;
          if ((next = move_over(server, "소식이 없다", 0.0, stop))) {
            silent = true;
            break;
          }
          word = steady_ns();  // 갈 데가 없다: 여기서 더 기다려 본다
          continue;
        }
        if (!away || !when.return_after) {
          back_since = 0;
        } else if (now >= back_look) {
          // 살아 있나는 문이 열리는지로 싸게 보고, 정말 되는지는 옮길 때 붙어서 (move_over) 본다
          const auto [host, port, key] = endpoint_of(home);
          const int fd = connect_to(host, port, [&] { return stop() || steady_ns() - now > 1'000'000'000; });
          if (fd >= 0) ::close(fd);
          back_look = now + 1'000'000'000;
          if (fd < 0) back_since = 0;
          else if (back_since == 0) back_since = now, back_wait = spread(std::max(1.0, *when.return_after / 2)).count() * 1'000'000;
          else if (now - back_since >= static_cast<long long>(*when.return_after * 1e9) + back_wait) {
            back_since = 0;
            if ((next = move_over(server, "제자리가 돌아왔다", when.leave.slow ? when.leave.slow->over * 1e3 / 2 : 0.0, stop, true))) break;
          }
        }
        if (!when.leave.slow) {
          slow_since = 0;
          continue;
        }
        const long long answered = peer->answered_ns.load();
        const double rtt = std::max(peer->rtt_last_ms.load(), answered == 0 ? 0.0 : static_cast<double>(now - answered) / 1e6 - 1e3 * std::chrono::duration<double>(kAppsEvery).count());  // 아직 안 온 답도 늦은 것이다
        if (rtt < when.leave.slow->over * 1e3) {
          slow_since = 0;
          continue;
        }
        if (slow_since == 0) slow_since = now, slow_wait = spread(std::max(1.0, when.leave.slow->lasting / 2)).count() * 1'000'000;
        if (now - slow_since < static_cast<long long>(when.leave.slow->lasting * 1e9) + slow_wait) continue;
        slow_since = 0;
        if ((next = move_over(server, "느리다", std::min(when.leave.slow->over * 1e3, rtt / 2), stop))) break;  // 반보다 덜 걸려야 옮긴다. 아니면 다시 그만큼 지켜본다
      }
      if (peer) {
        if (!silent) say_goodbye(peer);  // 뺐거나 느려서 옮겼다. 소식이 없는 것은 기다려도 받지 않는다
        if (stopping.load()) return;     // 마저 보내고 닫는 것은 shutdown 이 한다. 여기서 닫으면 큐에 남은 마지막 말이 사라진다
        peer->close();
      }
      if (next) {
        word = steady_ns();
        continue;
      }
      const char* why = peer ? peer->why.load() : kUnreachable;
      server.why = why;
      if (stop()) return;
      double silent_after = 0.0;
      bool others = false;
      {
        std::lock_guard<std::mutex> lock(servers_mutex);
        const auto [list, given] = others_locked(server);
        others = !list.empty(), silent_after = given.leave.silent;
      }
      // 자기 자신은 다시 붙어도 자기 자신이다. 아주 그만두지는 않는다: 그 id 는 확인 전에 상대가 댄 것이라, 한 번 속아 영영 안 붙게 되지 않게
      pause(std::chrono::seconds(why == kItself && !others ? 60 : 1));
      if (others && static_cast<double>(steady_ns() - word) > silent_after * 1e9) {
        pause(spread(1.0));
        next = move_over(server, why != nullptr ? why : "끊겼다", 0.0, stop);
      }
    }
    if (next && !stopping.load()) next->close();
  }
  bool has_others(const Server& server) {
    std::lock_guard<std::mutex> lock(servers_mutex);
    return !others_locked(server).first.empty();
  }

  void add_peer(const std::shared_ptr<Peer>& peer) {
    peer->heard_ns = steady_ns();
    std::lock_guard<std::mutex> lock(peers_mutex);
    peers.push_back(peer);
  }

  void retire(const std::shared_ptr<Peer>& peer) {
    if (!peer || peer->retired.exchange(true)) {
      return;
    }
    if (!stopping.load()) {
      if (!peer->inbound) renew_relay();
      share_links();  // 내 직접 연결이 바뀌었다
      forget_unreachable();
    }
    {
      std::lock_guard<std::mutex> lock(retired_mutex);
      retired.push_back(peer);
    }
    retired_cv.notify_all();
    // 이 peer 를 거쳐 닿던 구독 · 서비스를 다른 peer 들에게서 내린다
    if (!stopping.load()) {
      propagate_subscriptions();
      advertise_services();
      Ads before;
      {
        std::lock_guard<std::mutex> lock(peer->subscription_mutex);
        before = peer->subscription_apps;
      }
      replay_around(before, {});
    }
  }

  // 같은 App 이 다시 켜져 붙었는데 (전원이 나갔다 들어온 로봇) 옛 연결은 아직 끊긴 줄 모른다: 이름이 같고 열쇠 (보안을 끄면 주소) 가 같은 옛 연결에 바로 물어보고, 1 초 안에 아무것도 안 오면 끊는다.
  //   그 사이 이 이름의 서비스는 주인이 둘로 보인다. 살아 있는 같은 이름의 App 은 답하므로 남는다
  void doubt_older(const Peer& fresh) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    const auto host = [](const Peer& peer) { return peer.endpoint.substr(0, peer.endpoint.rfind(':')); };
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == &fresh || !peer->usable() || !peer->inbound || peer->remote_id == fresh.remote_id || peer->remote_name != fresh.remote_name) continue;
      if (options.security_on() ? peer->remote_key != fresh.remote_key : host(*peer) != host(fresh)) continue;
      peer->doubted_ns = steady_ns();
      send_ping(*peer);
    }
  }
  void close_silent() {
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      const long long since = peer ? peer->doubted_ns.load() : 0;
      if (since == 0 || steady_ns() - since < 1'000'000'000) continue;
      peer->doubted_ns = 0;
      if (peer->heard_ns.load() > since || !peer->alive.load()) continue;
      system_log(LogLevel::Info, "srf.net", "%s 연결 끊음: '%s' 이 새로 붙었고 이 연결은 답이 없다", peer->endpoint.c_str(), tag(peer->remote_id).c_str());
      peer->close();
    }
  }

  void reap_loop() {
    auto last_sweep = std::chrono::steady_clock::now();
    auto last_apps = last_sweep - kAppsEvery;
    while (true) {
      // 1 s 마다 쓸기 — 끊긴 peer 가 계속 와도 (정리할 것이 늘 있어도) 빠지지 않게
      if (const auto now = std::chrono::steady_clock::now(); now - last_sweep >= std::chrono::seconds(1)) {
        last_sweep = now;
        close_stale_handshakes();
        close_silent();
        expire_relayed_rpcs();
        forget_idle_origins();
        if (options.security_on()) sweep_sessions();
        warn_locked_apps();
        if (now - last_apps >= kAppsEvery && !stopping.load()) {
          measure_links(std::chrono::duration<double>(now - last_apps).count());
          share_clocks();
          publish_diagnostics();
          warn_unmatched_filters();
          share_new_topics();
          send_lists();  // 세션이 살아 있다는 표시도 겸한다
          last_apps = now;  // 구독한 peer 에게만 간다 — 아무도 안 받으면 JSON 한 번 만드는 값뿐
          context.topics().publish(kAppsTopic, msgs::String{graph_json(false)});
        }
      }
      std::shared_ptr<Peer> peer;
      {
        std::unique_lock<std::mutex> lock(retired_mutex);
        retired_cv.wait_for(lock, std::chrono::seconds(1), [this] { return stopping.load() || !retired.empty() || way_cut.load() || new_topic.load(); });
        if (!retired.empty()) {
          peer = retired.front();
          retired.pop_front();
        } else if (stopping.load()) {
          return;
        }
      }
      if (new_topic.load() && !stopping.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));  // App 이 뜨며 한꺼번에 처음 내는 토픽들을 모아 한 번에
        new_topic = false;
        share_new_topics();
      }
      if (way_cut.exchange(false) && !stopping.load()) {  // 읽기 스레드가 끝나기를 기다리지 않고, 그 길로 닿던 구독 · 서비스를 이웃에게서 내린다: 이 App 을 거쳐 보내던 App 이 다른 길을 고르게
        propagate_subscriptions();
        advertise_services();
      }
      if (!peer) {
        continue;
      }
      peer->join_threads();
      std::lock_guard<std::mutex> lock(peers_mutex);
      peers.erase(std::remove(peers.begin(), peers.end(), peer), peers.end());
    }
  }

  // kHandshakeTimeout 안에 ready 가 안 된 연결을 끊는다 (읽기 스레드가 깨어나 retire 한다)
  void close_stale_handshakes() {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers)
      if (peer && peer->alive.load() && !peer->ready.load() && now - peer->created > kHandshakeTimeout) {
        system_log(LogLevel::Warn, "srf.net", "%s 연결 끊음: %lld 초 안에 핸드셰이크를 끝내지 않았다", peer->endpoint.c_str(),
                   static_cast<long long>(kHandshakeTimeout.count()));
        peer->close();
      }
  }

  void forget_idle_origins() {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(seen_mutex);
    for (auto* each : {&seen, &confirmed_seen}) std::erase_if(*each, [&](const auto& entry) { return now - entry.second.last > kSeenIdle; });
  }

  void expire_relayed_rpcs() {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(rpc_mutex);
    for (auto it = rpc_relayed.begin(); it != rpc_relayed.end();) it = it->second.deadline < now ? rpc_relayed.erase(it) : std::next(it);
  }

  std::chrono::steady_clock::time_point relay_deadline() const {
    return std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::max(60.0, 2.0 * options.rpc_timeout_sec)));
  }

  // 이 번호의 요청을 이 연결로 보냈나 (내가 부른 것 · 중계한 것). rpc_mutex 를 쥐고 부른다
  bool asked_locked(const Peer& from, std::uint32_t id) const {
    const auto same = [&](const std::weak_ptr<Peer>& asked) { return asked.lock().get() == &from; };
    if (const auto pending = rpc_pending.find(id); pending != rpc_pending.end()) return std::any_of(pending->second.asked.begin(), pending->second.asked.end(), same);
    const auto relayed = rpc_relayed.find(id);
    return relayed != rpc_relayed.end() && same(relayed->second.asked);
  }

  // 이 부름의 큰 요청이나 답이 아직 가고 있다: 기다림을 처음부터 다시 센다. 중계한 것이면 요청한 쪽에 잇는다
  //   도장은 없다: 가운데 App 이 지어내면 부른 쪽이 더 기다릴 뿐이다
  void rpc_moving(const Peer& from, std::uint32_t id) {
    std::shared_ptr<Peer> requester;
    std::uint32_t their_id = 0;
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      if (!asked_locked(from, id)) return;
      if (const auto pending = rpc_pending.find(id); pending != rpc_pending.end()) {
        pending->second.heard = std::chrono::steady_clock::now();
      } else if (const auto relayed = rpc_relayed.find(id); relayed != rpc_relayed.end()) {
        relayed->second.deadline = relay_deadline();
        requester = relayed->second.requester.lock(), their_id = relayed->second.request_id;
      }
    }
    if (requester && requester->usable()) requester->send(rpc_progress(their_id), Peer::WhenFull::drop);
  }

  // 지금 닿는 App 모두 (직접 붙은 것 + 거쳐 닿는 것 — App 마다 내는 srf/apps/<id> 의 주인)
  std::set<std::uint64_t> reachable_apps() {
    std::set<std::uint64_t> ids;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (!peer || !peer->usable()) continue;
      ids.insert(peer->remote_id);
      std::lock_guard<std::mutex> services_lock(peer->services_mutex);
      for (const auto& [key, hops] : peer->services)
        if (key.first.rfind(kGraphServicePrefix, 0) == 0) ids.insert(key.second);
    }
    return ids;
  }

  void refuse_ambiguous(const AppFilter& to) {
    if (std::any_of(to.entries().begin(), to.entries().end(), [](const AppEntry& entry) { return entry.id_digits > 0 && entry.id_digits < 16; })) detail::refuse_ambiguous(to, reachable_apps());
  }
  // 이 서비스의 주인 App 들 중 to 에 맞는 것 (이 App 도). 보안이 켜져 있으면 공개키를 아는 App 이 먼저다: 확인되지 않은 App 이 같은 이름을 알려 부름을 막지 못하게
  std::set<std::uint64_t> owners(const std::string& service, const AppFilter& to) {
    std::set<std::uint64_t> out;
    if (context.services().has_service(service) && to.matches(origin_id)) out.insert(origin_id);
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) {
        if (!peer || !peer->usable()) continue;
        std::lock_guard<std::mutex> services_lock(peer->services_mutex);
        for (auto it = peer->services.lower_bound({service, 0}); it != peer->services.end() && it->first.first == service; ++it)
          if (to.matches(it->first.second)) out.insert(it->first.second);
      }
    }
    if (!options.security_on()) return out;
    const auto known = known_apps();
    std::set<std::uint64_t> sure;
    for (const auto app : out)
      if (app == origin_id || known.of(app)) sure.insert(app);
    // 이름은 소문일 수 있다 (__apps): 세션으로 확인된 App 과 같은 이름을 댄, 확인 안 된 App 은 뺀다
    std::set<std::string> proven;
    for (const auto app : sure)
      if (app == origin_id || sessions.opened(app)) proven.insert(app_name(app));
    std::erase_if(sure, [&](std::uint64_t app) { return app != origin_id && proven.count(app_name(app)) != 0 && !sessions.opened(app); });
    return sure.empty() ? out : sure;
  }

  // ---- 무엇을 누구 사이에 넘기나 (relay) ----
  // 켜진 채로 바뀐다 (set_relay, 서버 자리의 App 이 바뀜): 한 벌을 만들어 통째로 갈아 끼운다
  struct RelayRules {
    PeerRelay given;
    AppFilter apps;                  // given.filter.apps
    std::set<std::uint64_t> places;  // given.filter.servers · all_servers 의 자리에 지금 붙은 App 들
    [[nodiscard]] bool any() const { return given.filter.any(); }
    [[nodiscard]] bool listed(std::uint64_t app) const { return (!apps.any() && apps.matches(app)) || places.count(app) != 0; }
  };
  mutable std::mutex relay_mutex;
  std::shared_ptr<const RelayRules> relay_rules;  // relay_mutex
  std::shared_ptr<const RelayRules> relay_now() const {
    std::lock_guard<std::mutex> lock(relay_mutex);
    return relay_rules;
  }
  void check_relay(const PeerRelay& given) {
    std::lock_guard<std::mutex> lock(servers_mutex);
    for (const auto& name : given.filter.servers)
      if (std::none_of(known.begin(), known.end(), [&](const PeerServer& server) { return server.name == name; })) throw std::invalid_argument("relay.filter.servers: '" + name + "' 는 servers 에 없는 이름이다");
  }
  std::shared_ptr<const RelayRules> rules_of(const PeerRelay& given) {  // 잘못된 글이면 던진다
    auto rules = std::make_shared<RelayRules>();
    rules->given = given;
    rules->apps = AppFilter(given.filter.apps);
    refuse_nodes(rules->apps, "relay.filter.apps");  // 서비스 · 구독 광고에는 노드가 없어 "그 노드 것만" 을 지킬 수 없고, 노드 이름은 확인된 것이 아니다
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers)
      if (peer && !peer->inbound && peer->connected() && !peer->retired.load() && (given.filter.all_servers || std::count(given.filter.servers.begin(), given.filter.servers.end(), peer->place) != 0)) rules->places.insert(peer->remote_id);
    return rules;
  }
  std::mutex relay_change_mutex;  // 만들고 갈아 끼우는 것을 한 번에 하나씩: 늦은 것이 새것을 덮지 않게
  // given 이 없으면 서버 자리에 붙은 App 이 바뀐 것: filter.servers 의 뜻을 다시 정한다
  void renew_relay(const PeerRelay* given = nullptr) {
    if (given != nullptr) check_relay(*given);
    {
      std::lock_guard<std::mutex> change(relay_change_mutex);
      const auto now = relay_now();
      if (given == nullptr && now->given.filter.servers.empty() && !now->given.filter.all_servers) return;
      auto rules = rules_of(given != nullptr ? *given : now->given);
      if (given == nullptr && rules->places == now->places) return;
      std::lock_guard<std::mutex> lock(relay_mutex);
      relay_rules = std::move(rules);
    }
    propagate_subscriptions();
    advertise_services();
  }
  static Json relay_json(const RelayRules& rules) {
    const auto list = [](const std::vector<std::string>& names) {
      Json out = Json::array();
      for (const auto& name : names) out.push(name);
      return out;
    };
    Json out = Json::object(), filter = Json::object();
    filter["apps"] = list(rules.given.filter.apps);
    filter["servers"] = rules.given.filter.all_servers ? Json(true) : list(rules.given.filter.servers);
    out["enabled"] = rules.given.enabled;
    out["filter"] = filter;
    return out;
  }
  // App 을 알아보는 정보 (자기 소개 토픽 · 서비스): 늘 넘긴다
  static bool about_app(const std::string& name) { return name == kAppsTopic || name.rfind(kGraphServicePrefix, 0) == 0; }
  static bool about_topic(const std::string& name) { return name == kAppsTopic; }  // 토픽은 이것 하나다: "srf/apps/…" 이름의 토픽을 지어내 확인을 비켜 가지 못하게
  // 처음 보낸 App 과 마지막 받는 App 으로 본다 (서비스는 부른 App 과 주인)
  bool relays_topic(const std::string& topic, std::uint64_t sender, std::uint64_t receiver) const { return about_topic(topic) || relays("", sender, receiver); }
  bool relays(const std::string& name, std::uint64_t sender, std::uint64_t receiver) const {
    if (about_app(name)) return true;
    const auto rules = relay_now();
    return rules->given.enabled && (rules->any() || rules->listed(sender) || rules->listed(receiver));
  }
  // 다른 App 의 구독 · 서비스를 이 peer 에게 알릴지: 주인이 목록에 있거나, 이 peer 쪽에 목록의 App 이 있을 때 (실제로 넘길지는 프레임마다 relays 가 다시 본다)
  std::function<bool(const std::string&, std::uint64_t)> advertises_to(Peer& peer) {
    const auto rules = relay_now();
    bool all = rules->given.enabled && (rules->any() || rules->listed(peer.remote_id));
    if (rules->given.enabled && !all) {
      std::lock_guard<std::mutex> lock(peer.services_mutex);
      all = std::any_of(peer.services.begin(), peer.services.end(), [&](const auto& entry) { return about_app(entry.first.first) && rules->listed(entry.first.second); });
    }
    return [rules, all, id = peer.remote_id, known = std::map<std::uint64_t, bool>{}](const std::string& name, std::uint64_t owner) mutable {
      if (owner == id) return false;  // 그 peer 자신의 것
      if (all || about_app(name)) return true;
      if (!rules->given.enabled) return false;
      const auto [at, fresh] = known.try_emplace(owner, false);
      if (fresh) at->second = rules->listed(owner);
      return at->second;
    };
  }
  // 목록의 App 이 어느 쪽에 있는지가 바뀌었을 수 있다 (새 이름 · 새 App): 광고를 다시 계산한다 (바뀐 쪽에만 나간다)
  void relay_filter_changed() {
    if (relay_now()->any()) return;
    propagate_subscriptions();
    advertise_services();
  }
  // id 를 적은 항목인데 닿는 App 중 맞는 것이 없으면 한 번 알린다 (App 을 다시 켜 id 가 바뀐 것을 모르고 막혀 있지 않게)
  std::set<std::size_t> unmatched_filters;  // reap 스레드만
  void warn_unmatched_filters() {
    const auto rules = relay_now();
    const auto& relay_filter = rules->apps;
    const auto apps = relay_filter.any() ? std::set<std::uint64_t>{} : reachable_apps();
    if (apps.empty()) return;
    for (std::size_t i = 0; i < relay_filter.entries().size(); ++i) {
      const auto& entry = relay_filter.entries()[i];
      if (entry.id_digits == 0) continue;
      if (std::any_of(apps.begin(), apps.end(), [&](std::uint64_t app) { return entry.matches(app, app_name(app)); })) unmatched_filters.erase(i);
      else if (unmatched_filters.insert(i).second)
        system_log(LogLevel::Warn, "srf.net", "relay.filter.apps '%s' 에 맞는 App 이 지금 없다 (id 는 App 을 다시 켜면 바뀐다)", rules->given.filter.apps[i].c_str());
    }
  }

  // App 마다 가는 길 (닿지 않는 App 은 빠진다): 바로 붙었으면 그 연결, 아니면 가장 가까운 길. 거리가 같은 길이 여럿이면 다른 App 도 태우는 길로 — 한 프레임에 묶인다
  std::map<std::shared_ptr<Peer>, std::set<std::uint64_t>> routes_to(const std::set<std::uint64_t>& apps, const Peer* except = nullptr) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    std::map<std::uint64_t, std::pair<int, std::vector<std::shared_ptr<Peer>>>> nearest;
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == except || !peer->usable()) continue;
      std::lock_guard<std::mutex> lock(peer->subscription_mutex);
      for (const auto app : apps) {
        const auto found = peer->subscription_apps.find({kSessionTopic, app});
        if (peer->remote_id != app && found == peer->subscription_apps.end()) continue;
        // 2 초마다 묻고 답하므로 3 초 조용하면 죽은 길일 수 있다 (전원이 나간 것은 TCP 가 10 초쯤 뒤에 안다): 다른 길이 있으면 그리로
        //   곧 끊을 길 (서버 옮기기 · 빼기) 도 같다
        const bool last = peer->leaving.load() || steady_ns() - peer->heard_ns.load() > 3'000'000'000;
        const int hops = (peer->remote_id == app ? 0 : found->second.hops + 1) + (last ? kMaxHops + 2 : 0);
        auto& [best, ways] = nearest.try_emplace(app, 2 * kMaxHops + 5, std::vector<std::shared_ptr<Peer>>{}).first->second;
        if (hops < best) best = hops, ways.clear();
        if (hops == best) ways.push_back(peer);
      }
    }
    std::map<std::shared_ptr<Peer>, int> carries;
    for (const auto& [app, entry] : nearest)
      for (const auto& way : entry.second) ++carries[way];
    std::map<std::shared_ptr<Peer>, std::set<std::uint64_t>> out;
    for (const auto& [app, entry] : nearest)
      out[*std::max_element(entry.second.begin(), entry.second.end(), [&](const auto& a, const auto& b) { return carries[a] < carries[b]; })].insert(app);
    return out;
  }
  std::shared_ptr<Peer> route_to(std::uint64_t app, const Peer* except = nullptr) {
    const auto routes = routes_to({app}, except);
    return routes.empty() ? nullptr : routes.begin()->first;
  }

  // 서비스가 닿는 peer 중 가장 가까운 하나와 그 주인 App (except 는 빼고 — 요청을 보낸 쪽으로 되돌리지 않는다, to: 이 App 의 것만, allowed: 이 주인이면 되나)
  std::pair<std::shared_ptr<Peer>, std::uint64_t> service_route(const std::string& service, const Peer* except,
                                                                const AppFilter& to = {}, const std::function<bool(std::uint64_t)>& allowed = {}) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    std::shared_ptr<Peer> best;
    std::uint64_t best_owner = 0;
    int best_hops = kMaxHops + 1;
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == except || !peer->usable()) continue;
      std::lock_guard<std::mutex> lock(peer->services_mutex);
      for (auto it = peer->services.lower_bound({service, 0}); it != peer->services.end() && it->first.first == service; ++it)
        if (it->second < best_hops && to.matches(it->first.second) && (!allowed || allowed(it->first.second))) best = peer, best_owner = it->first.second, best_hops = it->second;
    }
    return {best, best_owner};
  }

  // ---- 목록이 있는 App 과 끝에서 끝까지 (session.hpp) ----
  [[nodiscard]] bool locked() const { return options.security_on(); }  // clients 의 App 으로 확인된 것만 처리한다
  static std::string tag(std::uint64_t app) { return app_tag(app_name(app), app); }

  // 말을 걸 App 의 공개키: 키로 확인하고 붙어 간 서버 → apps (id 를 적은 것 → 이름)
  struct Known {
    Key key{};
    std::string name{};  // 이 키를 고르게 한 App 이름 (#id 로만 적었으면 ""): 답하는 App 이 이 이름이어야 한다
  };
  struct KnownApps {
    std::map<std::uint64_t, Known> servers;
    const std::vector<std::pair<AppFilter, Key>>& apps;
    [[nodiscard]] std::optional<Known> of(std::uint64_t app) const {
      if (const auto found = servers.find(app); found != servers.end()) return found->second;
      for (const auto& [filter, key] : apps)
        if (filter.matches(app)) return Known{key, filter.entries().front().regex ? app_name(app) : filter.entries().front().name};
      return std::nullopt;
    }
  };
  KnownApps known_apps() {
    KnownApps out{{}, app_keys};
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers)
      if (peer && peer->server_public_key && peer->connected()) out.servers[peer->remote_id] = {*peer->server_public_key, peer->remote_name};
    return out;
  }

  // 같은 불평은 10 초에 한 번 (지어낸 프레임을 쏟아부어 로그를 채우지 못하게)
  std::mutex complaints_mutex;
  std::map<std::string, std::pair<double, int>> complaints;  // 까닭 → (마지막으로 알린 때, 그 뒤로 참은 수)
  void complain(const std::string& key, const std::string& text) {
    int held = 0;
    {
      std::lock_guard<std::mutex> lock(complaints_mutex);
      if (complaints.size() >= 256 && complaints.count(key) == 0) complaints.clear();
      const auto [at, fresh] = complaints.try_emplace(key, steady_seconds(), 0);
      if (!fresh && steady_seconds() - at->second.first < 10.0) {
        ++at->second.second;
        return;
      }
      held = at->second.second;
      at->second = {steady_seconds(), 0};
    }
    system_log(LogLevel::Warn, "srf.net", "%s%s", text.c_str(), held > 0 ? (" (그 사이 " + std::to_string(held) + " 번 더)").c_str() : "");
  }

  // 목록의 App 만 받는데 이쪽이 그 공개키를 모르는 App 을 한 번씩 알린다. 구독이 하나라도 있는 App 만 (잇기만 하는 router 는 몰라도 된다)
  std::set<std::uint64_t> told_locked;  // attempts_mutex
  AppFilter unsent_to;                  // 골라 보냈는데 (to) 받을 확인된 App 이 없던 것 중 마지막 (attempts_mutex)
  void warn_locked_apps() {
    {
      std::unique_lock<std::mutex> lock(attempts_mutex);
      const auto to = std::exchange(unsent_to, AppFilter{});
      lock.unlock();
      if (!to.any())
        for (const auto app : session_apps())
          if (to.matches(app) && !sessions.has(app)) complain("to " + hex_id(app), "'" + tag(app) + "' 을 골라 낸 것 (to) 을 보내지 않았다: 서로 확인하지 못했다 (" + kGiveKey + ")");
    }
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      if (std::all_of(subscriptions.begin(), subscriptions.end(), [](const auto& entry) { return about_topic(entry.first); })) return;
    }
    const auto known = known_apps();
    for (const auto app : advertised_by(kLockedTopic)) {
      if (known.of(app) || sessions.has(app)) continue;
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        if (!told_locked.insert(app).second) continue;
      }
      system_log(LogLevel::Warn, "srf.net", "'%s' 은 목록 (network.clients) 의 App 만 받고 이쪽은 그 App 의 공개키를 모른다 — 토픽 · 서비스를 주고받지 못한다 (%s)", tag(app).c_str(), kGiveKey);
    }
  }
  static constexpr const char* kGiveKey = "내 열쇠: --secret-key-file · network.secret_key_file, 그 App 의 공개키: 바로 붙으면 --server-public-key · network.servers 의 public_key, 다른 App 을 거치면 network.apps";
  std::set<std::uint64_t> session_apps() {  // 세션을 열 수 있는 App (바로 붙은 것 + 길이 있는 것)
    auto out = advertised_by(kSessionTopic);
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers)
        if (peer && peer->connected()) out.insert(peer->remote_id);
    }
    out.erase(origin_id);
    return out;
  }
  std::set<std::uint64_t> advertised_by(const char* topic) {  // 이 이름을 구독 광고에 실은 App 들 (이 App 의 것을 받는)
    std::set<std::uint64_t> out;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (!peer || !peer->connected()) continue;
      std::lock_guard<std::mutex> subscription_lock(peer->subscription_mutex);
      for (auto it = peer->subscription_apps.lower_bound({topic, 0}); it != peer->subscription_apps.end() && it->first.first == topic; ++it)
        if (it->second.from.matches(origin_id)) out.insert(it->first.second);
    }
    return out;
  }

  // 세션 프레임: payload = [u64 보낸 App][u64 받는 App][u8 거친 수][본문]
  static constexpr std::size_t kSessionHeader = 17;
  void send_session(Peer& route, std::uint64_t from, std::uint64_t to, std::uint8_t hops, const std::uint8_t* body, std::size_t size) {
    RpcWriter writer;
    writer.u64(from);
    writer.u64(to);
    writer.u8(hops);
    writer.bytes(body, size);
    route.send(std::make_shared<const Frame>(Frame{kFrameSession, {}, Kind::Rpc, std::move(writer.data)}), Peer::WhenFull::drop);
  }

  struct Attempt {
    double next = 0.0;  // 이때부터 다시 연다
    std::optional<Refusal> refused{};
  };
  std::mutex attempts_mutex;
  std::map<std::uint64_t, Attempt> attempts;
  // 공개키를 아는데 세션이 없는 App 마다 세션을 연다 (새로 보인 App · 다시 켜 id 가 바뀐 App · 상대가 잊은 세션). App 마다 1 초에 한 번, 거절당했으면 10 초
  //   again: 세션이 있어도 다시 연다 (상대가 잊었다고 한다. 산 세션은 새것이 설 때까지 그대로 쓴다 — 거짓으로 알려도 끊기지 않는다)
  void open_sessions(std::uint64_t again = 0) {
    if (stopping.load() || !options.security_on()) return;
    const auto known = known_apps();
    if (known.servers.empty() && app_keys.empty()) return;
    const auto apps = session_apps();
    for (const auto app : apps) {
      const auto target = known.of(app);
      if (!target || (app != again && sessions.opened(app))) continue;
      const auto route = route_to(app);
      if (!route) continue;
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        auto& attempt = attempts[app];
        if (steady_seconds() < attempt.next) continue;
        attempt = {steady_seconds() + 1.0, {}};
      }
      const auto body = sessions.open(app, target->key, target->name);
      send_session(*route, origin_id, app, 0, body.data(), body.size());
    }
    std::lock_guard<std::mutex> lock(attempts_mutex);
    std::erase_if(attempts, [&](const auto& entry) { return apps.count(entry.first) == 0; });
  }
  std::string refusal_text(std::uint64_t app, Refusal why) const {
    switch (why) {
      case Refusal::Denied: return "'" + tag(app) + "' 이 이 App 을 받지 않는다: 그 App 의 network.clients 에 '" + options.name + "' 과 이 App 의 공개키 (" + public_key_text(keys.open) + ") 가 있는지, 이쪽에 적은 그 App 의 공개키가 맞는지 본다 (까닭은 그 App 의 로그에)";
      default: return "'" + tag(app) + "' 과 확인하는 방식이 다르다 — 양쪽을 같은 srf 버전으로 빌드한다";
    }
  }
  // 목록이 있는 App 을 부르기 전에: 세션이 설 때까지 기다린다. 안 서면 까닭을 적어 던진다
  static void refuse_when_stopped(const std::string& service) {
    if (const auto* stop = detail::call_stop(); stop != nullptr && stop->load()) throw std::runtime_error("service '" + service + "': the caller is closing");
  }
  void require_session(const std::string& service, std::uint64_t app, double timeout) {
    const double deadline = steady_seconds() + std::min(timeout, 3.0);
    while (!sessions.opened(app)) {
      refuse_when_stopped(service);
      open_sessions();
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        if (const auto found = attempts.find(app); found != attempts.end() && found->second.refused) throw std::runtime_error(refusal_text(app, *found->second.refused));
      }
      if (stopping.load() || steady_seconds() > deadline) throw std::runtime_error("'" + tag(app) + "' 와 서로 확인하지 못했다: 답이 없다 (가운데 App 이 두 App 사이를 이어 주는지 — relay)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  // 세션 안에서 (도장과 함께) 받은 구독 목록: 그 App 에게 보낼 토픽들
  std::mutex lists_mutex;
  std::map<std::uint64_t, std::map<std::string, Wanted>> lists;  // App → 토픽 → 받을 App
  std::set<std::uint64_t> listeners(const std::string& topic, const AppFilter& to = {}) {
    std::set<std::uint64_t> out;
    if (!options.security_on()) return out;
    std::lock_guard<std::mutex> lock(lists_mutex);
    for (const auto& [app, topics] : lists)
      if (const auto found = topics.find(topic); found != topics.end() && found->second.from.matches(origin_id) && to.matches(app)) out.insert(app);
    return out;
  }
  void send_list(std::uint64_t app) {
    std::string text;
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      for (const auto& [topic, ad] : subscriptions) text += topic + (ad.text.empty() ? "" : "\t" + ad.text) + "\n";
    }
    const auto route = route_to(app);
    if (!route) return;
    for (const auto& body : sessions.lists(app, text)) send_session(*route, origin_id, app, 0, body.data(), body.size());
  }
  void send_lists() {
    if (!options.security_on()) return;
    for (const auto app : sessions.apps()) send_list(app);
  }
  // 1 초마다: 조용해진 세션을 지우고, 새로 열 것을 연다
  void sweep_sessions() {
    sessions.expire();
    {
      std::lock_guard<std::mutex> lock(lists_mutex);
      std::erase_if(lists, [&](const auto& entry) { return !sessions.has(entry.first); });
    }
    open_sessions();
  }

  void on_session(Peer& peer, const Frame& frame) {
    if (frame.payload.size() < kSessionHeader) return;
    RpcReader reader(frame.payload);
    const std::uint64_t from = reader.u64(), to = reader.u64();
    const std::uint8_t hops = reader.u8();
    if (from == origin_id || from == 0) return;
    if (to != origin_id) {
      if (hops >= kMaxHops || !relays_topic(kSessionTopic, from, to)) return;
      if (const auto route = route_to(to, &peer)) send_session(*route, from, to, static_cast<std::uint8_t>(hops + 1), reader.rest(), reader.remaining());
      return;
    }
    const auto got = sessions.receive(from, {reader.rest(), reader.rest() + reader.remaining()});
    if (got.reply) send_session(peer, origin_id, from, 0, got.reply->data(), got.reply->size());
    if (!got.denied.empty()) complain("denied", "세션을 거절했다: " + got.denied);
    if (got.opened) {
      system_log(LogLevel::Info, "srf.net", "'%s' 와 키로 서로 확인했다", tag(from).c_str());
      send_list(from);
      // 여기까지는 상대가 연 세션의 도장으로 보냈다: 상대는 자기 목록 (clients) 의 App 인 줄 몰라 버렸을 수 있다. 상대가 잊은 세션의 도장도 같다. 이미 받았으면 순번을 보고 버린다
      std::unique_lock<std::mutex> lock(latched_mutex);
      const auto entries = kept_for(wanted_by({from}));
      lock.unlock();
      replay(entries);
    }
    if (got.refused) {
      if (*got.refused == Refusal::Unknown) {
        open_sessions(from);
      } else {
        {
          std::lock_guard<std::mutex> lock(attempts_mutex);
          attempts[from] = {steady_seconds() + 10.0, got.refused};
        }
        complain("refused " + hex_id(from), refusal_text(from, *got.refused));
      }
    }
    if (!got.list || (got.trust != Trust::Mine && !options.trust_known_apps)) return;  // 목록에 없는 App 에게는 아무 토픽도 주지 않는다
    std::map<std::string, AppFilter> built;  // 글 → 필터. 앞 목록의 것부터
    {
      std::lock_guard<std::mutex> lock(lists_mutex);
      if (const auto known = lists.find(from); known != lists.end())
        for (const auto& [topic, ad] : known->second)
          if (ad.readable) built.emplace(ad.text, ad.from);
    }
    std::map<std::string, Wanted> topics;
    std::set<std::string> added;  // 새로 이 App 의 것을 받는 토픽
    for (const auto& line : split_lines(*got.list)) {
      const std::size_t tab = line.find('\t');
      topics.insert_or_assign(line.substr(0, tab), read_wanted(from, 0, tab == std::string::npos ? std::string() : line.substr(tab + 1), built));
    }
    bool first = false;
    Replay kept;  // 늦게 온 구독자에게 latched 를 주인이 직접
    {
      std::lock_guard<std::mutex> latched_lock(latched_mutex);  // 구독을 적는 것과 남긴 값을 고르는 것을 함께: 지금 내는 것을 두 번 받거나 못 받지 않게 (on_publish 와 짝)
      {
        std::lock_guard<std::mutex> lock(lists_mutex);
        first = lists.count(from) == 0;
        auto& known = lists[from];
        for (const auto& [topic, theirs] : topics) {
          const auto before = known.find(topic);
          if (theirs.from.matches(origin_id) && (before == known.end() || !before->second.from.matches(origin_id))) added.insert(topic);
        }
        known = std::move(topics);
      }
      std::map<std::string, std::set<std::uint64_t>> wanted;
      for (const auto& topic : added) wanted[topic] = {from};
      kept = kept_for(wanted);
    }
    if (first) send_list(from);  // 상대도 내 구독을 알게
    replay(kept);
  }

  // 이 App 들이 이 토픽들을 새로 구독했다 (또는 가던 길이 끊겼다): 줄 latched. 받는 App 이 여럿이어도 길마다 한 프레임. latched_mutex 를 쥐고 부르고, 잠금 밖에서 replay 로 보낸다
  using Replay = std::vector<std::pair<std::shared_ptr<const Frame>, std::set<std::uint64_t>>>;
  Replay kept_for(const std::map<std::string, std::set<std::uint64_t>>& wanted) const {
    Replay out;
    for (const auto& [topic, apps] : wanted) {
      const auto found = latched.find(topic);
      if (found == latched.end()) continue;
      for (const auto& entry : found->second) {
        std::set<std::uint64_t> to;
        std::copy_if(apps.begin(), apps.end(), std::inserter(to, to.end()), [&](std::uint64_t app) { return entry.to.matches(app); });
        if (!to.empty()) out.emplace_back(entry.frame, std::move(to));
      }
    }
    return out;
  }
  void replay(const Replay& entries) {
    for (const auto& [frame, to] : entries)
      if (!expired(*frame)) deliver(to, frame, Peer::WhenFull::drop, true);
  }
  // 이 App 들이 세션 안에서 보낸 구독 목록: 토픽 → 그것을 구독한 App 들
  std::map<std::string, std::set<std::uint64_t>> wanted_by(const std::set<std::uint64_t>& apps) {
    std::map<std::string, std::set<std::uint64_t>> out;
    std::lock_guard<std::mutex> lock(lists_mutex);
    for (const auto app : apps)
      if (const auto found = lists.find(app); found != lists.end())
        for (const auto& [topic, theirs] : found->second)
          if (theirs.from.matches(origin_id)) out[topic].insert(app);
    return out;
  }
  // 한 peer 의 구독 광고가 before 에서 now 로 바뀌었다 (끊겼으면 빈 것). 이 peer 로는 더 닿지 않거나 멀어진 (그 너머의 길이 끊겼다) App 들에게 남긴 값을 다시 준다: 끊긴 길의 큐에 있다가 못 갔을 수 있다
  //   다른 길이 있으면 그리로 (이미 받은 App 은 순번을 보고 버린다), 없으면 못 간 것으로 적어 (deliver) 다시 닿을 때 준다. 구독 자체는 잊지 않는다 — 다시 닿으면 바로 이어진다
  using Ads = std::map<std::pair<std::string, std::uint64_t>, Wanted>;
  std::atomic<std::uint64_t> replays{0};
  void replay_around(const Ads& before, const Ads& now) {
    std::set<std::uint64_t> apps;
    for (auto it = before.lower_bound({kSessionTopic, 0}); it != before.end() && it->first.first == kSessionTopic; ++it)
      if (const auto still = now.find(it->first); still == now.end() || still->second.hops > it->second.hops) apps.insert(it->first.second);
    if (apps.empty()) return;
    std::map<std::string, std::set<std::uint64_t>> wanted;
    if (locked()) {
      wanted = wanted_by(apps);
    } else {
      for (const auto& [key, ad] : before)
        if (apps.count(key.second) != 0 && ad.from.matches(origin_id)) wanted[key.first].insert(key.second);
    }
    std::unique_lock<std::mutex> lock(latched_mutex);
    const auto entries = kept_for(wanted);
    lock.unlock();
    replay(entries);
  }

  // 도장이 덮는 것: 프레임 종류 · 자료 종류 · 토픽 이름 · 본문 (QoS 머리의 낸 App · 순번 · 보낸 시각까지). 큰 센서 토픽은 본문 대신 머리만
  static srf_engine::hash::Sha256 frame_digest(const Frame& frame, const std::string& topic) {
    if (sealed_by_head(frame)) return digest_of({"head", {reinterpret_cast<const char*>(&frame.kind), 1}, topic, view(frame.payload).substr(0, kQosHeaderSize)});
    const char kinds[2] = {static_cast<char>(frame.type), static_cast<char>(frame.kind)};
    return digest_of({{kinds, 2}, topic, view(frame.payload)});
  }

  // 고른 App 들에게만 (frame.topic 은 맨이름). 가는 길이 같은 App 은 한 프레임에 묶는다. 세션이 있으면 App 마다 도장을 찍는다
  //   again: 남긴 값을 다시 준다. 읽기 스레드에서 부르므로 큐가 차도 기다리지 않는다
  void deliver(const std::set<std::uint64_t>& apps, const std::shared_ptr<const Frame>& frame, Peer::WhenFull when_full = Peer::WhenFull::wait, bool again = false) {
    std::map<std::shared_ptr<Peer>, Address> groups;
    std::optional<srf_engine::hash::Sha256> digest;
    auto lost = apps;
    for (const auto& [route, group] : routes_to(apps)) {
      for (const auto app : group) {
        lost.erase(app);
        Seal seal;
        if (sessions.has(app)) {
          if (!digest) {
            const auto plain = frame->type == kPeerTopicPacked && !sealed_by_head(*frame) ? unpack_frame(*frame) : std::nullopt;  // latched 는 눌린 채 들고 있다. 도장은 푼 본문의 것
            digest = frame_digest(plain ? *plain : *frame, frame->topic);
          }
          seal = sessions.seal(app, "topic " + frame->topic, *digest).value_or(Seal{});
        } else if (again) {
          seal.number = ++replays;  // 도장이 아니라 번호만 (보안을 껐다): 가운데 App 이 앞서 넘긴 것과 같은 것이라고 버리지 않게 (first_time). 두 번 온 것은 받는 App 이 버린다
        }
        groups[route].emplace_back(app, seal);
      }
    }
    if (!lost.empty() && read_qos(*frame).latched()) {  // 잠깐 끊겼다: latched 는 다음 구독 목록이 왔을 때 새로 구독한 것처럼 다시 준다
      std::lock_guard<std::mutex> lock(lists_mutex);
      for (const auto app : lost)
        if (const auto found = lists.find(app); found != lists.end()) found->second.erase(bare_topic(frame->topic));
    }
    for (const auto& [route, to] : groups) {
      const auto body = options.compression_level > 0 && route->remote_packs.load() ? packed(frame) : frame;  // 여러 길로 가도 한 번만 누른다
      Frame out = *body;
      out.topic = addressed_topic(frame->topic, to);
      route->send(std::make_shared<const Frame>(std::move(out)), when_full);
    }
  }

  // 받은 토픽 · 액션 이벤트를 이 App 안에서 처리해도 되나. frame.topic 은 맨이름, seal: 나를 적어 보낸 프레임의 도장 (적지 않았으면 nullptr)
  // 내가 말을 걸었을 뿐 내 목록에는 없는 App 의 이 토픽을 받나
  bool takes_theirs(const std::string& local) const { return options.trust_known_apps || context.topics().only_from_chosen_apps(local); }
  bool accept(const Frame& frame, std::uint64_t origin, const Seal* seal) {
    const std::string topic = bare_topic(frame.topic);
    if (!options.security_on()) return true;
    if (about_topic(topic)) return frame.kind == Kind::String && !read_qos(frame).latched();  // App 소개: 확인하지 않는다 (남기지도 않는다)
    const auto local = [&] {
      const auto remapped = options.receive_remap.find(topic);
      return remapped == options.receive_remap.end() ? topic : remapped->second;
    };
    if (seal != nullptr && seal->present()) {
      const Trust trust = sessions.check(origin, "topic " + frame.topic, frame_digest(frame, frame.topic), *seal);
      if (trust == Trust::Mine || (trust == Trust::Theirs && (takes_theirs(local()) || frame.type == kFrameActionEvent))) return true;  // 액션 이벤트는 내가 보낸 goal 의 답이다 (ActionClient 가 goal 을 받은 App 의 것만 쓴다)
      if (trust == Trust::None) complain("seal " + hex_id(origin), "'" + tag(origin) + "' 의 '" + topic + "' 을 버렸다: 도장이 맞지 않는다 (가운데서 바뀌었거나, 다시 보낸 것이거나, 끝난 세션의 것)");
      else complain("theirs " + hex_id(origin) + topic, "'" + tag(origin) + "' 의 '" + topic + "' 을 버렸다: 그 App 은 이 App 의 clients 로 확인되지 않았다 (clients 에 그 App 의 공개키를 적거나, 여기서 그 App 의 것만 받는다고 적어 구독한다)");
      return false;
    }
    if (locally_subscribed(topic)) complain("plain " + hex_id(origin) + topic, "'" + tag(origin) + "' 이 도장 없이 보낸 '" + topic + "' 을 버렸다");
    return false;
  }

  // 연결마다 지난 구간의 속도를 정하고 ping 을 보낸다 (pong 이 오면 on_frame 이 rtt 를 적는다)
  void measure_links(double seconds) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (!peer || !peer->usable()) continue;
      const std::uint64_t tx = peer->tx_bytes.load(std::memory_order_relaxed), rx = peer->rx_bytes.load(std::memory_order_relaxed);
      if (seconds > 0.0 && seconds < 3600.0 && (peer->tx_seen | peer->rx_seen) != 0) {
        peer->tx_rate = static_cast<double>(tx - peer->tx_seen) / seconds;
        peer->rx_rate = static_cast<double>(rx - peer->rx_seen) / seconds;
      }
      peer->tx_seen = tx;
      peer->rx_seen = rx;
      send_ping(*peer);
    }
  }

  static long long steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static std::string seconds_text(double value) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.9f", value);
    return text;
  }

  // ---- 시계 차이 (NTP 네 시각, clock_filter.hpp) ----
  // __ping "보낸 steady ns" → __pong "그대로 t1 t2" (시뮬 시간 App 은 "그대로 sim"). t0 는 보낸 쪽이 안다: pong 을 받은 시각 − 흐른 steady 시간
  std::mutex clocks_mutex;
  struct RoutedClock : ClockEntry {
    const Peer* via = nullptr;  // 이 연결로 닿는다 (그 peer 에게는 되돌려 알리지 않는다)
  };
  std::map<std::uint64_t, RoutedClock> clock_table;  // App id → 차이 (clocks_mutex)

  long long send_ping(Peer& peer) {
    const long long now = steady_ns();
    send_control(peer, "__ping", std::to_string(now));
    return now;
  }

  void on_ping(Peer& peer, const std::string& text) {
    const double received = context.now();
    send_control(peer, "__pong", text + (context.time_source().realtime() ? " " + seconds_text(received) + " " + seconds_text(context.now()) : " sim"));
  }

  void on_pong(Peer& peer, const std::string& text) {
    const double t3 = context.now(), at = context.time_source().monotonic();
    char* end = nullptr;
    const long long sent = std::strtoll(text.c_str(), &end, 10);  // 내가 보낸 시각 (같은 steady 시계)
    const double elapsed = static_cast<double>(steady_ns() - sent) / 1e9;
    if (!(elapsed >= 0.0 && elapsed < 60.0)) return;  // 이상한 값은 버린다
    peer.answered_ns = sent;
    const double rtt = elapsed * 1e3, previous = peer.rtt_ms.load();
    peer.rtt_last_ms = rtt;
    peer.rtt_ms = previous < 0.0 ? rtt : previous * 0.7 + rtt * 0.3;
    {
      std::lock_guard<std::mutex> lock(clocks_mutex);
      peer.clock_simulated = std::string_view(end) == " sim";
      if (peer.clock_simulated) {
        peer.clock = {};
      } else {
        const double t1 = std::strtod(end, &end), t2 = std::strtod(end, &end);
        if (t1 > 0.0) peer.clock.add(t3 - elapsed, t1, t2, t3, at);
      }
    }
    rebuild_clocks();
  }

  // 연결마다 잰 차이 + 상대가 알린 차이 → App 마다 불확실도가 가장 작은 길
  void rebuild_clocks() {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    const bool measurable = context.time_source().realtime();  // 시뮬 시간으로 도는 App 은 남의 시계와 견줄 것이 없다
    std::lock_guard<std::mutex> lock(clocks_mutex);
    clock_table.clear();
    const auto offer = [&](std::uint64_t id, const ClockEntry& entry, const Peer* via) {
      const auto [at, fresh] = clock_table.try_emplace(id, RoutedClock{entry, via});
      if (!fresh && !entry.simulated && (at->second.simulated || entry.uncertainty < at->second.uncertainty)) at->second = {entry, via};
    };
    for (const auto& peer : snapshot) {
      if (!measurable || !peer || !peer->connected() || peer->retired.load()) continue;
      if (peer->clock_simulated) offer(peer->remote_id, {0.0, 0.0, 0, true}, peer.get());
      const auto link = peer->clock.best(context.time_source().monotonic());
      if (!link) continue;  // 이 연결의 차이를 모르면 그 너머도 모른다
      offer(peer->remote_id, {link->offset, link->uncertainty, 0, false}, peer.get());
      for (const auto& [id, far] : peer->clocks_heard) {
        if (id == origin_id) continue;
        if (far.simulated) offer(id, {0.0, 0.0, far.hops + 1, true}, peer.get());
        else offer(id, {far.offset + link->offset, far.uncertainty + link->uncertainty, far.hops + 1, false}, peer.get());
      }
    }
  }

  // 내가 아는 차이를 이웃들에게 (__clocks: "id 차이 불확실도 거리" 줄들, 시뮬은 "id sim 거리"). 그 이웃에게서 들은 것은 빼고, kMaxHops 까지
  void share_clocks() {
    rebuild_clocks();  // 끊긴 연결로 알던 것을 뺀다
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (!peer || !peer->usable()) continue;
      std::string text;
      {
        std::lock_guard<std::mutex> lock(clocks_mutex);
        for (const auto& [id, clock] : clock_table) {
          if (clock.via == peer.get() || clock.hops + 1 >= kMaxHops) continue;
          text += hex_id(id) + (clock.simulated ? " sim " : " " + seconds_text(clock.offset) + " " + seconds_text(clock.uncertainty) + " ") + std::to_string(clock.hops) + "\n";
        }
      }
      send_control(*peer, "__clocks", text);
    }
  }

  void on_clocks(Peer& peer, const std::string& text) {
    std::map<std::uint64_t, ClockEntry> heard_clocks;
    for (const auto& line : split_lines(text)) {
      const auto parts = split(line, ' ');
      if (parts.size() < 3 || heard_clocks.size() >= kMaxKnownApps) continue;
      ClockEntry entry;
      entry.simulated = parts[1] == "sim";
      if (!entry.simulated) entry.offset = std::strtod(parts[1].c_str(), nullptr), entry.uncertainty = std::strtod(parts[2].c_str(), nullptr);
      entry.hops = std::atoi(parts.back().c_str());
      if (!std::isfinite(entry.offset) || !(entry.uncertainty >= 0.0) || entry.hops < 0 || entry.hops + 1 >= kMaxHops) continue;
      heard_clocks[std::strtoull(parts[0].c_str(), nullptr, 16)] = entry;
    }
    {
      std::lock_guard<std::mutex> lock(clocks_mutex);
      peer.clocks_heard = std::move(heard_clocks);
    }
    rebuild_clocks();
  }

  std::vector<ClockOffset> clock_offsets() {
    std::vector<ClockOffset> out;
    std::lock_guard<std::mutex> lock(clocks_mutex);
    for (const auto& [id, clock] : clock_table) {
      const bool off = !clock.simulated && std::abs(clock.offset) - clock.uncertainty > options.clock_warn_sec;
      out.push_back({app_name(id), id, clock.offset, clock.uncertainty, clock.hops, clock.simulated, off});
    }
    return out;
  }

  // 이 프레임을 처음 발행한 뒤 흐른 시간 (그 App 과의 시계 차이로 고친다). 차이를 모르거나 (막 붙었다 · 시뮬 시간)
  //   불확실도가 lifespan 보다 크면 (가장 젊게 보아도 지난 것은 빼고) 못 잰다 → age_known = false: 멀쩡한 것을 버리지 않게, 도착한 뒤 기다린 시간만 센다
  detail::Received age_of(const Frame& frame, double lifespan) {
    detail::Received received;
    const std::uint64_t origin = read_origin(frame).first;
    const double elapsed = context.now() - read_sent(frame);
    if (origin == origin_id) {
      received.age_known = true, received.age = elapsed;
      return received;
    }
    std::lock_guard<std::mutex> lock(clocks_mutex);
    const auto found = clock_table.find(origin);
    if (found == clock_table.end() || found->second.simulated) return received;
    const double age = elapsed + found->second.offset, uncertainty = found->second.uncertainty;
    if (lifespan > 0.0 && uncertainty > lifespan && age - uncertainty <= lifespan) return received;
    received.age_known = true, received.age = age, received.uncertainty = uncertainty;
    return received;
  }

  // latched 로 둔 프레임을 늦게 붙은 쪽에 줄 때: lifespan 이 확실히 지났나
  bool expired(const Frame& frame) {
    const double lifespan = read_qos(frame).lifespan;
    if (!(lifespan > 0.0)) return false;
    const auto received = age_of(frame, lifespan);
    return received.age_known && received.age - received.uncertainty > lifespan;
  }

  std::atomic<std::uint64_t> too_large{0};  // max_message_size 를 넘어 못 보낸 메시지
  std::uint64_t lost_told = 0;              // reap 스레드만

  void publish_diagnostics() {
    msgs::DiagnosticArray array;
    if (const auto clocks = clock_offsets(); !clocks.empty()) array.status.push_back(clock_status(clocks));
    // 못 보낸 것이 있을 때만: 새로 늘었으면 WARN
    msgs::DiagnosticStatus status;
    status.name = "network/lost";
    status.hardware_id = options.name;
    std::uint64_t total = too_large.load();
    if (total > 0) status.values.push_back({"max_message_size 초과", std::to_string(total)});
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) {
        std::lock_guard<std::mutex> queue_lock(peer->queue_mutex);
        if (peer->lost == 0) continue;
        total += peer->lost;
        status.values.push_back({app_tag(peer->remote_name, peer->remote_id), std::to_string(peer->lost)});
      }
    }
    if (total > 0) {
      status.level = total > lost_told ? 1 : 0;
      status.message = status.level > 0 ? "보내지 못하고 버린 메시지가 있다 (까닭은 로그)" : "ok";
      array.status.push_back(std::move(status));
    }
    lost_told = total;
    if (array.status.empty()) return;
    array.header.stamp = context.now();
    context.topics().publish(DIAGNOSTICS_TOPIC_NAME, std::move(array));
  }

  msgs::DiagnosticStatus clock_status(const std::vector<ClockOffset>& clocks) {
    msgs::DiagnosticStatus status;
    status.name = "network/clock";
    status.hardware_id = options.name;
    for (const auto& clock : clocks) {
      status.values.push_back({app_tag(clock.name, clock.id), to_string(clock)});
      if (!clock.off) continue;
      status.level = 1;
      status.message += (status.message.empty() ? "the clocks differ - set them with chrony: " : ", ") + clock.name + " " + to_string(clock);
    }
    if (status.message.empty()) status.message = "ok";
    return status;
  }

  void send_control(Peer& peer, const std::string& topic, const std::string& text) {
    Frame frame;
    frame.type = kPeerControl;
    frame.topic = topic;
    frame.kind = Kind::String;
    frame.payload.assign(text.begin(), text.end());
    peer.send(frame);
  }

  // 1초마다 브로드캐스트(+같은 기계용 loopback)로 비콘을 보낸다.
  void announce_loop() {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
      return;
    }
    int enabled = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &enabled, sizeof(enabled));
    const std::string beacon = "srf-beacon\nversion=" + std::to_string(kPeerProtocolVersion) + "\nname=" + options.name +
                               "\nport=" + std::to_string(bound_port.load()) + "\nauth=" + (locked() ? "1" : "0") + "\nid=" + hex_id(origin_id);
    sockaddr_in broadcast{};
    broadcast.sin_family = AF_INET;
    broadcast.sin_port = htons(options.discovery_port);
    broadcast.sin_addr.s_addr = htonl(loopback_only() ? kThisPc : INADDR_BROADCAST);  // 이 PC 로만 연 App 은 이 PC 안에만 알린다 (듣는 쪽이 여럿이어도 모두 받는다)
    if (loopback_only()) {
      const in_addr inside{htonl(INADDR_LOOPBACK)};
      (void)::setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &inside, sizeof(inside));
    }
    sockaddr_in loopback = broadcast;
    loopback.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    std::unique_lock<std::mutex> lock(announce_mutex);
    while (!stopping.load()) {
      (void)::sendto(fd, beacon.data(), beacon.size(), 0, reinterpret_cast<sockaddr*>(&broadcast), sizeof(broadcast));
      (void)::sendto(fd, beacon.data(), beacon.size(), 0, reinterpret_cast<sockaddr*>(&loopback), sizeof(loopback));
      announce_cv.wait_for(lock, std::chrono::seconds(1), [this] { return stopping.load(); });
    }
    ::close(fd);
  }

  // ---- 핸드셰이크: __hello (버전 · 이름 · 확인 여부 …) → (키로 확인하면) __auth 1 · 2 · 3 → ready ----
  //   __auth 1 · 2 는 Noise_IK 의 두 글 (noise.hpp), 3 은 붙은 쪽이 지금 저기 있다는 확인: 암호 연결이면 첫 암호 기록에 담긴 빈 글, 아니면 빈 글을 암호화한 꼬리표.
  //   1 은 엿들은 것을 다시 보낸 것일 수 있어, 받는 쪽은 3 까지는 아무것도 주고받지 않는다
  void send_hello(Peer& peer) {
    peer.hello = "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nauth=" + (peer.keyed ? "1" : "0") + "\nname=" + options.name +
                 "\nid=" + std::to_string(origin_id) + "\npack=" + (options.compression_level > 0 ? "zstd" : "none") +  // none = 압축을 안 쓴다: 상대도 이쪽에는 평문으로 보낸다
                 "\nencrypt=" + (options.encrypt ? "1" : "0") + "\nkey=" + (options.security_on() ? public_key_text(keys.open) : "");
    send_control(peer, "__hello", peer.hello);
  }

  void reject(Peer& peer, const std::string& reason, const char* why = kRefused) {
    peer.why = why;
    system_log(LogLevel::Error, "srf.net", "%s 연결 거절: %s", peer.endpoint.c_str(), reason.c_str());
    peer.close();
  }

  void become_ready(Peer& peer) {
    if (!peer.hello_ok || (peer.keyed && !peer.auth_ok) || peer.ready.load()) {
      return;
    }
    {  // ready 보다 먼저 보낸다: 이 peer 로 가는 토픽은 ready 다음이라, 노드 번호의 뜻이 늘 프레임보다 앞선다
      std::lock_guard<std::mutex> lock(nodes_mutex);
      std::string nodes;
      for (const auto& [node, number] : my_nodes) nodes += node_line(origin_id, number, *node);
      for (const auto& [key, node] : other_nodes) nodes += node_line(key.first, key.second, *node);
      if (!nodes.empty()) send_control(peer, "__nodes", nodes);
      peer.ready = true;
    }
    detail::remember_app(peer.remote_id, peer.remote_name);  // 인증이 끝난 뒤에만 (인증 전 hello 로 이름표를 덮거나 늘리지 못하게)
    system_log(LogLevel::Info, "srf.net", "%s 연결됨%s", peer.endpoint.c_str(),
               !peer.keyed ? "" : peer.encrypted.load() ? " (키로 확인, 암호화)" : " (키로 확인, 암호화 안 함)");
    // 이름표 (구독 · 서비스보다 먼저 — 받는 쪽의 relay.filter 가 이름으로 거른다): 아는 App 이름을 모두 주고, 새로 붙은 이 peer 의 이름은 다른 peer 들에게 (중계로 온 먼 App 도 이름으로 거를 수 있게)
    std::string apps;
    for (const auto& [id, name] : detail::known_apps()) apps += hex_id(id) + "\t" + name + "\n";
    send_control(peer, "__apps", apps);
    share_apps(hex_id(peer.remote_id) + "\t" + peer.remote_name + "\n", &peer);
    send_discover(peer);
    send_subscribe(peer, true);
    send_services(peer, true);
    // 연결 지도: 아는 다른 App 들의 목록을 새 peer 에게, 바뀐 내 목록은 모두에게
    std::vector<std::string> known_links;
    {
      std::lock_guard<std::mutex> lock(links_mutex);
      for (const auto& [id, entry] : links) {
        std::string text = hex_id(id) + " " + std::to_string(entry.first) + "\n";
        for (const auto neighbor : entry.second) text += hex_id(neighbor) + "\n";
        known_links.push_back(std::move(text));
      }
    }
    for (const auto& text : known_links) send_control(peer, "__links", text);
    share_links();
    if (peer.inbound) tell_fallback({peer.shared_from_this()});
    else renew_relay();
    send_ping(peer);  // 시계 차이를 다음 2 초를 기다리지 않고 바로 잰다
    doubt_older(peer);
  }

  // ---- 연결 지도 (link state) ----
  // App 마다 자기 직접 연결 목록을 순번과 함께 온 망에 퍼뜨린다 (__links: "id seq\n이웃 id\n..."). 각 App 은 이 지도로
  //   지금 닿는 App 을 셈하고, 닿지 않게 된 App 이 남긴 latched 기록 · 큐를 지운다 — 다른 길로 아직 닿으면 남는다 (고리에서도)
  std::mutex links_mutex;
  std::uint32_t links_seq = 0;                                                        // 내 목록의 순번 (links_mutex)
  std::map<std::uint64_t, std::pair<std::uint32_t, std::set<std::uint64_t>>> links;  // 다른 App 의 (순번, 이웃) (links_mutex)

  std::set<std::uint64_t> direct_links() {
    std::set<std::uint64_t> ids;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers)
      if (peer && peer->connected() && !peer->retired.load()) ids.insert(peer->remote_id);
    return ids;
  }

  void send_to_others(const std::string& topic, const std::string& text, const Peer* except) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot)
      if (other && other.get() != except && other->usable() && !other->retired.load()) send_control(*other, topic, text);
  }

  // 내 직접 연결 목록을 새 순번으로 모두에게
  void share_links() {
    std::string text;
    {
      std::lock_guard<std::mutex> lock(links_mutex);
      text = hex_id(origin_id) + " " + std::to_string(++links_seq) + "\n";
    }
    for (const auto id : direct_links()) text += hex_id(id) + "\n";
    send_to_others("__links", text, nullptr);
  }

  // 받은 __links: 더 새 것이면 기억하고 다른 peer 들에게 잇는다 (같거나 옛 순번이면 멈춘다 — 고리에서도 끝난다)
  void on_links(const Peer& from, const std::string& text) {
    const auto lines = split_lines(text);
    if (lines.empty()) return;
    char* end = nullptr;
    const std::uint64_t id = std::strtoull(lines[0].c_str(), &end, 16);
    const auto seq = static_cast<std::uint32_t>(std::strtoul(end, nullptr, 10));
    if (id == 0 || id == origin_id) return;
    std::set<std::uint64_t> neighbors;
    for (std::size_t i = 1; i < lines.size(); ++i) neighbors.insert(std::strtoull(lines[i].c_str(), nullptr, 16));
    {
      std::lock_guard<std::mutex> lock(links_mutex);
      const auto [at, back] = links.try_emplace(id);
      if (back) context.topics().origin_back(id);
      auto& entry = at->second;
      if (entry.first >= seq && entry.first != 0) return;
      entry = {seq, std::move(neighbors)};
    }
    send_to_others("__links", text, &from);
    forget_unreachable();
  }

  // 지도에서 닿지 않는 App: 그 App 이 남긴 값을 지운다. 이음 A–B 는 A 가 B 를 적었고, B 가 목록을 알렸다면 B 도 A 를 적었을 때만 —
  //   끊긴 App 의 마지막 목록이 아직 남아 있어도 상대가 지운 이음은 쓰지 않는다
  void forget_unreachable() {
    if (stopping.load()) return;
    std::set<std::uint64_t> reached{origin_id};
    std::set<std::uint64_t> gone;
    {
      std::lock_guard<std::mutex> lock(links_mutex);  // 셈부터 지우기까지 한 번에: 그 사이 다시 붙은 App 이 새로 준 latched 를 지우지 않게 (그 App 의 __links 가 여기서 기다린다)
      const auto mine = direct_links();
      for (const auto id : mine)
        if (links.count(id) == 0) return;  // 막 붙어 아직 목록이 안 온 이웃: 그 너머를 모르니 이번엔 지우지 않는다 (목록이 오면 다시 센다)
      const auto lists = [&](std::uint64_t a, std::uint64_t b) {
        if (a == origin_id) return mine.count(b) != 0;
        const auto found = links.find(a);
        return found != links.end() && found->second.second.count(b) != 0;
      };
      std::vector<std::uint64_t> todo{origin_id};
      while (!todo.empty()) {
        const std::uint64_t at = todo.back();
        todo.pop_back();
        const std::set<std::uint64_t> empty;
        const auto found = links.find(at);
        const auto& next = at == origin_id ? mine : (found == links.end() ? empty : found->second.second);
        for (const auto to : next) {
          const bool known = to == origin_id || links.count(to) != 0;
          if (reached.count(to) == 0 && (at == origin_id || !known || lists(to, at))) {  // 바로 붙은 App 은 닿는다: 그 App 의 옛 목록이 다른 길로 먼저 와도 (고리)
            reached.insert(to);
            todo.push_back(to);
          }
        }
      }
      for (auto it = links.begin(); it != links.end();) {
        if (reached.count(it->first) != 0) {
          ++it;
          continue;
        }
        gone.insert(it->first);
        it = links.erase(it);
      }
      {
        std::lock_guard<std::mutex> seen_lock(seen_mutex);
        for (auto it = heard.begin(); it != heard.end();) {
          if (reached.count(*it) != 0) {
            ++it;
            continue;
          }
          gone.insert(*it);
          confirmed_seen.erase(*it);
          std::erase_if(latched_seen, [&](const auto& entry) { return std::get<1>(entry.first) == *it; });
          seen.erase(*it);  // 다시 붙어 다시 보내는 latched (같은 seq) 를 중복으로 버리지 않게
          it = heard.erase(it);
        }
      }
      gone.erase(0);  // 낸 App 을 0 이라 적은 프레임: 0 은 "이 App 이 닫혔다" 는 뜻이라 (on_origin_gone) 남이 부르게 두지 않는다
      for (const auto id : gone) context.topics().forget_origin(id);
      if (!gone.empty()) {  // 그 실행 하나에게만 남긴 값: 다시 맞을 일이 없다
        std::lock_guard<std::mutex> latched_lock(latched_mutex);
        for (auto& [topic, entries] : latched) std::erase_if(entries, [&](const Kept& entry) { return gone.count(entry.to.exact()) != 0; });
      }
      std::lock_guard<std::mutex> nodes_lock(nodes_mutex);
      std::erase_if(other_nodes, [&](const auto& entry) { return gone.count(entry.first.first) != 0; });
    }
    for (const auto id : gone) context.topics().tell_origin_gone(id);
  }

  // ---- 노드 이름표 (__nodes: "App id\t번호\t노드 id\t노드\t클래스" 줄들) ----
  // 토픽 프레임은 낸 노드를 번호로만 싣는다. 번호는 그 App 이 1 부터 붙이고 다시 쓰지 않으며, 뜻은 처음 쓰기 전과 연결될 때 한 번 알린다.
  //   이름표를 보내는 일은 모두 nodes_mutex 안에서: 번호를 아는 스레드가 이름표보다 먼저 프레임을 보내지 않게
  static constexpr std::size_t kMaxNodeText = 256;  // 상대가 주는 것이라 묶는다. kMaxKnownNodes 도 (넘으면 이름 없이 받는다)
  std::mutex nodes_mutex;  // 아래 둘. 이 안에서 peers_mutex 를 잡는다 (거꾸로는 안 된다)
  std::unordered_map<const detail::NodeName*, std::uint32_t> my_nodes;
  std::map<std::pair<std::uint64_t, std::uint32_t>, const detail::NodeName*> other_nodes;  // (App, 번호) →

  static std::string node_line(std::uint64_t app, std::uint32_t number, const detail::NodeName& node) {
    return hex_id(app) + "\t" + std::to_string(number) + "\t" + hex_id(node.id) + "\t" + node.node + "\t" + node.node_class + "\n";
  }

  // 이 App 이 내는 메시지에 실을 노드 번호. 다른 App 의 것을 다시 내는 것 (srf topic relay) 은 0: 이 App 의 노드가 아니다
  std::uint32_t node_number(const srf_engine::detail::Delivery& delivery) {
    if (delivery.origin != 0 || delivery.node == nullptr) return 0;
    std::lock_guard<std::mutex> lock(nodes_mutex);
    const auto [entry, added] = my_nodes.try_emplace(delivery.node, static_cast<std::uint32_t>(my_nodes.size() + 1));
    if (added) send_to_others("__nodes", node_line(origin_id, entry->second, *delivery.node), nullptr);
    return entry->second;
  }

  const detail::NodeName* node_from(std::uint64_t app, std::uint32_t number) {
    if (number == 0) return nullptr;
    std::lock_guard<std::mutex> lock(nodes_mutex);
    const auto found = other_nodes.find({app, number});
    return found == other_nodes.end() ? nullptr : found->second;
  }

  // 받은 __nodes: 처음 듣는 것만 기억하고 다른 peer 들에게 잇는다 (고리에서도 끝난다). 정해진 번호의 뜻은 바꾸지 않는다
  void on_nodes(const Peer& from, const std::string& text) {
    std::lock_guard<std::mutex> lock(nodes_mutex);
    std::string fresh;
    for (const auto& line : split_lines(text)) {
      const std::size_t tab = line.find('\t');
      const std::size_t tab2 = tab == std::string::npos ? tab : line.find('\t', tab + 1);
      const std::size_t tab3 = tab2 == std::string::npos ? tab2 : line.find('\t', tab2 + 1);
      const std::size_t tab4 = tab3 == std::string::npos ? tab3 : line.find('\t', tab3 + 1);
      if (tab4 == std::string::npos) continue;
      const std::uint64_t app = std::strtoull(line.c_str(), nullptr, 16);
      const auto number = static_cast<std::uint32_t>(std::strtoul(line.c_str() + tab + 1, nullptr, 10));
      if (app == 0 || app == origin_id || number == 0 || other_nodes.size() >= kMaxKnownNodes || other_nodes.count({app, number}) != 0) continue;
      const auto* node = detail::node_name(line.substr(tab3 + 1, std::min(tab4 - tab3 - 1, kMaxNodeText)), line.substr(tab4 + 1, kMaxNodeText), std::strtoull(line.c_str() + tab2 + 1, nullptr, 16), 4 * kMaxKnownNodes);
      if (node == nullptr) continue;
      other_nodes.emplace(std::pair{app, number}, node);
      fresh += node_line(app, number, *node);
    }
    if (!fresh.empty()) send_to_others("__nodes", fresh, &from);
  }

  void share_apps(const std::string& text, const Peer* except) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot)
      if (other && other.get() != except && other->usable()) send_control(*other, "__apps", text);
  }

  // 같은 프레임을 여러 peer 에게 보낼 때 한 번만 압축한다 (직전 것을 기억 — 중계 · 여러 뷰어가 차례로 같은 프레임을 보낸다)
  //   압축은 잠금 밖에서 한다: 잠금 안에서 하면 큰 프레임 (포인트 클라우드 1 MB+) 을 누르는 동안 같은 App 의 다른 발행자 (시뮬레이터 스텝 스레드의
  //   카메라 영상 …) 가 모두 그 잠금에서 기다렸다 — 4 대 시뮬레이터가 실시간의 0.76 배로 느려졌다. 같은 프레임을 둘이 동시에 누르면 한 번 더 누를 뿐이다
  std::shared_ptr<const Frame> packed(const std::shared_ptr<const Frame>& frame) {
    if (frame->type != kPeerTopic) return frame;
    {
      std::lock_guard<std::mutex> lock(pack_mutex);
      if (pack_source == frame) return pack_result;
    }
    auto result = pack_frame(frame, options.compression_level, options.compression_min_size);
    std::lock_guard<std::mutex> lock(pack_mutex);
    pack_source = frame;
    pack_result = result;
    return result;
  }
  std::mutex pack_mutex;
  std::shared_ptr<const Frame> pack_source, pack_result;

  void handshake(Peer& peer, const Frame& frame) {
    if (frame.type != kPeerControl || (frame.topic != "__hello" && frame.topic != "__auth")) {
      reject(peer, peer.hello_ok ? "인증 전에 데이터를 보냈다"
                                 : "프로토콜 버전을 알리지 않았다 (예전 srf 빌드인가? 양쪽을 같은 버전으로 빌드하라)");
      return;
    }
    const std::string text(frame.payload.begin(), frame.payload.end());
    if (frame.topic == "__hello") {
      if (peer.hello_ok) {
        reject(peer, "hello 를 두 번 보냈다");
        return;
      }
      std::map<std::string, std::string> fields;
      for (const auto& line : split_lines(text)) {
        if (const auto eq = line.find('='); eq != std::string::npos) {
          fields[line.substr(0, eq)] = line.substr(eq + 1);
        }
      }
      const int version = fields.count("version") != 0 ? std::atoi(fields["version"].c_str()) : 0;
      if (version != kPeerProtocolVersion) {
        reject(peer, "프로토콜 버전이 다르다 (상대 v" + std::to_string(version) + ", 이쪽 v" +
                         std::to_string(kPeerProtocolVersion) + ") — 양쪽을 같은 srf 버전으로 빌드하라");
        return;
      }
      const std::uint64_t remote_id = std::strtoull(fields["id"].c_str(), nullptr, 10);
      if (remote_id == 0) {
        reject(peer, "hello 에 App id 가 없다");
        return;
      }
      if (remote_id == origin_id) {
        reject(peer, "이 App 자신이다 (서버 주소가 이 App 의 host · port 를 가리킨다)", kItself);
        return;
      }
      if (fields["name"].find('#') != std::string::npos) {
        reject(peer, "App 이름에 '#' 이 들었다 (이름#id 로 고를 수 없다)");
        return;
      }
      const bool remote_auth = fields["auth"] == "1";
      if (!peer.keyed && remote_auth) {
        reject(peer, std::string("상대는 보안이 켜져 있는데 이쪽은 꺼져 있다 (network.security)") + (peer.inbound ? " — 양쪽을 같게 한다" : " — --secret-key-file 과 --server-public-key 를 준다 (설정 파일이면 network 의 security: true · secret_key_file · servers 의 public_key)"));
        return;
      }
      if (peer.keyed && !remote_auth) {
        reject(peer, "이쪽은 보안이 켜져 있는데 상대는 꺼져 있다 (network.security) — 양쪽을 같게 한다. 저절로 낮추지 않는다");
        return;
      }
      if (peer.keyed && peer.inbound && options.clients.empty()) {
        reject(peer, "network.clients 가 비어 아무도 받지 않는다 ('" + shown(fields["name"]) + "')");
        return;
      }
      if (peer.keyed && (fields["encrypt"] == "1") != options.encrypt) {
        reject(peer, std::string("암호화 설정이 다르다 (network.encrypt: 이쪽 ") + (options.encrypt ? "true" : "false") + ", 상대 " + (options.encrypt ? "false" : "true") + ") — 양쪽을 같게 한다. 저절로 끄지 않는다");
        return;
      }
      if (peer.server_public_key && fields["key"] != public_key_text(*peer.server_public_key)) {  // 댄 것일 뿐이다: 맞아도 __auth 2 가 증명한다
        reject(peer, "서버 " + peer.endpoint + " 의 public_key 가 그 서버의 것과 다르다 (app.yaml 의 network.servers 나 --server-public-key. 적은 값은 비밀키일 수도 있어 찍지 않는다). 서버가 댄 것 (확인 안 됨): " + (fields["key"].empty() ? "없음" : shown(fields["key"])) +
                         ". 다른 App 이거나 가짜다: 그 기계에서 srf key show 로 나온 것과 맞춰 본 뒤에 고친다", kOtherKey);
        return;
      }
      {
        std::lock_guard<std::mutex> lock(peers_mutex);  // graph_json · peers() 가 이 잠금 안에서 읽는다 (접속하는 순간과 겹치면 깨진 문자열)
        peer.remote_name = fields["name"];
        peer.remote_id = remote_id;
      }
      peer.hello_ok = true;
      peer.remote_packs.store(fields["pack"] == "zstd");
      if (peer.keyed) {  // 두 hello 를 통째로 덮는다: 길에서 한 글자라도 (이름 · 암호화 여부) 바꾸면 아래의 확인이 깨진다
        const auto about = as_bytes(digest_of({"srf link", peer.inbound ? text : peer.hello, peer.inbound ? peer.hello : text}));
        peer.noise.emplace(!peer.inbound, keys, peer.server_public_key, about);
        if (!peer.inbound) send_auth(peer);
      }
      become_ready(peer);
      return;
    }
    if (!peer.noise || peer.ready.load()) {
      reject(peer, "예상하지 못한 인증 응답");
      return;
    }
    if (!peer.open) {  // 붙은 쪽: 2 를, 받은 쪽: 1 을 받았다
      const auto got = peer.noise->read(frame.payload.data(), frame.payload.size());
      if (!got) return reject(peer, peer.inbound ? "풀리지 않는 인증이다: 상대가 이 App 의 공개키를 잘못 알고 있거나 hello 가 길에서 바뀌었다 (이 App 의 공개키: " + public_key_text(keys.open) + ")" : "서버가 그 공개키의 주인임을 보이지 못했다 (가짜이거나 길에서 바뀌었다)", kOtherKey);
      if (key_mark(peer.noise->remote()) != static_cast<std::uint32_t>(peer.remote_id)) return reject(peer, "댄 App id 가 그 공개키의 것이 아니다 (다른 App 의 id 로 붙으려 했다)", kOtherKey);
      if (peer.inbound) {
        if (!door.admits(peer.remote_name, peer.noise->remote())) return reject(peer, door.refusal(peer.remote_name, peer.noise->remote()));
        if (!send_auth(peer)) return;
      }
      const auto [out, in] = peer.noise->split();
      peer.seal.emplace(out);
      peer.open.emplace(in);
      peer.opening = options.encrypt;  // 상대의 다음 글부터 암호 기록이다
      if (peer.inbound) return;
      Handshake::Bytes tag;
      if (options.encrypt) seal_from_now(peer);
      else tag.resize(kTagSize), peer.seal->seal(nullptr, 0, tag.data());
      send_control(peer, "__auth", {tag.begin(), tag.end()});
    } else {  // 받은 쪽: 3
      std::uint8_t none = 0;
      if (options.encrypt ? !frame.payload.empty() : frame.payload.size() != kTagSize || !peer.open->open(frame.payload.data(), frame.payload.size(), &none)) return reject(peer, "인증의 마지막 확인이 맞지 않는다");
      if (options.encrypt) seal_from_now(peer);
    }
    peer.remote_key = peer.noise->remote();
    peer.noise.reset();
    peer.auth_ok = true;
    become_ready(peer);
  }
  bool send_auth(Peer& peer) {
    const auto message = peer.noise->write();
    if (!message) reject(peer, "상대의 공개키가 쓸 수 없는 값이다");
    else send_control(peer, "__auth", {message->begin(), message->end()});
    return message.has_value();
  }
  // 이 뒤에 쓰기 시작하는 것은 모두 암호 기록이다. 앞의 맨글은 상대가 이미 답했으니 다 나갔다
  void seal_from_now(Peer& peer) {
    std::lock_guard<std::mutex> lock(peer.queue_mutex);
    peer.sealing = true;
    peer.encrypted.store(true);
  }

  // 조각을 모아 원래 프레임으로 되돌린다 (읽기 스레드만 부른다). 조각은 순서대로 온다 (TCP).
  void reassemble(Peer& peer, const Frame& fragment) {
    if (fragment.payload.size() < 13) {
      return;
    }
    const auto read = [&](std::size_t at) {
      std::uint32_t value = 0;
      for (int i = 0; i < 4; ++i) {
        value |= static_cast<std::uint32_t>(fragment.payload[at + static_cast<std::size_t>(i)]) << (8 * i);
      }
      return value;
    };
    const std::uint32_t id = read(0);
    const std::size_t offset = read(4);
    const std::size_t total = read(8);
    if (total > options.max_message_size) {
      if (offset == 0) complain("large " + peer.endpoint + fragment.topic, "'" + bare_topic(fragment.topic) + "' 을 받지 않았다: " + std::to_string(total) + " 바이트가 max_message_size (" + std::to_string(options.max_message_size) + ") 를 넘는다");
      return;
    }
    if (offset == 0) {
      peer.drop_assembly();
      if (fragment.payload[12] == kPeerFragment) return;  // 조각 안의 조각: 되부름으로 스택 · 메모리를 먹는다
      // 보내는 쪽은 큰 프레임을 한 번에 하나만 조각낸다: 앞의 것은 끝났거나 버려졌다 (새 id 로 4 MiB 씩 잡아 두지 못하게)
      Peer::Assembly assembly;
      assembly.frame.type = fragment.payload[12];
      assembly.frame.topic = fragment.topic;
      assembly.frame.kind = fragment.kind;
      assembly.total = total;
      peer.assembling[id] = std::move(assembly);
    }
    const auto found = peer.assembling.find(id);
    if (found == peer.assembling.end() || found->second.frame.payload.size() != offset || offset + (fragment.payload.size() - 13) > found->second.total) {
      peer.drop_assembly();  // 순서가 어긋났다: 버린다
      return;
    }
    auto& payload = found->second.frame.payload;
    if (const std::size_t next = offset + fragment.payload.size() - 13; next > payload.capacity())  // 온 만큼의 두 배까지만 잡는다: 적힌 total 만 믿고 잡지 않는다
      payload.reserve(std::min(found->second.total, std::max(2 * next, std::size_t{1} << 20)));
    payload.insert(payload.end(), fragment.payload.begin() + 13, fragment.payload.end());
    if (payload.size() >= found->second.total) {
      Frame complete = std::move(found->second.frame);
      peer.drop_assembly();
      on_frame(peer, complete);
      return;
    }
    const bool topic = found->second.frame.type == kPeerTopic || found->second.frame.type == kPeerTopicPacked;
    std::lock_guard<std::mutex> lock(peer.incoming_mutex);
    if (peer.incoming) {
      peer.incoming->received = payload.size();
    } else if (topic && payload.size() >= kQosHeaderSize) {
      const auto origin = read_origin(found->second.frame).first;
      peer.incoming = IncomingMessage{fragment.topic.substr(0, fragment.topic.find('\0')), app_name(origin), origin, payload.size(), total};
    }
  }

  // 붙은 뒤에 생긴 내 토픽을 모두에게 (2 초마다, 새 것이 있을 때만)
  std::set<std::string> told_topics;  // reap 스레드만
  // 서비스마다 하나씩 있어 서비스 목록으로 안다. 알리면 녹화 한 번에 이웃들의 토픽 목록이 서비스 수만큼 늘고 그대로 남는다 (ROS 2 도 _ 로 시작하는 이름은 목록에서 숨긴다)
  static bool unlisted(const std::string& topic) { return topic.ends_with(SERVICE_EVENT_SUFFIX); }
  void share_new_topics() {
    std::string fresh;
    for (const auto& info : context.topics().topic_info())
      if (!unlisted(info.topic) && told_topics.insert(info.topic).second) fresh += info.topic + "\t" + info.type + "\n";
    if (!fresh.empty()) send_to_others("__discover", fresh, nullptr);
  }

  void send_discover(Peer& peer) {
    // 이 프로세스의 토픽 + 다른 peer 에게서 들은 토픽 (중계하면 그 너머 토픽도 받을 수 있다)
    std::map<std::string, std::string> topics;
    for (const auto& info : context.topics().topic_info())
      if (!unlisted(info.topic)) topics[info.topic] = info.type;
    {
      std::lock_guard<std::mutex> lock(latched_mutex);
      for (const auto& [name, type] : remote_topics) topics.emplace(name, type);
    }
    std::vector<std::string> lines;
    lines.reserve(topics.size());
    for (const auto& [name, type] : topics) lines.push_back(name + "\t" + type);
    send_control(peer, "__discover", join_lines(lines));
  }

  std::vector<std::string> service_names() const {
    return context.services().names();
  }

  // 이 peer 에게 알릴 서비스: 내 것 (거리 0) + 다른 peer 로 닿는 것 (그 거리 + 1, kMaxServiceHops 까지). 그 peer 자신에게서 들은 것은 빼고 (되돌려 알리지 않는다).
  //   지난번과 같으면 보내지 않는다 (force: 처음 연결)
  void send_services(Peer& peer, bool force = false) {
    std::lock_guard<std::mutex> advertise_lock(advertise_mutex);
    std::map<std::pair<std::string, std::uint64_t>, int> best;  // (서비스, 주인) → 거리 — 같은 이름을 여러 App 이 내도 따로
    for (const auto& name : service_names()) best[{name, origin_id}] = 0;
    const auto tells = advertises_to(peer);
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot) {
      if (!other || other.get() == &peer || !other->usable()) continue;
      std::lock_guard<std::mutex> lock(other->services_mutex);
      for (const auto& [key, hops] : other->services) {
        if (hops + 1 > kMaxHops || !tells(key.first, key.second)) continue;
        const auto found = best.find(key);
        if (found == best.end() || found->second > hops + 1) best[key] = hops + 1;
      }
    }
    std::string text;  // 서비스 \t 거리 \t 주인 id (16 진수)
    for (const auto& [key, hops] : best) text += key.first + "\t" + std::to_string(hops) + "\t" + hex_id(key.second) + "\n";
    {
      std::lock_guard<std::mutex> lock(peer.services_mutex);
      if (!force && text == peer.advertised_services) return;
      peer.advertised_services = text;
    }
    send_control(peer, "__services", text);
  }

  void advertise_services() {
    if (!started || stopping.load()) {
      return;
    }
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (peer && peer->usable()) {
        send_services(*peer);
      }
    }
  }

  // 이 peer 에게 달라고 할 토픽: 내 구독 + 다른 peer 들의 구독 (그 peer 자신의 구독은 빼고 — 중계, split horizon). 지난번과 같으면 보내지 않는다.
  //   토픽마다 거리 (0 = 내 구독자, 다른 peer 것은 그 거리 + 1, kMaxHops 까지): 고리 (A–B–C–A) 에서 구독을 끊으면 서로의 광고가 한 바퀴마다 1 씩 멀어져
  //   kMaxHops 를 넘으면 사라진다 (거리가 없으면 서로를 받쳐 영영 남았다)
  void send_subscribe(Peer& peer, bool force = false) {
    std::lock_guard<std::mutex> advertise_lock(advertise_mutex);
    std::map<std::pair<std::string, std::uint64_t>, std::pair<int, std::string>> best;  // (토픽, 구독한 App) → 거리, 받을 App 의 글
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      for (const auto& [topic, ad] : subscriptions)
        if (!locked() || about_topic(topic)) best[{topic, origin_id}] = {0, ad.text};  // 목록이 있으면 내 구독은 세션 안에서만 알린다 (send_list) — 목록에 없는 App 이 보내도 받지 않으니까
    }
    best[{kSessionTopic, origin_id}] = {};
    if (locked()) best[{kLockedTopic, origin_id}] = {};
    const auto tells = advertises_to(peer);
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot) {
      if (!other || other.get() == &peer || !other->usable()) continue;
      std::lock_guard<std::mutex> lock(other->subscription_mutex);
      for (const auto& [key, ad] : other->subscription_apps) {
        if (ad.hops + 1 > kMaxHops || !tells(key.first, key.second)) continue;
        const auto found = best.find(key);
        if (found == best.end() || found->second.first > ad.hops + 1) best[key] = {ad.hops + 1, ad.text};
      }
    }
    std::string text;  // 토픽 \t 거리 \t 구독한 App id (16 진수) [\t 받을 App]
    for (const auto& [key, ad] : best) text += key.first + "\t" + std::to_string(ad.first) + "\t" + hex_id(key.second) + (ad.second.empty() ? "" : "\t" + ad.second) + "\n";
    {
      std::lock_guard<std::mutex> lock(peer.subscription_mutex);
      if (!force && text == peer.advertised_subscriptions) return;
      peer.advertised_subscriptions = text;
    }
    send_control(peer, "__subscribe", text);
  }

  void propagate_subscriptions() {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (peer && peer->usable()) send_subscribe(*peer);
    }
  }

  void refuse_large(const std::string& topic, std::size_t size, bool is_latched) {
    too_large.fetch_add(1);
    system_log(LogLevel::Error, "srf.net", "'%s' 을 다른 App 에 보내지 않았다: %zu 바이트가 max_message_size (%zu) 를 넘는다", topic.c_str(), size, options.max_message_size);
    if (!is_latched) return;
    std::lock_guard<std::mutex> lock(latched_mutex);
    latched.erase(topic);  // 늦게 온 구독자가 앞의 것을 지금 것으로 알지 않게
  }

  // 이 프로세스 안에 이 토픽 구독자가 있나 (받은 프레임을 디코드할지)
  bool locally_subscribed(const std::string& topic) {
    std::lock_guard<std::mutex> lock(subscriptions_mutex);
    return subscriptions.count(topic) != 0;
  }

  // 이 토픽을 보낼 곳. peers: 받는 App 을 적지 않고 그대로 보낼 이웃, apps: 받는 App 을 적어 길 하나로 보낼 것 (deliver) —
  //   latched (늦게 온 App 에게도 낸 App 이 준다), 고른 App (to), 그리고 길이 둘 이상인 App 이 있을 때 (같은 것이 두 번 나가지 않게)
  struct Receivers {
    std::vector<std::shared_ptr<Peer>> peers;
    std::set<std::uint64_t> apps;
    bool requested = false;  // 구독을 알린 App 이 있다 (코덱 경고용)
  };
  // publisher: 처음 낸 App (중계하면 이 App 이 아니다). 그것을 받겠다고 한 구독에만 보낸다
  template <class Allowed>
  Receivers receivers(const std::string& topic, const AppFilter& to, bool is_latched, std::uint64_t publisher, const Peer* except, const Allowed& allowed) {
    Receivers out;
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    bool twice = false;
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == except || !peer->usable()) continue;
      bool wanted = false;
      const auto add = [&](std::uint64_t app) {
        if (!to.matches(app) || !allowed(app)) return;
        wanted = true;
        if (!out.apps.insert(app).second) twice = true;
      };
      std::lock_guard<std::mutex> lock(peer->subscription_mutex);
      if (!peer->discovered && !is_latched) add(peer->remote_id);  // 아직 구독을 모른다. latched 는 구독을 알렸을 때 준다
      for (auto it = peer->subscription_apps.lower_bound({topic, 0}); it != peer->subscription_apps.end() && it->first.first == topic; ++it)
        if (it->second.from.matches(publisher)) add(it->first.second), out.requested = out.requested || wanted;
      if (wanted) out.peers.push_back(peer);
    }
    if (!about_topic(topic) && (is_latched || twice || !to.any())) out.peers.clear();
    else out.apps.clear();
    return out;
  }

  // 받는 App 이 적힌 프레임을 그 App 들 쪽으로 (도장은 받은 그대로)
  void pass_on(Peer& from, const std::string& topic, const Frame& frame, const Address& to) {
    std::set<std::uint64_t> apps;
    for (const auto& [app, seal] : to) apps.insert(app);
    for (const auto& [route, group] : routes_to(apps, &from)) {
      Address part;
      std::copy_if(to.begin(), to.end(), std::back_inserter(part), [&, &chosen = group](const auto& entry) { return chosen.count(entry.first) != 0; });
      Frame out = frame;
      out.topic = addressed_topic(topic, part);
      route->send(std::make_shared<const Frame>(std::move(out)), Peer::WhenFull::drop);  // 중계는 기다리지 않는다: 이 peer 가 느려도 받은 쪽 읽기 스레드 (다른 peer 들) 를 막지 않게 — 큐가 가득이면 버린다
    }
  }

  // 받은 피어 토픽 · 액션 이벤트 프레임을 그대로 (디코드 · 다시 인코드 없이) 원하는 다른 peer 들에게
  void forward(Peer& from, const std::shared_ptr<const Frame>& frame) {
    if (!about_topic(frame->topic) && !relay_now()->given.enabled) return;  // 중계 안 함: 직접 연결된 쪽끼리만
    const auto origin = read_origin(*frame).first;
    const auto to = receivers(frame->topic, {}, false, origin, &from, [&](std::uint64_t app) { return app != origin && relays_topic(frame->topic, origin, app); });
    for (const auto& peer : to.peers) peer->send(frame, Peer::WhenFull::drop);
    if (to.apps.empty()) return;
    Address address;
    for (const auto app : to.apps) address.emplace_back(app, Seal{});
    pass_on(from, frame->topic, *frame, address);
  }

  // 보낼 수 없는 글 (너무 많은 App · 되풀이 수를 적은 regex) 이면 모두 달라고 한다: 거르기는 구독이 받은 뒤에 한다
  static Wanted advertised(const AppFilter& from) {
    try {
      return {0, detail::wire_text(from), from};
    } catch (const std::invalid_argument&) {
      return {};
    }
  }
  // 상대의 광고 한 줄. built: 이미 지은 필터 (글 → 필터) — regex 를 광고마다 다시 짓지 않고, 서로 다른 글의 수를 묶는다. 읽을 수 없으면 아무것도 보내지 않는다
  static constexpr std::size_t kMaxWantedTexts = 256;
  Wanted read_wanted(std::uint64_t app, int hops, std::string text, std::map<std::string, AppFilter>& built) {
    if (text.empty()) return {hops, {}, {}};
    auto found = built.find(text);
    if (found == built.end()) {
      AppFilter from = no_app();
      try {
        if (built.size() >= kMaxWantedTexts) throw std::invalid_argument("too many different App lists");
        from = detail::read_wire(text);
      } catch (const std::exception& error) {
        complain("wanted " + hex_id(app), "'" + tag(app) + "' 의 구독 광고를 읽을 수 없다: " + error.what());
        return {hops, std::move(text), std::move(from), false};
      }
      found = built.emplace(text, std::move(from)).first;
    }
    return {hops, std::move(text), found->second};
  }

  void update_subscriptions() {
    std::unique_lock<std::mutex> turn(update_mutex);
    auto wanted = context.topics().wanted();
    // receive_remap: 로컬 cmd_vel_teleop을 구독해도 peer에게는 cmd_vel을 달라고 해야 한다.
    std::map<std::string, AppFilter> remapped;
    for (const auto& [remote, local] : options.receive_remap)
      if (const auto found = wanted.find(local); found != wanted.end() && remote != local) remapped.emplace(remote, found->second);
    for (const auto& [remote, from] : remapped)
      if (const auto [found, fresh] = wanted.try_emplace(remote, from); !fresh) found->second = found->second.either(from);
    std::map<std::string, Wanted> topics;
    for (const auto& [topic, from] : wanted) topics.emplace(topic, advertised(from));
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      if (topics == subscriptions) {
        return;
      }
      {
        std::lock_guard<std::mutex> seen_lock(seen_mutex);
        std::erase_if(latched_seen, [&](const auto& entry) {  // 받지 않던 App 의 것도: 다시 받을 때 중복이라고 버리지 않게
          if (entry.second.kept) return false;
          const auto asked = subscriptions.find(bare_topic(std::get<0>(entry.first)));
          return asked == subscriptions.end() || !asked->second.from.matches(std::get<1>(entry.first));
        });
      }
      subscriptions = topics;
    }
    turn.unlock();
    if (peer_debug()) {
      std::string names;
      for (const auto& [topic, ad] : topics) names += topic + "\n";
      system_log(LogLevel::Debug, "srf.net", "subscribe %zu topics: %s", topics.size(), names.c_str());
    }
    propagate_subscriptions();
    send_lists();
  }

  // 요청 · 답의 도장이 덮는 것. 부른 App · 받는 App 은 세션 키가, 답이 어느 요청의 것인지는 번호가 묶는다
  static srf_engine::hash::Sha256 request_digest(const std::string& service, const RpcEnvelope& envelope) {
    return digest_of({"request", service, envelope.request_type, envelope.response_type, envelope.caller_node, hex_id(envelope.caller_node_id), envelope.to, view(envelope.payload)});
  }
  static srf_engine::hash::Sha256 answer_digest(const RpcEnvelope& envelope) {
    const char status = static_cast<char>(envelope.status);
    return digest_of({"answer", {&status, 1}, envelope.request_type, envelope.response_type, view(envelope.payload), envelope.error});
  }
  static std::vector<std::uint8_t> seal_bytes(const Seal& seal) {
    RpcWriter writer;
    write_seal(writer, seal);
    return std::move(writer.data);
  }
  static Seal seal_of(const RpcEnvelope& envelope) {
    if (envelope.seal.size() != kSealSize) return {};
    RpcReader reader(envelope.seal);
    return read_seal(reader);
  }

  // caller · request: 도장 찍힌 요청에 대한 답이면 답에도 찍는다
  void send_rpc_error(const std::shared_ptr<Peer>& peer, std::uint32_t request_id,
                      const std::string& request_type, const std::string& error, std::uint64_t caller = 0, const Seal& request = {}) {
    if (!peer || !peer->usable()) {
      return;
    }
    RpcEnvelope response;
    response.request_id = request_id;
    response.status = kRpcError;
    response.request_type = request_type;
    response.error = error;
    if (request.present()) {
      if (const auto seal = sessions.answer(caller, request, answer_digest(response))) response.seal = seal_bytes(*seal);
    }
    Frame frame;
    frame.type = kFrameRpcResponse;
    frame.kind = Kind::Rpc;
    frame.payload = encode_rpc_envelope(response);
    peer->send(frame);
  }

  // 막 붙은 이웃의 서비스 목록 (__services) 은 조금 뒤에 온다. 그 서비스로 가는 길이 없으면 이웃이 저마다 목록을 한 번 줄 때까지 기다린다:
  //   짐작으로 이웃에게 보내면, 그 이웃의 것이 아닐 때 답이 없어 시간 초과로 끝난다
  void wait_for_services(const std::string& service, const AppFilter& to, double timeout) {
    const auto told = [&] {
      std::lock_guard<std::mutex> lock(peers_mutex);
      return std::all_of(peers.begin(), peers.end(), [](const auto& peer) { return !peer || !peer->usable() || peer->services_told; });
    };
    for (const double deadline = steady_seconds() + timeout; !told() && !service_route(service, nullptr, to).first && !stopping.load() && steady_seconds() < deadline;) {
      refuse_when_stopped(service);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  std::any remote_call(const std::string& service, std::type_index request_type,
                       const void* request, std::type_index response_type, const AppFilter& chosen) {
    const auto* caller = std::exchange(detail::calling_node(), nullptr);
    // 대상을 안 줬으면 지금 스레드의 대상 (PublishTargetScope — 웹 viz 가 "보는 로봇" 에게 보낼 때) 을 쓴다
    const AppFilter to = chosen.any() ? detail::publish_target().apps() : chosen;
    if (stopping.load()) {
      throw std::runtime_error("PeerNetwork가 종료됐다");
    }
    refuse_when_stopped(service);
    const auto request_name = rpc_type_name(request_type);
    if (!request_name) {
      throw std::runtime_error("원격 서비스 요청 타입이 등록되지 않았다: " + service);
    }
    const auto response_name = rpc_type_name(response_type);
    if (!response_name) {
      throw std::runtime_error("원격 서비스 응답 타입이 등록되지 않았다: " + service);
    }
    std::vector<std::uint8_t> payload = encode_rpc_request(service, request_type, request);
    if ((request_type == std::type_index(typeid(SendGoalRequest)) ||
         request_type == std::type_index(typeid(CancelGoalRequest))) &&
        payload.empty()) {
      throw std::runtime_error("액션 goal을 인코딩하지 못했다: " + service);
    }

    const double timeout = options.rpc_timeout_sec > 0.0 ? options.rpc_timeout_sec : 5.0;
    wait_for_services(service, to, timeout);
    // 광고한 peer 중 가장 가까운 하나에만 (중계로 여러 길이 있어도 한 번만 불린다)
    //   App 을 골랐으면 그 App 의 것으로만 (target 을 실어 중계하는 App 들도 그쪽으로만 보낸다)
    std::uint64_t target = to.exact();
    if (!to.any() && target == 0) {
      const auto found = owners(service, to);
      detail::refuse_many(service, to, found);
      if (!found.empty()) target = *found.begin();
    }
    const auto known = known_apps();
    // 보안을 켰으면 공개키를 아는 App 만 부른다: 모르는 App 에게 보내면 요청이 새고, 그 답이 누구의 것인지도 모른다
    const auto no_key = [&](std::uint64_t app) { return std::runtime_error("'" + tag(app) + "' 의 공개키를 모른다: '" + service + "' 를 부르지 않았다 (" + kGiveKey + ")"); };
    const AppFilter wanted = target != 0 ? app_id(target) : to;
    auto [route, owner] = service_route(service, nullptr, wanted, [&](std::uint64_t app) { return !options.security_on() || known.of(app).has_value(); });
    if (options.security_on()) {
      if (const auto stranger = route ? 0 : service_route(service, nullptr, wanted).second; stranger != 0) throw no_key(stranger);
    }
    if (!route) {
      throw ServiceNotFoundError("no peer serves '" + service + "'" + (to.any() ? "" : " (app " + to_string(to) + ")"));
    }
    const std::uint64_t server = owner;  // 부를 App
    if (!to.any()) target = owner;
    if (options.security_on()) require_session(service, server, timeout);
    const std::uint32_t request_id = next_rpc_id.fetch_add(1);
    RpcEnvelope envelope;
    envelope.request_id = request_id;
    envelope.status = kRpcRequest;
    envelope.request_type = *request_name;
    envelope.response_type = *response_name;
    envelope.payload = std::move(payload);
    envelope.caller = origin_id;
    if (caller != nullptr) envelope.caller_node = caller->node.substr(0, kMaxNodeText), envelope.caller_node_id = caller->id;
    if (to.names_node()) envelope.to = detail::wire_text(to);
    PendingRpc waiting;
    if (options.security_on()) {
      const auto seal = sessions.seal(server, "call " + service, request_digest(service, envelope));
      if (!seal) throw std::runtime_error("'" + tag(server) + "' 와의 세션이 막 끝났다: 다시 부른다");
      waiting.server = target = server;  // 도장은 그 App 에게만 맞는다
      waiting.seal = *seal;
      envelope.seal = seal_bytes(*seal);
    }
    envelope.target = target;
    const std::size_t plain_size = envelope.payload.size();  // 상한은 푼 크기로 본다 (받는 쪽도 그렇게 막는다)
    envelope.packed = pack_body(envelope.payload, options.compression_level, options.compression_min_size);
    const auto frame = std::make_shared<const Frame>(Frame{kFrameRpcRequest, service, Kind::Rpc, encode_rpc_envelope(envelope)});
    if (request_type == std::type_index(typeid(SendGoalRequest))) {  // 결과 · 피드백은 토픽으로 온다: 막 붙어 내 구독이 아직 안 갔으면 서버가 버리니, 요청보다 먼저 알린다
      if (options.security_on()) send_list(server);
      else send_subscribe(*route, true);
    }
    envelope = {};  // 큰 요청을 두 벌 쥐지 않는다
    if (const std::size_t size = std::max(plain_size, frame->payload.size()); size > options.max_message_size) throw std::runtime_error("service '" + service + "': 요청이 " + std::to_string(size) + " 바이트로 max_message_size (" + std::to_string(options.max_message_size) + ") 를 넘는다");
    waiting.heard = std::chrono::steady_clock::now();
    waiting.asked.assign(1, route);
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      rpc_pending[request_id] = std::move(waiting);
    }
    route->send(frame);

    PendingRpc result;
    {
      std::unique_lock<std::mutex> lock(rpc_mutex);
      PendingRpc& pending = rpc_pending.at(request_id);  // 지우는 것은 이 함수뿐이다
      while (!pending.done) {
        const auto until = pending.heard + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout));
        if (std::chrono::steady_clock::now() >= until) {
          rpc_pending.erase(request_id);
          throw ServiceTimeoutError("service '" + service + "' timeout");
        }
        if (const auto* stop = detail::call_stop(); stop == nullptr) {
          rpc_cv.wait_until(lock, until);
        } else if (stop->load()) {
          rpc_pending.erase(request_id);
          throw std::runtime_error("service '" + service + "': the caller is closing");
        } else {
          rpc_cv.wait_until(lock, std::min(until, std::chrono::steady_clock::now() + std::chrono::milliseconds(50)));
        }
      }
      result = std::move(pending);
      rpc_pending.erase(request_id);
    }
    if (!result.ok) {
      throw std::runtime_error(result.error.empty() ? "remote service failed" : result.error);
    }
    std::any response = decode_rpc_response(service, result.response_type, result.payload.data(),
                                            result.payload.size());
    if (!response.has_value()) {
      throw std::runtime_error("service '" + service + "' 응답을 디코드하지 못했다");
    }
    return response;
  }

  void rpc_loop(RpcLane& lane) {
    while (true) {
      RpcTask task;
      {
        std::unique_lock<std::mutex> lock(lane.mutex);
        lane.cv.wait(lock, [&] { return stopping.load() || !lane.queue.empty(); });
        if (lane.queue.empty()) {
          if (stopping.load()) {
            return;
          }
          continue;
        }
        task = std::move(lane.queue.front());
        lane.queue.pop_front();
      }
      if (stopping.load()) {
        return;
      }
      const auto types = context.services().service_types(task.service);
      if (!types) {
        continue;  // 이 peer가 서비스 주인이 아니다 (broadcast 요청)
      }
      std::any request =
          decode_rpc_request(task.service, task.request_type, task.payload.data(), task.payload.size());
      if (!request.has_value()) {
        send_rpc_error(task.peer, task.request_id, task.request_type,
                       "service request type mismatch: " + task.service, task.caller, task.seal);
        continue;
      }
      const auto response_name = rpc_type_name(types->second);
      if (!response_name || !rpc_type_registered(types->second)) {
        send_rpc_error(task.peer, task.request_id, task.request_type,
                       "service response type is not registered: " + task.service, task.caller, task.seal);
        continue;
      }
      std::vector<std::uint8_t> payload;
      try {
        const detail::OriginScope scope(task.caller, task.caller_node);  // 핸들러 안의 net::message_origin()
        payload = context.services().invoke_encoded(
            task.service, request, [](std::type_index type, const void* value) {
              return encode_rpc_value(type, value);
            });
      } catch (const std::exception& error) {
        send_rpc_error(task.peer, task.request_id, task.request_type, error.what(), task.caller, task.seal);
        continue;
      }
      if (payload.empty() && *response_name != "std_msgs/Empty") {
        send_rpc_error(task.peer, task.request_id, task.request_type,
                       "service response encoding failed: " + task.service, task.caller, task.seal);
        continue;
      }
      RpcEnvelope envelope;
      envelope.request_id = task.request_id;
      envelope.status = kRpcOk;
      envelope.request_type = task.request_type;
      envelope.response_type = *response_name;
      envelope.payload = std::move(payload);
      if (task.seal.present()) {
        if (const auto seal = sessions.answer(task.caller, task.seal, answer_digest(envelope))) envelope.seal = seal_bytes(*seal);
      }
      const std::size_t plain_size = envelope.payload.size();
      envelope.packed = pack_body(envelope.payload, options.compression_level, options.compression_min_size);
      const auto frame = std::make_shared<const Frame>(Frame{kFrameRpcResponse, {}, Kind::Rpc, encode_rpc_envelope(envelope)});
      if (const std::size_t size = std::max(plain_size, frame->payload.size()); size > options.max_message_size) {
        send_rpc_error(task.peer, task.request_id, task.request_type, "답이 " + std::to_string(size) + " 바이트로 max_message_size 를 넘는다: " + task.service, task.caller, task.seal);
        continue;
      }
      if (task.peer) {
        task.peer->send(frame);
      }
    }
  }

  void on_publish(const std::string& topic, std::type_index type,
                  const std::shared_ptr<const void>& message, QoS qos, const srf_engine::detail::Delivery& delivery) {
    if (stopping.load()) {
      return;
    }
    if (t_origin_peer != nullptr && t_origin_topic == topic && detail::receiving_origin() != 0) {  // 0 = 그것을 받은 콜백이 같은 토픽에 낸 것 (OriginScope): 이 App 의 것이라 보낸다
      return;  // 받은 프레임을 로컬로 다시 발행한 것: 다른 peer 에게는 on_frame 이 받은 그대로 이미 넘겼다 (forward)
    }
    {  // 이 앱이 내는 토픽 (srf app graph — 같은 토픽을 여러 앱이 내는지)
      std::lock_guard<std::mutex> lock(published_mutex);
      if (published.find(topic) == published.end() && published.insert(topic).second) {  // 처음 낸다: 2 초를 기다리지 않고 바로 알린다 (녹화가 앞부분을 덜 놓친다)
        { const std::lock_guard<std::mutex> retired_lock(retired_mutex); new_topic = true; }
        retired_cv.notify_all();
      }
    }
    if (type == std::type_index(typeid(ActionEvent))) {
      // 액션 이벤트는 피드백/결과 타입이 action 이름마다 다르다. 코덱이 없으면 로컬 전용.
      //   payload = [QoS 헤더 (KEEP_ALL · origin · seq)][이벤트] — 토픽처럼 구독한 peer 에게만, 중계 · 고리 중복 제거도 같게
      const auto* event = static_cast<const ActionEvent*>(message.get());
      if (event == nullptr) {
        return;
      }
      auto to = locked() ? Receivers{} : receivers(topic, {}, false, origin_id, nullptr, [](std::uint64_t) { return true; });
      to.apps.merge(listeners(topic));  // 보안을 켰으면 확인된 App 에게만
      if (to.peers.empty() && to.apps.empty()) {
        return;
      }
      const std::vector<std::uint8_t> body = encode_action_event(topic, *event);
      if (body.empty()) {
        return;
      }
      RpcWriter writer;
      write_qos(writer, QOS_KEEP_ALL, origin_id, next_seq.fetch_add(1), context.now(), node_number(delivery));
      writer.data.insert(writer.data.end(), body.begin(), body.end());
      auto frame = std::make_shared<const Frame>(Frame{kFrameActionEvent, topic, Kind::Rpc, std::move(writer.data)});
      // 느린 청취자 (녹화) 때문에 액션이 늦어지지 않게 기다리지 않는다. 결과는 부른 쪽이 기다리는 하나라 버리지도 않는다
      const auto when_full = event->has_result ? Peer::WhenFull::queue : Peer::WhenFull::drop;
      for (const auto& peer : to.peers) peer->send(frame, when_full);
      deliver(to.apps, frame, when_full);
      return;
    }
    // 피어가 없거나 아무도 이 토픽을 구독하지 않으면 직렬화/복사를 하지 않는다.
    // latched는 나중에 붙을 피어를 위해 캐시해야 하므로 항상 인코딩한다.
    const AppFilter& to = detail::publish_target();
    refuse_ambiguous(to);
    const std::string nodes = to.names_node() ? '\1' + detail::wire_text(to) : std::string();  // 듣는 App 이 없어도 보낼 수 없는 글은 여기서 오류다
    const bool is_latched = qos.latched();
    Receivers targets;
    const bool open = !locked() || about_topic(topic);  // 구독 광고만 보고 보내도 되나 (목록이 있으면 확인된 구독자에게만)
    const auto find_receivers = [&] {
      if (open) {
        targets = receivers(topic, to, is_latched, origin_id, nullptr, [](std::uint64_t) { return true; });
      } else {
        targets.apps = listeners(topic, to);
        targets.requested = !targets.apps.empty();
        if (targets.apps.empty() && !to.any()) {
          std::lock_guard<std::mutex> lock(attempts_mutex);
          unsent_to = to;
        }
      }
    };
    find_receivers();
    if (targets.peers.empty() && targets.apps.empty() && !is_latched) {
      return;
    }
    const TopicType* codec = find_topic_type(type);
    if (codec == nullptr) {
      if (!targets.requested) {
        return;
      }
      std::lock_guard<std::mutex> lock(latched_mutex);
      if (missing_codecs.insert(topic).second) {
        system_log(LogLevel::Warn, "srf.net", "\'%s\' 타입(%s)에 토픽 코덱이 없어 원격으로 보내지 않는다 (srf_engine::net::register_topic_type)",
                     topic.c_str(), type.name());
      }
      return;
    }
    Frame frame;
    frame.type = kPeerTopic;
    frame.topic = topic + nodes;
    frame.kind = codec->kind;
    RpcWriter writer;
    writer.deflate_depth = false;
    write_qos(writer, qos, origin_id, next_seq.fetch_add(1), context.now(), node_number(delivery));  // 중계는 on_frame 이 받은 프레임 그대로 (원래 origin · seq)
    codec->encode(writer, message.get());
    frame.payload = std::move(writer.data);
    if (frame.payload.size() > options.max_message_size) return refuse_large(topic, frame.payload.size(), is_latched);
    auto shared = std::make_shared<const Frame>(std::move(frame));
    if (is_latched) {
      if (options.compression_level > 0) shared = pack_frame(shared, options.compression_level, options.compression_min_size);  // 눌린 채 든다: 늦은 구독자마다 다시 누르지 않고, 읽기 스레드를 붙잡지 않는다
      const std::size_t keep = qos.depth.value_or(kMaxQueue);
      const std::string chosen = to_string(to);  // depth 는 낸 노드와 고른 대상마다: 다른 노드 · 다른 App 에게 남긴 값을 밀어내지 않는다
      const std::string node = delivery.node ? delivery.node->node : std::string();
      const auto same = [&](const Kept& entry) { return entry.node == node && to_string(entry.to) == chosen; };
      std::lock_guard<std::mutex> lock(latched_mutex);
      auto& entries = latched[topic];
      entries.push_back({shared, to, node});
      while (static_cast<std::size_t>(std::count_if(entries.begin(), entries.end(), same)) > keep) entries.erase(std::find_if(entries.begin(), entries.end(), same));
      find_receivers();  // 남기는 것과 받을 App 을 고르는 것을 함께: 그 앞에 구독한 App 은 여기서, 뒤에 구독한 App 은 남긴 것으로 — 한 번씩만 받는다
    }
    // 서비스가 불린 것을 알리는 토픽: 듣는 App (녹화) 이 느리다고 처리기와 답이 기다리지 않는다. 못 보낸 것은 센다 (events_lost)
    const auto when_full = type == std::type_index(typeid(msgs::ServiceEvent)) ? Peer::WhenFull::drop : Peer::WhenFull::wait;
    for (const auto& peer : targets.peers) peer->send(shared, when_full);
    if (!targets.apps.empty()) deliver(targets.apps, shared, when_full);
  }

  // 받은 토픽 · 액션 이벤트를 넘길 App 들에게 넘기고, 이 App 이 처리할 것이면 돌려준다 (아니면 nullptr).
  //   고리로 돌아 다시 온 것 · 내가 보낸 것이 되돌아온 것은 버린다. 내 앞으로 온 것은 도장을 먼저 본다 —
  //   도장 없는 순번을 먼저 적어 두면, 아무 App 이나 앞으로 올 순번을 지어 보내 진짜를 중복으로 버리게 할 수 있다
  std::shared_ptr<const Frame> take(Peer& peer, Frame& frame, const QoS& qos) {
    const auto [origin, seq] = read_origin(frame);
    const auto fresh = [&, origin = origin, seq = seq](const Address& to) {
      if (first_time(origin, seq, to)) return true;
      duplicates.fetch_add(1, std::memory_order_relaxed);
      return false;
    };
    // 압축된 것은 이 App 이 쓸 때만 푼다: 중계만 하면 눌린 그대로 넘긴다. 깨진 것은 그 프레임만 버린다 — 연결을 끊으면 멀리 있는 App 하나가 가운데 App 과의 연결을 끊을 수 있다
    const auto usable = [&, origin = origin](const Frame& got) -> std::optional<Frame> {
      if (!qos.latched() && !locally_subscribed(bare_topic(got.topic))) return std::nullopt;
      auto plain = unpack_frame(got, options.max_message_size);
      if (!plain) complain("packed " + hex_id(origin), "'" + tag(origin) + "' 의 '" + bare_topic(got.topic) + "' 을 버렸다: 압축을 풀 수 없다 (깨졌거나, 푼 크기가 max_message_size 를 넘는다)");
      return plain;
    };
    auto addressed = read_address(frame.topic);
    if (!addressed) {
      if (bare_topic(frame.topic) != frame.topic || !fresh({})) return nullptr;  // 노드를 고른 것은 늘 받는 App 을 적는다
      auto shared = std::make_shared<const Frame>(std::move(frame));
      forward(peer, shared);
      if (shared->type == kPeerTopicPacked) {
        auto plain = usable(*shared);
        if (!plain) return nullptr;
        shared = std::make_shared<const Frame>(std::move(*plain));
      }
      return accept(*shared, origin, nullptr) ? shared : nullptr;
    }
    auto& [topic, to] = *addressed;
    std::optional<Seal> mine;
    Address others;
    for (auto& entry : to) {
      if (entry.first == origin_id) mine = entry.second;
      else if (relays_topic(topic, origin, entry.first)) others.push_back(entry);
    }
    if (!others.empty() && fresh(others)) pass_on(peer, topic, frame, others);
    if (!mine) return nullptr;
    frame.topic = topic;
    if (frame.type == kPeerTopicPacked) {
      auto plain = usable(frame);
      if (!plain) return nullptr;
      frame = std::move(*plain);
    }
    if (!accept(frame, origin, &*mine)) return nullptr;
    const bool kept = !locked() || options.trust_known_apps || sessions.vouched(origin);
    if (!kept) frame.payload[2] = 0;  // 내 목록에 없는 App 의 값은 남겨 두지 않는다 (나중에, 누구 것인지 적지 않은 구독이 받지 않게)
    // 남이 되풀이한 것은 도장의 번호가 막았다. 여기는 낸 App 이 다른 길로 다시 준 것
    if (!(qos.latched() ? first_latched(frame, kept) : first_time(origin, seq, {{origin_id, {}}}, locked() && mine->present()))) {
      duplicates.fetch_add(1, std::memory_order_relaxed);
      return nullptr;
    }
    return std::make_shared<const Frame>(std::move(frame));
  }

  // 받은 글 → 필터. 프레임마다 regex 를 다시 짓지 않게 기억한다
  AppFilter chosen_nodes(const std::string& text) {
    std::lock_guard<std::mutex> lock(selectors_mutex);
    if (const auto known = selectors.find(text); known != selectors.end()) return known->second;
    if (selectors.size() >= 64) selectors.clear();  // 상대가 짓는 글이라 묶는다
    return selectors.emplace(text, detail::read_wire(text)).first->second;
  }
  std::mutex selectors_mutex;
  std::map<std::string, AppFilter> selectors;

  void on_frame(Peer& peer, Frame& frame) {
    if (!peer.ready.load()) {
      handshake(peer, frame);
      return;
    }
    if (frame.type == kPeerFragment) {
      reassemble(peer, frame);
      return;
    }
    // 조각으로 오던 토픽이 통째로 왔다: 보내는 쪽이 옛 것을 버리고 새 것으로 갈아탔다 (같은 토픽은 순서대로 나간다)
    if (!is_rpc(frame) && !peer.assembling.empty() && !is_rpc(peer.assembling.begin()->second.frame) && queue_topic(peer.assembling.begin()->second.frame.topic) == queue_topic(frame.topic)) peer.drop_assembly();
    if (frame.type == kFrameSession) {
      on_session(peer, frame);
      return;
    }
    if (frame.type == kFrameRpcResponse) {
      auto envelope = decode_rpc_envelope(frame.payload);
      frame.payload = std::vector<std::uint8_t>();  // 큰 답을 두 벌 쥐지 않는다
      if (!envelope) {
        return;
      }
      if (envelope->status == kRpcProgress) return rpc_moving(peer, envelope->request_id);
      std::shared_ptr<Peer> relay_to;  // 중계한 요청의 응답: 잠금을 놓은 뒤 요청한 peer 에게 (보내다 기다려도 다른 RPC 를 막지 않게)
      std::uint32_t relay_id = 0;
      bool mine = false;
      {
        std::lock_guard<std::mutex> lock(rpc_mutex);
        if (!asked_locked(peer, envelope->request_id)) return;  // 늦게 온 답이거나, 묻지 않은 App 이 지어낸 답
        mine = rpc_pending.count(envelope->request_id) != 0;
      }
      if (envelope->packed) {  // 내가 부른 것의 답만 푼다 (잠금 밖에서)
        if (mine && !unpack_body(envelope->payload, options.max_message_size)) envelope->status = kRpcError, envelope->error = std::string("답의 ") + kBrokenRpc, envelope->payload.clear();
      }
      {
        std::unique_lock<std::mutex> lock(rpc_mutex);
        const auto found = rpc_pending.find(envelope->request_id);
        if (found == rpc_pending.end()) {
          // 중계한 요청의 응답이면 요청한 peer 에게 그쪽 id 로 되돌린다
          const auto relayed = rpc_relayed.find(envelope->request_id);
          if (relayed == rpc_relayed.end()) return;  // 늦게 온 응답
          relay_to = relayed->second.requester.lock();
          relay_id = relayed->second.request_id;
          rpc_relayed.erase(relayed);
        } else {
          PendingRpc& pending = found->second;
          if (pending.server != 0 && !sessions.check_answer(pending.server, pending.seal, answer_digest(*envelope), seal_of(*envelope))) {
            if (envelope->status == kRpcOk) {  // 지어낸 답: 진짜 답을 계속 기다린다
              const std::uint64_t server = pending.server;
              lock.unlock();
              complain("answer " + hex_id(server), "'" + tag(server) + "' 의 서비스 답을 버렸다: 도장이 맞지 않는다 (가운데서 바뀌었다)");
              return;
            }
            envelope->error += " (이 답은 확인되지 않았다 — 가운데 App 이 했을 수 있다)";
          }
          pending.done = true;
          pending.ok = envelope->status == kRpcOk;
          pending.response_type = envelope->response_type;
          pending.payload = std::move(envelope->payload);
          pending.error = envelope->error;
        }
      }
      if (relay_id == 0) {
        rpc_cv.notify_all();
        return;
      }
      if (relay_to && relay_to->usable()) {
        envelope->request_id = relay_id;
        relay_to->send(std::make_shared<const Frame>(Frame{kFrameRpcResponse, {}, Kind::Rpc, encode_rpc_envelope(*envelope)}));
      }
      return;
    }
    if (frame.type == kFrameRpcRequest) {
      auto envelope = decode_rpc_envelope(frame.payload);
      frame.payload = std::vector<std::uint8_t>();
      if (!envelope || envelope->status != kRpcRequest) {
        return;
      }
      const bool mine = (envelope->target == 0 || envelope->target == origin_id) && context.services().service_types(frame.topic);
      if (!mine) {
        // 내 서비스가 아니다 (또는 다른 App 을 골랐다): 닿는 peer 가 있으면 중계 (새 id 로 — 응답을 요청한 peer 에게 되돌린다), 없으면 무시 (그 사이 사라졌다)
        if (envelope->hops >= kMaxHops) return;  // 고리에서 도는 요청 (광고가 아직 맞춰지는 중)
        const AppFilter to = envelope->target != 0 ? app_id(envelope->target) : AppFilter{};
        const auto route = service_route(frame.topic, &peer, to, [&](std::uint64_t owner) { return relays(frame.topic, envelope->caller, owner); }).first;
        if (!route) {
          if (envelope->target != 0 && service_route(frame.topic, &peer, to).first)
            send_rpc_error(peer.shared_from_this(), envelope->request_id, envelope->request_type, "'" + context.name() + "' 이 이 두 App 사이를 중계하지 않는다 (relay)");
          return;
        }
        ++envelope->hops;
        const std::uint32_t id = next_rpc_id.fetch_add(1);
        {
          std::lock_guard<std::mutex> lock(rpc_mutex);
          rpc_relayed[id] = RelayedRpc{peer.shared_from_this(), route, envelope->request_id, relay_deadline()};
        }
        envelope->request_id = id;
        route->send(std::make_shared<const Frame>(Frame{kFrameRpcRequest, frame.topic, Kind::Rpc, encode_rpc_envelope(*envelope)}));
        return;
      }
      if (envelope->packed && !unpack_body(envelope->payload, options.max_message_size)) {
        send_rpc_error(peer.shared_from_this(), envelope->request_id, envelope->request_type, std::string("요청의 ") + kBrokenRpc);
        return;
      }
      RpcTask task;
      task.seal = seal_of(*envelope);
      if (options.security_on()) {
        const Trust trust = sessions.check(envelope->caller, "call " + frame.topic, request_digest(frame.topic, *envelope), task.seal);
        if (trust != Trust::Mine) {
          complain("call " + hex_id(envelope->caller), "'" + tag(envelope->caller) + "' 의 '" + frame.topic + "' 호출을 거절했다: network.clients 의 App 으로 확인되지 않았다");
          send_rpc_error(peer.shared_from_this(), envelope->request_id, envelope->request_type,
                         "'" + options.name + "' 은 목록 (network.clients) 의 App 만 받는다 — (" + kGiveKey + ")");
          return;
        }
      }
      task.peer = peer.shared_from_this();
      task.request_id = envelope->request_id;
      if (!envelope->to.empty()) {
        try {
          context.services().check_node(frame.topic, detail::read_wire(envelope->to));
        } catch (const std::exception& error) {
          send_rpc_error(task.peer, task.request_id, envelope->request_type, error.what(), envelope->caller, task.seal);
          return;
        }
      }
      task.service = frame.topic;
      task.request_type = envelope->request_type;
      task.payload = std::move(envelope->payload);
      task.caller = envelope->caller;
      if (!envelope->caller_node.empty()) task.caller_node = detail::node_name(envelope->caller_node.substr(0, kMaxNodeText), {}, envelope->caller_node_id, 4 * kMaxKnownNodes);
      RpcLane* lane = lane_for(task.service);
      if (lane == nullptr) return;
      {
        std::lock_guard<std::mutex> lock(lane->mutex);
        if (lane->queue.size() >= 256) {
          lane->queue.pop_front();  // RPC 폭주 시 오래된 요청을 버린다
        }
        lane->queue.push_back(std::move(task));
      }
      lane->cv.notify_one();
      return;
    }
    if (frame.type == kFrameActionEvent) {
      if (frame.payload.size() < kQosHeaderSize) return;
      const auto [origin, seq] = read_origin(frame);
      const auto shared = take(peer, frame, QOS_KEEP_ALL);
      if (!shared || !locally_subscribed(shared->topic)) return;
      const auto event = decode_action_event(shared->topic, shared->payload.data() + kQosHeaderSize, shared->payload.size() - kQosHeaderSize);
      if (!event) {
        return;
      }
      ReceiveGuard guard(&peer, shared->topic, origin, seq, node_from(origin, read_node(*shared)));
      context.topics().publish<ActionEvent>(shared->topic, *event, QOS_KEEP_ALL);
      return;
    }
    if (frame.type == kPeerControl) {
      if (frame.topic == "__discover") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        {
          std::lock_guard<std::mutex> lock(peer.subscription_mutex);
          peer.discovered = true;
        }
        std::string fresh;  // 처음 듣는 토픽만 다른 peer 들에게 잇는다 (고리에서도 끝난다) — 붙은 뒤에 생긴 토픽도 중계 너머에서 보이게
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          if (tab == 0 || tab == std::string::npos) continue;
          std::lock_guard<std::mutex> lock(latched_mutex);
          if (remote_topics.size() >= kMaxKnownTopics && remote_topics.count(line.substr(0, tab)) == 0) continue;
          if (remote_topics.insert_or_assign(line.substr(0, tab), line.substr(tab + 1)).second) fresh += line + "\n";
        }
        if (!fresh.empty()) send_to_others("__discover", fresh, &peer);
      } else if (frame.topic == "__ping") {
        on_ping(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__pong") {
        on_pong(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__clocks") {
        on_clocks(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__apps") {
        // 새로 안 이름만 기억하고 다른 peer 들에게 잇는다 (이미 아는 것은 멈춘다 — 고리에서도 끝난다)
        std::string fresh;
        std::size_t known = detail::known_apps().size();
        for (const auto& line : split_lines(std::string(frame.payload.begin(), frame.payload.end()))) {
          const std::size_t tab = line.find('\t');
          if (tab == std::string::npos || known >= kMaxKnownApps) continue;
          const std::uint64_t id = std::strtoull(line.c_str(), nullptr, 16);
          const std::string name = line.substr(tab + 1);
          if (!detail::remember_app(id, name)) continue;  // 키로 확인한 이름은 소문으로 바뀌지 않는다
          ++known;
          fresh += line + "\n";
        }
        if (!fresh.empty()) {
          share_apps(fresh, &peer);
          relay_filter_changed();
          open_sessions();  // 이름을 알게 됐다 (apps 는 이름으로 고른다)
        }
      } else if (frame.topic == "__nodes") {
        on_nodes(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__links") {
        on_links(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__fallback") {
        on_fallback(peer, std::string(frame.payload.begin(), frame.payload.end()));
      } else if (frame.topic == "__discover_request") {
        send_discover(peer);  // 상대가 최신 토픽 목록을 달라고 했다
      } else if (frame.topic == "__services") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        std::map<std::pair<std::string, std::uint64_t>, int> services;
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          const std::size_t tab2 = tab == std::string::npos ? tab : line.find('\t', tab + 1);
          if (line.empty() || tab2 == std::string::npos) continue;
          const std::uint64_t app = std::strtoull(line.c_str() + tab2 + 1, nullptr, 16);
          if (const auto hops = read_hops(std::string_view(line).substr(tab + 1, tab2 - tab - 1), app == peer.remote_id)) services[{line.substr(0, tab), app}] = *hops;
        }
        {
          std::lock_guard<std::mutex> lock(peer.services_mutex);
          const bool same = services == peer.services;
          peer.services = std::move(services);
          peer.services_told = true;
          if (same) return;
        }
        advertise_services();  // 이 peer 로 닿는 서비스가 바뀌었다: 다른 peer 들에게 이어 알린다
        relay_filter_changed();
      } else if (frame.topic == "__subscribe") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        std::set<std::string> requested;
        Ads apps;
        std::map<std::string, AppFilter> built;
        {
          std::lock_guard<std::mutex> lock(peer.subscription_mutex);
          for (const auto& [key, ad] : peer.subscription_apps)
            if (ad.readable) built.emplace(ad.text, ad.from);
        }
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          const std::size_t tab2 = tab == std::string::npos ? tab : line.find('\t', tab + 1);
          if (tab == 0 || tab2 == std::string::npos) continue;
          const std::uint64_t app = std::strtoull(line.c_str() + tab2 + 1, nullptr, 16);
          if (app == origin_id) continue;  // 고리를 돌아온 내 구독
          const auto hops = read_hops(std::string_view(line).substr(tab + 1, tab2 - tab - 1), app == peer.remote_id);
          if (!hops) continue;
          const std::string topic = line.substr(0, tab);
          const std::size_t tab3 = line.find('\t', tab2 + 1);
          requested.insert(topic);
          apps[{topic, app}] = read_wanted(app, *hops, tab3 == std::string::npos ? std::string() : line.substr(tab3 + 1), built);
        }
        std::vector<std::shared_ptr<Peer>> others;
        {
          std::lock_guard<std::mutex> lock(peers_mutex);
          std::copy_if(peers.begin(), peers.end(), std::back_inserter(others), [&](const auto& other) { return other && other.get() != &peer && other->usable(); });
        }
        Replay kept;  // 새 구독자에게 줄 latched
        Ads before;
        {
          std::lock_guard<std::mutex> latched_lock(latched_mutex);  // 구독을 적는 것과 남긴 값을 고르는 것을 함께 (on_publish 와 짝)
          std::map<std::string, std::set<std::uint64_t>> added;
          {
            std::lock_guard<std::mutex> lock(peer.subscription_mutex);
            for (const auto& [key, ad] : apps)
              if (const auto known = peer.subscription_apps.find(key); ad.from.matches(origin_id) && (known == peer.subscription_apps.end() || !known->second.from.matches(origin_id))) added[key.first].insert(key.second);
            peer.subscriptions = std::move(requested);
            before = std::exchange(peer.subscription_apps, apps);
          }
          for (const auto& other : others) {  // 다른 길로 벌써 준 App 은 뺀다
            std::lock_guard<std::mutex> lock(other->subscription_mutex);
            for (auto& [topic, who] : added) std::erase_if(who, [&, &name = topic](std::uint64_t app) {
              const auto known = other->subscription_apps.find({name, app});
              return known != other->subscription_apps.end() && known->second.from.matches(origin_id);
            });
          }
          if (!locked()) kept = kept_for(added);  // 켰으면 확인된 구독 목록 (on_session) 으로 준다
        }
        if (peer_debug()) {
          system_log(LogLevel::Debug, "srf.net", "got __subscribe: %s", text.c_str());
        }
        replay(kept);
        replay_around(before, apps);
        open_sessions();  // 새로 닿은 App
        propagate_subscriptions();  // 이 peer 의 구독을 다른 peer 들에게 이어 알린다 (바뀐 쪽에만 나간다)
      }
      return;
    }
    if ((frame.type != kPeerTopic && frame.type != kPeerTopicPacked) || frame.payload.size() < kQosHeaderSize) {
      return;
    }
    // 받은 그대로 원하는 다른 peer 들에게 (payload 를 옮겨 복사 · 다시 인코드 없음), 이 프로세스에 구독자가 있을 때만 디코드.
    //   latched 는 늘 디코드 (로컬 토픽에 남겨 나중에 생기는 구독자가 받게 — 드물고 작다)
    QoS qos = read_qos(frame);
    const auto [origin, seq] = read_origin(frame);
    const auto shared = take(peer, frame, qos);
    if (shared) qos = read_qos(*shared);
    if (!shared) return;
    std::string topic = bare_topic(shared->topic);
    if (!qos.latched() && !locally_subscribed(topic)) return;
    AppFilter to;  // 보낸 쪽이 고른 노드
    if (topic.size() < shared->topic.size()) {
      try {
        to = chosen_nodes(shared->topic.substr(topic.size() + 1));
      } catch (const std::exception& error) {
        return complain("selector " + hex_id(origin), "'" + tag(origin) + "' 의 '" + topic + "' 을 버렸다: " + error.what());
      }
    }
    const TopicType* codec = find_topic_type(shared->kind);
    if (codec == nullptr) {
      return;
    }
    const auto message =
        codec->decode(shared->payload.data() + kQosHeaderSize, shared->payload.size() - kQosHeaderSize);
    if (!message) {
      return;
    }
    if (const auto remapped = options.receive_remap.find(topic);
        remapped != options.receive_remap.end()) {
      topic = remapped->second;
    }
    ReceiveGuard guard(&peer, topic, origin, seq, node_from(origin, read_node(*shared)), std::move(to));
    auto& received = detail::receiving_message();
    const auto previous = received;  // 콜백이 같은 스레드에서 (inline) 부르는 동안 겹칠 수 있다
    received = age_of(*shared, qos.lifespan);
    received.message = message.get();
    try {
      codec->publish(context.topics(), topic, message, qos);
    } catch (const std::exception&) {  // 같은 이름을 다른 타입으로 쓰는 프로세스 · 종료 중: 그 메시지만 버린다 (읽기 스레드가 죽으면 프로세스가 죽는다)
    }
    received = previous;
  }
};

void Peer::start() {
  // 두 스레드가 실제로 시작되기 전에 카운트한다. shutdown이 먼저 0을 보고
  // Impl을 지우는 경쟁을 막는다.
  owner.thread_started();
  owner.thread_started();
  // 잠근 채로 두 핸들을 대입한다: 읽기 스레드가 바로 끝나(예: 인증 거절) reaper가 join하러 와도
  // 대입이 끝날 때까지 기다린다.
  std::lock_guard<std::mutex> lock(threads_mutex);
  reader = std::thread([self = shared_from_this()] {
    self->read_loop();
    self->owner.thread_finished();
  });
  writer = std::thread([self = shared_from_this()] {
    self->write_loop();
    self->owner.thread_finished();
  });
}

void Peer::join_threads() {
  std::thread read_thread;
  std::thread write_thread;
  {
    std::lock_guard<std::mutex> lock(threads_mutex);
    read_thread = std::move(reader);
    write_thread = std::move(writer);
  }
  if (read_thread.joinable()) {
    read_thread.join();
  }
  if (write_thread.joinable()) {
    write_thread.join();
  }
}

void Peer::send(const Frame& frame) {
  send(std::make_shared<const Frame>(frame));
}

void Peer::count_locked(const Frame& frame, bool in_bulk) {
  if (counts(frame)) queued_bytes += frame.payload.size();
  if (frame.type == kPeerControl) ++queued_control, queued_control_bytes += frame.payload.size();
  if (queue_keep(frame) > 0) ++queued_per_topic[keep_key(frame)];
  if (in_bulk) ++bulk_per_topic[queue_topic(frame.topic)];
}

bool Peer::bulky_locked(const Frame& frame) const {
  const std::size_t threshold = owner.options.fragment_threshold > 0 ? std::min(owner.options.fragment_threshold, kAlwaysFragment) : kAlwaysFragment;
  if (introduces(frame)) return false;  // 커도 앞 줄로: 뒤따르는 작은 토픽이 앞지르지 않게. 세션은 큰 답과 토픽 (빈 글) 이 같아 그 뒤에 섰다
  // RPC 는 저마다 번호가 있어 차례가 없다: 큰 답 하나가 작은 답들을 세우지 않게 작은 것은 늘 앞 줄로
  return frame.payload.size() > threshold || (!is_rpc(frame) && bulk_per_topic.contains(queue_topic(frame.topic)));
}

// 큰 것이 첫 조각을 내면 같은 토픽의 작은 것보다 앞서거나, 조각 사이에 그것이 닿아 받는 쪽이 모으던 것을 버린다 (on_frame). 이름표 · 세션도 먼저 가야 한다
//   줄에 설 때 한 번 본다: 같은 토픽의 새것은 큰 줄에 서고 (bulky_locked), 나중에 온 이름표 · 세션까지 기다리면 끝이 없다 (보안을 켜면 구독 목록이 2 초마다 세션으로 나간다)
std::uint64_t Peer::after_locked(const Frame& large) const {
  const auto topic = queue_topic(large.topic);
  const auto last = std::find_if(queue.rbegin(), queue.rend(), [&](const auto& queued) { return introduces(*queued) || (!is_rpc(large) && !is_rpc(*queued) && queue_topic(queued->topic) == topic); });
  return last == queue.rend() ? 0 : last->number;
}

void Peer::push_locked(std::shared_ptr<const Frame> frame) {
  const bool in_bulk = bulky_locked(*frame);
  count_locked(*frame, in_bulk);
  const auto number = in_bulk ? after_locked(*frame) : ++last_number;
  (in_bulk ? bulk : queue).push_back({std::move(frame), number});
}

void Peer::finished_locked(const Frame& frame) {
  if (counts(frame)) queued_bytes -= frame.payload.size();
  if (frame.type == kPeerControl) --queued_control, queued_control_bytes -= frame.payload.size();
  if (queue_keep(frame) > 0) {
    if (auto count = queued_per_topic.find(keep_key(frame)); count != queued_per_topic.end() && --count->second == 0) {
      queued_per_topic.erase(count);
    }
  }
}

void Peer::uncount_locked(const Frame& frame, bool in_bulk) {
  finished_locked(frame);
  if (!in_bulk) return;
  if (auto count = bulk_per_topic.find(queue_topic(frame.topic)); count != bulk_per_topic.end() && --count->second == 0) bulk_per_topic.erase(count);
}

void Peer::erase_locked(Lane& from, Lane::iterator it) {
  uncount_locked(**it, &from == &bulk);
  from.erase(it);
}

// KEEP_LAST 의 가장 옛것 (oldest) 이 빠지고, 줄에서의 그 자리는 다음 것이 잇는다. 새것이 늘 맨 뒤로만 가면, 줄이 빠지는 것보다 자주 내는 토픽은 제 차례가 오기 전에 매번 다시 맨 뒤라 영영 가지 못한다.
//   잇는 자리는 토픽마다 하나 (맨 앞의 것) 뿐이다: 기다리는 것이 다 제자리를 지키면 그 뒤에 선 서비스 (E-STOP …) 가 depth 배만큼 더 기다린다
bool Peer::replace_locked(Lane& lane, Lane::iterator oldest, const std::shared_ptr<const Frame>& frame) {
  const bool state = must_arrive(*frame) && &lane == &queue;
  const auto origin = read_origin(*frame).first;
  const auto same_node = [&](const auto& queued) { return must_arrive(*queued) && read_origin(*queued).first == origin && read_node(*queued) == read_node(*frame); };
  // 앞의 자리로 갈 것: 토픽의 다음 것. 다른 노드가 낸 것이라도 그것이 먼저다. 없으면 frame
  const auto next = state ? lane.end() : std::find_if(oldest + 1, lane.end(), [&](const auto& queued) { return same_channel(*queued, *frame); });
  const bool alike = introduced_alike(**oldest, next == lane.end() ? *frame : **next);
  bool stays = (state || !alike) && std::any_of(oldest, lane.end(), [](const auto& queued) { return introduces(*queued); });  // 이름표 · 세션보다 앞에 서면 받는 쪽이 읽지 못한다
  if (state) {  // 당기는 것마다, 다른 노드가 낸 같은 토픽을 앞지르나
    const Frame* moving = frame.get();
    for (auto it = lane.end() - 1; !stays && it != oldest; --it) {
      if (same_node(*it)) moving = it->frame.get();
      else stays = same_channel(**it, *moving);
    }
  }
  if (stays) {
    erase_locked(lane, oldest);
    return false;
  }
  uncount_locked(**oldest, &lane == &bulk);
  if (state) {
    // 한 노드의 작은 latched 들은 낸 차례를 지킨다 (E-STOP 의 세기는 누른 이름보다 먼저다): 뒤의 것들이 한 자리씩 당기고 새것이 그 마지막 자리에
    for (auto it = std::find_if(oldest + 1, lane.end(), same_node); it != lane.end(); it = std::find_if(it + 1, lane.end(), same_node)) oldest->frame = std::move(it->frame), oldest = it;
  } else if (next != lane.end()) {
    // 큰 줄의 자리는 처음 적은 번호를 지킨다: 갈릴 때마다 새로 적으면, 자주 내는 큰 토픽은 그 사이 줄 선 세션을 끝없이 기다린다. 노드나 세션이 다를 때만 제 것을 기다린다
    if (&lane == &bulk && !alike) oldest->number = next->number;
    oldest->frame = std::move(next->frame);
    lane.erase(next);
    return false;
  }
  if (bulky_locked(*frame) != (&lane == &bulk)) {
    lane.erase(oldest);
    return false;
  }
  if (&lane == &bulk && !alike) oldest->number = after_locked(*frame);
  oldest->frame = frame;
  return true;
}

void Peer::send(std::shared_ptr<const Frame> frame, WhenFull when_full) {
  if (!frame || !alive.load()) {
    return;
  }
  if (!remote_packs.load()) {
    if (is_rpc(*frame) && rpc_packed(*frame)) {
      auto envelope = decode_rpc_envelope(frame->payload);
      if (!envelope || !unpack_body(envelope->payload, owner.options.max_message_size)) return owner.complain("packed rpc " + endpoint, std::string("서비스의 요청이나 답을 ") + endpoint + " 에 넘기지 못했다: " + kBrokenRpc);
      envelope->packed = false;
      frame = std::make_shared<const Frame>(Frame{frame->type, frame->topic, frame->kind, encode_rpc_envelope(*envelope)});
    }
    if (frame->type == kPeerTopicPacked) {  // 눌린 채 중계하던 것을 압축을 끈 쪽에
      auto plain = unpack_frame(*frame, owner.options.max_message_size);
      if (!plain) return owner.complain("packed " + owner.hex_id(read_origin(*frame).first), "'" + bare_topic(frame->topic) + "' 을 " + endpoint + " 에 넘기지 못했다: 압축을 풀 수 없다 (깨졌다)");
      frame = std::make_shared<const Frame>(std::move(*plain));
    }
  } else if (owner.options.compression_level > 0) {
    frame = owner.packed(frame);
  }
  // 못 보낸 것은 세고 까닭을 남긴다 — 로그는 잠금을 놓은 뒤에 (로그가 토픽으로 나가며 이 큐로 되돌아온다)
  struct Lost {
    Peer& peer;
    std::string topic, why;
    ~Lost() {
      if (!why.empty()) peer.owner.complain("lost " + peer.endpoint + topic, "'" + bare_topic(topic) + "' 을 " + peer.endpoint + " 에 보내지 못하고 버렸다: " + why);
    }
  } say{*this, {}, {}};
  const auto lose_locked = [&](const Frame& gone, const char* why) {
    ++dropped, ++lost, events_lost += tells_calls(gone) ? 1 : 0;
    say.topic = gone.topic, say.why = why;
  };
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    if (!alive.load() || muted) {
      return;
    }
    if (frame->payload.size() > owner.options.max_message_size) {  // 중계 · RPC (이 App 의 토픽은 발행할 때 보았다)
      lose_locked(*frame, "max_message_size 를 넘는다");
      return;
    }
    if (must_arrive(*frame) && (sending == frame || std::any_of(bulk.begin(), bulk.end(), [&](const auto& queued) { return queued.frame == frame; }))) return;  // 구독과 발행이 겹쳐 같은 것이 두 길로 왔다
    const std::size_t keep = queue_keep(*frame);
    // 남긴 것을 다시 주는 사이 새것이 먼저 줄을 섰다: 옛것이 새것을 밀어내지 않고 둘 다 간다 (2 × depth 개까지). 옛것은 받는 App 이 버린다 (first_latched) —
    //   여기서 버리면, 남의 이름으로 큰 순번을 지어 보낸 것이 진짜를 막는다 (중계는 도장을 확인하지 못한다)
    const auto passed = [&](const Frame& waiting) { return must_arrive(*frame) && newer(read_origin(waiting).second, read_origin(*frame).second); };
    // 보내고 있던 옛 지도: 새 것이 왔으면 나머지를 보내지 않는다 (받는 쪽은 새 것이 오면 모으던 것을 버린다)
    if (sending != nullptr && must_arrive(*frame) && queue_keep(*sending) > 0 && keep_key(*sending) == keep_key(*frame) && !passed(*sending) &&
        queued_per_topic[keep_key(*frame)] >= keep && replaced.insert(keep_key(*frame)).second) {
      finished_locked(*sending);
      if (auto count = bulk_per_topic.find(queue_topic(sending->topic)); count != bulk_per_topic.end() && --count->second == 0) bulk_per_topic.erase(count);
      sending.reset();
      ++dropped;
    }
    // KEEP_LAST: 아직 안 나간 같은 토픽 프레임이 발행자 depth만큼 있으면 가장 오래된 것을 버린다.
    bool placed = false;
    auto* lane = &queue;  // 한 토픽이 두 줄에 있으면 (다른 노드가 큰 것을 냈다) 앞 줄의 것이 더 오래됐다
    if (keep > 0) {
      const auto key = keep_key(*frame);
      const auto count = queued_per_topic.find(key);
      if (count != queued_per_topic.end() && count->second >= keep) {
        const auto same = [&](const auto& queued) {
          return queue_keep(*queued) > 0 && keep_key(*queued) == key;
        };
        auto oldest = std::find_if(queue.begin(), queue.end(), same);
        if (oldest == queue.end()) lane = &bulk, oldest = std::find_if(bulk.begin(), bulk.end(), same);
        if (oldest != lane->end() && (!passed(**oldest) || count->second >= 2 * keep)) {
          placed = replace_locked(*lane, oldest, frame);
          ++dropped;
        }
      }
    }
    // 제어 프레임 (구독 · 서비스 · 이름 광고) 은 버리지 않는다: 바뀔 때만 한 번 가므로 하나를 잃으면 상대는 끝내 모른다.
    //   끝없이 밀리면 끊는다: 읽지 않고 묻기만 하는 상대 (__ping → __pong) 가 메모리를 채우지 못하게. 다시 붙으면 광고를 새로 준다
    if (frame->type == kPeerControl && (queued_control >= kMaxQueue || queued_control_bytes >= kMaxControlBytes)) {
      lock.unlock();
      close();
      system_log(LogLevel::Warn, "srf.net", "%s 가 읽지 않아 연결을 끊는다: 알릴 것 (구독 · 서비스 · 이름) 이 너무 많이 밀렸다", endpoint.c_str());
      return;
    }
    // WhenFull::queue 는 한도의 두 배까지 선다: 읽지 않는 상대가 메모리를 채우지 못하게
    const std::size_t times = when_full == WhenFull::queue ? 2 : 1;
    if ((placed ? queued_bytes >= times * kMaxQueueBytes : full_locked(times)) && !must_arrive(*frame) && frame->type != kPeerControl) {
      // 버릴 수 있는 프레임(KEEP_LAST 토픽, latched 는 빼고)을 오래된 것부터 버린다.
      const auto droppable = [&](const auto& queued) { return queued.frame != frame && queue_keep(*queued) > 0 && !must_arrive(*queued); };
      auto victim = std::find_if(bulk.begin(), bulk.end(), droppable);  // 큰 것부터 버린다
      auto* from = &bulk;
      if (victim == bulk.end()) {
        victim = std::find_if(queue.begin(), queue.end(), droppable);
        from = &queue;
      }
      if (victim != from->end()) {
        lose_locked(**victim, "상대가 느려 보내기 큐가 가득하다");
        erase_locked(*from, victim);
      } else if (placed) {  // 옛것의 자리에 섰다: 줄이 길어지지 않는다
      } else if (keep > 0 || when_full != WhenFull::wait) {
        lose_locked(*frame, "상대가 느려 보내기 큐가 가득하다");  // 큐가 버릴 수 없는 프레임으로만 찼다: 새 KEEP_LAST 프레임 · 기다리지 않는 (중계) 프레임을 버린다
        return;
      } else if (!space_cv.wait_for(lock, kBackpressureTimeout, [&] { return !alive.load() || muted || !full_locked(); })) {
        // ROS의 reliable KEEP_ALL처럼 발행자를 기다리게 했지만 상대가 너무 느리다.
        lose_locked(*frame, "상대가 느려 보내기 큐가 가득하다 (자리를 기다렸다)");
        return;
      }
      if (!alive.load() || muted) {
        return;
      }
    }
    tx_bytes.fetch_add(frame->payload.size() + frame->topic.size(), std::memory_order_relaxed);
    const auto now = std::chrono::steady_clock::now();
    if (placed) {
      count_locked(*frame, lane == &bulk);
    } else if (!has_work_locked() && !writing && frame->payload.size() <= kDirectWriteMax &&
        now - last_direct_write >= kDirectWriteGap) {
      writing = true;
      last_direct_write = now;
      CipherState* const cipher = sealing ? &*seal : nullptr;
      lock.unlock();
      std::vector<std::uint8_t> rest;
      const TryWrite result = try_write_frame(fd, frame, rest, cipher);
      lock.lock();
      writing = false;
      if (result == TryWrite::Error) {
        lock.unlock();
        stop_sending();  // 상대가 나갔다: 마지막에 보낸 것이 아직 안 읽힌 채 와 있을 수 있다
        return;
      }
      if (result == TryWrite::Partial) {
        pending = std::move(rest);
      }
      if (!has_work_locked()) {
        return;
      }
    } else {
      push_locked(std::move(frame));
    }
  }
  queue_cv.notify_one();
}

void Peer::close() {
  if (!alive.exchange(false)) {
    return;
  }
  ::shutdown(fd, SHUT_RDWR);  // 읽기·쓰기를 깨운다. fd는 ~Peer에서 닫는다.
  // 쓰기 스레드가 alive 를 보고 잠들기 직전이면 신호를 놓쳐 영영 잔다 (정리가 그 스레드를 기다리다 App 이 안 꺼졌다): 잠들 때까지 기다렸다 깨운다
  { std::lock_guard<std::mutex> lock(queue_mutex); }
  queue_cv.notify_all();
  space_cv.notify_all();
}

void Peer::stop_sending() {
  {
    std::lock_guard<std::mutex> lock(queue_mutex);
    muted = true;
  }
  space_cv.notify_all();  // 자리가 날 일이 없다. 기다리는 것이 읽기 스레드의 콜백이면 close() 도 그 뒤에야 온다
  ::shutdown(fd, SHUT_WR);
  // 광고를 고쳐 보내는 것은 정리 스레드가 한다: 여기는 광고를 보내던 중 (advertise_mutex) 일 수 있다
  {
    std::lock_guard<std::mutex> lock(owner.retired_mutex);
    owner.way_cut = true;
  }
  owner.retired_cv.notify_all();
}

void Peer::read_loop() {
  FrameReader reader(fd);
  Frame frame;
  while (alive.load()) {
    if (!reader.read(frame, ready.load() ? kMaxFrame : kMaxHandshakeFrame)) {
      break;
    }
    rx_bytes.fetch_add(frame.payload.size() + frame.topic.size(), std::memory_order_relaxed);
    heard_ns = PeerNetwork::Impl::steady_ns();
    owner.on_frame(*this, frame);
    if (std::exchange(opening, false) && !reader.decrypt_with(*open)) {
      owner.reject(*this, "인증이 끝나기 전에 다른 글을 보냈다");
      break;
    }
  }
  if (reader.broken()) system_log(LogLevel::Error, "srf.net", "%s 와의 암호 연결이 깨져 끊는다: 글이 풀리지 않는다 (길에서 바뀌었거나 빠졌다)", endpoint.c_str());
  if (!inbound && alive.load() && hello_ok && !ready.load() && keyed) {  // 이쪽의 1 을 본 뒤 끊었다
    why = kRefused;
    system_log(LogLevel::Error, "srf.net", "%s 가 이 App 을 받지 않고 끊었다 — 그 App 의 network.clients 에 '%s' 과 이 App 의 공개키 (%s) 가 있는지 본다 (까닭은 그 App 의 로그에)", endpoint.c_str(), owner.options.name.c_str(), public_key_text(owner.keys.open).c_str());
  }
  close();
  owner.retire(shared_from_this());
}

bool Peer::late_locked(const Frame& frame) {
  if (queue_keep(frame) == 0 || !owner.expired(frame)) return false;
  ++dropped;
  return true;
}

void Peer::write_loop() {
  std::size_t small_sent = 0, small_bytes = 0;  // 지난 조각 뒤로 나간 작은 프레임
  std::vector<std::shared_ptr<const Frame>> batch;
  std::vector<std::uint8_t> rest;
  batch.reserve(kWriteBatch);
  while (alive.load()) {
    batch.clear();
    std::shared_ptr<const Frame> fragment_of;
    std::size_t fragment_offset = 0;
    std::size_t fragment_size = 0;
    std::uint32_t fragment_id = 0;
    CipherState* cipher = nullptr;
    std::vector<std::shared_ptr<const Frame>> moving;  // 가고 있거나 그 뒤에서 기다리는 큰 RPC: 기다리는 쪽에 알린다
    {
      std::unique_lock<std::mutex> lock(queue_mutex);
      queue_cv.wait(lock, [this] { return !alive.load() || (has_work_locked() && !writing); });
      if (!alive.load()) {
        return;
      }
      // 커널에 자리가 난 뒤에 고른다: 먼저 골라 쥐고 기다리면 그 사이 늦어지고, 더 새것이 와도 바꾸지 못한다. 끊기면 (shutdown) poll 이 깬다
      lock.unlock();
      pollfd room{fd, POLLOUT, 0};
      if (::poll(&room, 1, 1000) == 0) continue;
      lock.lock();
      if (writing || !has_work_locked()) continue;
      rest = std::move(pending);
      pending.clear();
      for (std::size_t bytes = 0; !queue.empty() && batch.size() < kWriteBatch && bytes < kWriteTurn;) {
        const auto frame = std::move(queue.front().frame);
        queue.pop_front();
        finished_locked(*frame);
        if (late_locked(*frame)) continue;
        bytes += frame->payload.size();
        batch.push_back(frame);
      }
      small_sent += batch.size();
      for (const auto& frame : batch) small_bytes += frame->payload.size();
      while (sending == nullptr && !bulk.empty()) {
        if (late_locked(*bulk.front())) {
          erase_locked(bulk, bulk.begin());
          continue;
        }
        if (!queue.empty() && queue.front().number <= bulk.front().number) break;
        sending = std::move(bulk.front().frame);
        bulk.pop_front();
        sending_offset = 0;
        sending_id = next_fragment_id++;
      }
      if (const auto now = std::chrono::steady_clock::now(); (sending != nullptr || !bulk.empty()) && now - told_progress > kProgressEvery) {
        told_progress = now;
        if (sending != nullptr && is_rpc(*sending)) moving.push_back(sending);
        for (const auto& waiting : bulk) if (is_rpc(*waiting)) moving.push_back(waiting.frame);
      }
      // 큰 프레임은 작은 줄이 빌 때, 아니면 작은 것이 정한 만큼 나갈 때마다 조각 하나.
      if (sending != nullptr && (queue.empty() || small_sent >= kSmallPerFragment || small_bytes >= kSmallBytesPerFragment)) {
        small_sent = small_bytes = 0;
        fragment_of = sending;
        fragment_offset = sending_offset;
        fragment_size = std::min(kFragmentSize, sending->payload.size() - sending_offset);
        fragment_id = sending_id;
        sending_offset += fragment_size;
        if (sending_offset >= sending->payload.size()) {
          finished_locked(*sending);
          if (!replaced.empty() && queue_keep(*sending) > 0) replaced.erase(keep_key(*sending));
          if (auto count = bulk_per_topic.find(queue_topic(sending->topic)); count != bulk_per_topic.end() && --count->second == 0) {
            bulk_per_topic.erase(count);
          }
          sending.reset();
        }
      }
      writing = true;
      cipher = sealing ? &*seal : nullptr;
    }
    space_cv.notify_all();
    const bool ok = write_bytes(fd, rest) && (batch.empty() || write_frames(fd, batch, cipher)) &&
                    (fragment_of == nullptr ||
                     write_fragment(fd, kPeerFragment, *fragment_of, fragment_id, fragment_offset, fragment_size, cipher));
    {
      std::lock_guard<std::mutex> lock(queue_mutex);
      writing = false;
    }
    if (!ok) {
      stop_sending();
      return;
    }
    for (const auto& rpc : moving) {
      if (rpc->type == kFrameRpcRequest) owner.rpc_moving(*this, rpc_id(*rpc));
      else send(rpc_progress(rpc_id(*rpc)), WhenFull::drop);
    }
  }
}

std::vector<DiscoveredPeer> discover(double seconds, std::uint16_t port) {
  std::vector<DiscoveredPeer> found;
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    return found;
  }
  int enabled = 1;
  (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
#ifdef SO_REUSEPORT
  (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &enabled, sizeof(enabled));
#endif
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    ::close(fd);
    return found;
  }
#ifdef __APPLE__
  const ip_mreq group{{htonl(kThisPc)}, {htonl(INADDR_LOOPBACK)}};
  (void)::setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &group, sizeof(group));
#endif
  timeval timeout{0, 100000};
  (void)::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  char buffer[512];
  while (std::chrono::steady_clock::now() < deadline) {
    sockaddr_in from{};
    socklen_t length = sizeof(from);
    const ssize_t size = ::recvfrom(fd, buffer, sizeof(buffer), 0, reinterpret_cast<sockaddr*>(&from), &length);
    if (size <= 0) {
      continue;
    }
    const std::string text(buffer, static_cast<std::size_t>(size));
    if (text.rfind("srf-beacon\n", 0) != 0) {
      continue;
    }
    DiscoveredPeer peer;
    peer.host = host_text(from.sin_addr);
    for (const auto& line : split_lines(text)) {
      const auto eq = line.find('=');
      if (eq == std::string::npos) {
        continue;
      }
      const std::string key = line.substr(0, eq);
      const std::string value = line.substr(eq + 1);
      if (key == "name") peer.name = value;
      if (key == "port") peer.port = static_cast<std::uint16_t>(std::atoi(value.c_str()));
      if (key == "version") peer.version = std::atoi(value.c_str());
      if (key == "auth") peer.auth = value == "1";
      if (key == "id") peer.id = std::strtoull(value.c_str(), nullptr, 16);
    }
    // 같은 앱을 브로드캐스트와 loopback으로 두 번 받는다: id 로 (v11 앞의 App 은 id 를 안 알린다 — 이름 · 포트로) 합치고, loopback보다 실제 주소를 남긴다.
    auto same = std::find_if(found.begin(), found.end(),
                             [&](const DiscoveredPeer& p) { return p.id == peer.id && (peer.id != 0 || (p.name == peer.name && p.port == peer.port)); });
    if (same == found.end()) {
      found.push_back(peer);
    } else if (same->host == "127.0.0.1" && peer.host != "127.0.0.1") {
      same->host = peer.host;
    }
  }
  ::close(fd);
  return found;
}

PeerNetwork::PeerNetwork(Context& context, PeerNetworkOptions options)
    : impl_(std::make_unique<Impl>(context, std::move(options))) {
  impl_->start();
}

PeerNetwork::~PeerNetwork() { shutdown(); }

void PeerNetwork::start() { impl_->start(); }

void PeerNetwork::shutdown() {
  if (impl_) {
    impl_->shutdown();
  }
}

bool PeerNetwork::running() const { return impl_ && impl_->running(); }

std::map<std::string, std::string> PeerNetwork::remote_topics() const {
  return impl_ ? impl_->remote_topic_types() : std::map<std::string, std::string>{};
}

void PeerNetwork::request_remote_topics() {
  if (impl_) {
    impl_->request_remote_topics();
  }
}

std::vector<std::string> PeerNetwork::remote_services() const {
  return impl_ ? impl_->remote_services() : std::vector<std::string>{};
}

std::uint16_t PeerNetwork::port() const { return impl_ ? impl_->bound_port.load() : 0; }

void PeerNetwork::listen(const std::string& host, std::uint16_t port) { impl_->listen(host, port); }

std::string PeerNetwork::public_key() const { return security() && !impl_->options.secret_key.empty() ? public_key_of(impl_->options.secret_key) : std::string(); }

std::vector<std::string> PeerNetwork::peer_endpoints() const {
  return impl_ ? impl_->peer_endpoints() : std::vector<std::string>{};
}

std::vector<PeerInfo> PeerNetwork::peers() const { return impl_ ? impl_->peers_info() : std::vector<PeerInfo>{}; }

std::vector<ClockOffset> PeerNetwork::clocks() const { return impl_ ? impl_->clock_offsets() : std::vector<ClockOffset>{}; }

std::string to_string(const ClockOffset& clock) {
  if (clock.simulated) return "simulated time";
  const auto text = [](double seconds, bool sign) {
    const double size = std::abs(seconds);
    char out[32];
    if (size >= 1.0) std::snprintf(out, sizeof(out), sign ? "%+.2f s" : "%.2f s", seconds);
    else std::snprintf(out, sizeof(out), size >= 0.01 ? (sign ? "%+.0f ms" : "%.0f ms") : (sign ? "%+.1f ms" : "%.1f ms"), seconds * 1e3);
    return std::string(out);
  };
  return text(clock.offset, true) + " (±" + text(std::max(clock.uncertainty, 1e-4), false) + ")";  // 0.0 이라고 적지 않는다
}

std::string server_text(const Json& server) {
  const std::string name = server["name"].as_string(), address = server["address"].as_string(), at = server["at"].as_string();
  std::string out = name == address ? address : name + " " + address;
  if (!at.empty() && at != address) out += " → " + at;
  std::string others;
  for (const auto& other : server["fallback"]["servers"].as_array()) others += (others.empty() ? "" : ", ") + other.as_string();
  return others.empty() ? out : out + " (" + others + ")";
}

std::string relay_filter_text(const Json& relay) {
  std::string out;
  const auto add = [&](const std::string& text) { out += (out.empty() ? "" : ", ") + text; };
  for (const auto& app : relay["filter"]["apps"].as_array()) add(app.as_string());
  if (relay["filter"]["servers"].as_bool()) add("servers");
  for (const auto& server : relay["filter"]["servers"].as_array()) add("server " + server.as_string());
  return out;
}

std::vector<IncomingMessage> PeerNetwork::incoming() const {
  std::vector<IncomingMessage> out;
  if (!impl_) return out;
  std::lock_guard<std::mutex> lock(impl_->peers_mutex);
  for (const auto& peer : impl_->peers) {
    std::lock_guard<std::mutex> incoming_lock(peer->incoming_mutex);
    if (peer->incoming && peer->alive.load()) out.push_back(*peer->incoming);
  }
  return out;
}

void PeerNetwork::add_server(const PeerServer& server) { impl_->add_server(server); }

void PeerNetwork::remove_server(const std::string& server) { impl_->remove_server(server); }

void PeerNetwork::move_server(const PeerServer& server) { impl_->move_server(server); }

void PeerNetwork::connect_server(const std::string& name) { impl_->connect_server(name); }

void PeerNetwork::disconnect_server(const std::string& name) { impl_->disconnect_server(name); }

void PeerNetwork::return_server(const std::string& name) { impl_->return_server(name); }

void PeerNetwork::set_fallback(const std::string& name, const std::optional<PeerFallback>& fallback) { impl_->set_fallback(name, fallback); }

void PeerNetwork::set_relay(const PeerRelay& relay) { impl_->renew_relay(&relay); }

bool PeerNetwork::security() const { return impl_->options.security_on(); }

bool PeerNetwork::receiving() { return t_origin_peer != nullptr; }

std::uint64_t PeerNetwork::duplicates_dropped() const { return impl_ ? impl_->duplicates.load() : 0; }

std::uint64_t PeerNetwork::origin_id() const { return impl_ ? impl_->origin_id : 0; }

}  // namespace srf_engine::net
