#include "srf_engine/util/hash.hpp"
#include "srf_engine/net/net_peer.hpp"

#include "srf_engine/log/log.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <map>
#include <random>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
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
#include "srf_engine/net/rpc_codec.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/util/args.hpp"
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
// v11: 알림 (비콘) 에 App id. 구독 광고에 구독한 App, RPC 봉투에 부른 App, 특정 App 에게 보낸 토픽을 그 App 까지 중계 (relay_filter)
// v12: 토큰을 바로 쓰지 않고 쓰임마다 다른 키로 갈라 쓴다. 붙어 온 쪽이 먼저 토큰을 안다는 것을 보인다
//   · 토큰 있는 App 과 끝에서 끝까지 확인하는 세션 (session.hpp). 받는 App 을 적은 토픽은 "토픽\\0" 뒤에 App 마다 id 와 도장
// v13: 본문 압축이 zlib 에서 앞손질 + zstd 로 (pack.hpp). 중계는 풀지 않고 넘긴다. depth 를 따로 누르지 않는다
// v14: 토픽 머리 끝에 낸 노드의 번호 (u32). 번호의 이름 · 클래스는 __nodes 로 한 번
// v15: SaveMap 의 답에 message (지도는 저장했지만 빠진 것의 까닭)
// v16: RPC 의 "아직 가는 중" 알림 (kRpcProgress), RPC 본문의 압축 (봉투의 packed 칸), 지도 파일 · 재구성 메시를 한 번에 받는 서비스
//   지금 값은 kPeerProtocolVersion (net_peer.hpp)
constexpr int kMaxHops = 8;  // 이보다 먼 구독 · 서비스는 광고하지 않고, RPC 는 이만큼 넘게 중계하지 않는다 (고리에서 사라진 것이 계속 돌지 않게)
constexpr std::size_t kMaxPendingPerHost = 4;  // 한 주소에서 핸드셰이크 중인 연결 상한 (한 곳이 전체 상한을 다 쥐지 않게)
constexpr auto kSeenIdle = std::chrono::seconds(60);
constexpr std::size_t kMaxKnownTopics = 16384;  // 다른 App 들이 알린 토픽 이름 · 중계하며 기억하는 latched 토픽 (연결마다)
constexpr std::size_t kMaxKnownApps = 4096;  // 이름표 상한 (인증된 peer 라도 끝없이 늘리지 못하게)
constexpr const char* kGraphServicePrefix = "srf/apps/";  // + 앱 id (16 진수, 이름은 겹칠 수 있다) — srf app graph 가 부르는 App 몫 (전부)
constexpr const char* kSessionTopic = "srf/session";       // 모든 App 이 구독 광고에 싣는 이름 (내는 토픽은 아니다): 이 App 에게 가는, 중계가 허락하는 길
constexpr const char* kLockedTopic = "srf/session/token";  // 토큰이 있는 App 이 같이 싣는 이름: 토큰을 모르는 App 이 왜 조용한지 알려 주려고 (이것을 믿고 무엇을 허락하지는 않는다)
constexpr const char* kAppsTopic = "srf/apps";           // App 마다 kAppsEvery 마다 내는 자기 소개 (가볍게: 토픽 · 서비스 목록 빼고) — 살아 있는지
constexpr auto kAppsEvery = std::chrono::seconds(2);  // 이만큼 조용한 origin 의 중복 기록은 지운다 (앱을 다시 켜면 새 origin)
// 피어 하나의 보내기 큐 상한. 넘치면 KEEP_LAST 토픽 프레임부터 버리고,
// 버릴 수 없는 프레임(KEEP_ALL 토픽, RPC, 제어)은 자리가 날 때까지 발행자를 잠깐 기다리게 한다.
constexpr std::size_t kMaxQueue = 4096;
constexpr std::size_t kMaxQueueBytes = 64u * 1024u * 1024u;
// 핸드셰이크 전 연결 막기 (토큰 없이 붙어 놓고 아무것도 안 하는 연결이 스레드 · 메모리를 쥐지 않게). 토큰 없는 개발 모드는 hello 한 번에 ready 라 걸리지 않는다
constexpr std::uint32_t kMaxHandshakeFrame = 4096;            // 인증 전 프레임 상한 (hello · auth 는 수백 바이트)
constexpr auto kHandshakeTimeout = std::chrono::seconds(5);   // 이 안에 ready 가 안 되면 끊는다
constexpr std::size_t kMaxPendingPeers = 16;                  // 핸드셰이크 중인 들어온 연결 수 상한
constexpr auto kBackpressureTimeout = std::chrono::seconds(2);
constexpr std::size_t kWriteBatch = 256;
constexpr auto kProgressEvery = std::chrono::milliseconds(200);  // 큰 RPC 가 가는 동안 기다리는 쪽에 알리는 간격 (rpc_timeout_sec 보다 훨씬 짧게)
constexpr std::size_t kAlwaysFragment = kMaxFrame / 2;  // fragment_threshold 를 꺼도 이보다 크면 조각으로 (프레임 하나의 상한을 넘지 않게)
// 큰 프레임(PeerNetworkOptions::fragment_threshold 초과)은 64 KiB 조각으로 나눠, 루프마다 "작은 프레임 전부 → 조각 하나" 순서로 보낸다.
// 그래서 1 MiB 이미지를 보내는 중에도 명령(cmd_vel 등)은 조각 하나만큼만 기다린다.
constexpr std::uint8_t kPeerFragment = kFramePeerFragment;
constexpr std::size_t kFragmentSize = 64u * 1024u;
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
  ReceiveGuard(const void* peer, std::string topic, std::uint64_t origin = 0, std::uint32_t seq = 0, const detail::NodeName* node = nullptr)
      : previous_peer(t_origin_peer), previous_topic(t_origin_topic), previous_id(detail::receiving_origin()), previous_seq(t_origin_seq), previous_node(detail::receiving_node()) {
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
    t_origin_seq = previous_seq;
  }
  const void* previous_peer;
  std::string previous_topic;
  std::uint64_t previous_id;
  std::uint32_t previous_seq;
  const detail::NodeName* previous_node;
};

std::string endpoint_text(const std::string& host, std::uint16_t port) {
  return host + ":" + std::to_string(port);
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

int connect_to(const std::string& host, std::uint16_t port) {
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
    if (::connect(fd, entry->ai_addr, entry->ai_addrlen) == 0) {
      break;
    }
    ::close(fd);
    fd = -1;
  }
  ::freeaddrinfo(result);
  return fd;
}

void configure_socket(int fd) {
  int enabled = 1;
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
  timeval timeout{};
  timeout.tv_sec = 1;
  (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  // 상대가 전원째 꺼지면 FIN 이 안 와 recv 가 영영 기다린다 (viz 가 "robot connected" 로 남았다, 2026-12-09) — 2 s 조용하면 1 s 마다 3 번 물어 끊는다
  (void)::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &enabled, sizeof(enabled));
#ifdef TCP_NOTSENT_LOWAT  // 커널이 아직 내보내지 않은 것을 이만큼만 쌓게 한다: 없으면 큰 메시지의 조각이 몇 MB 먼저 들어가 cmd_vel 이 느린 Wi-Fi 에서 그 뒤에 선다 (전송 중인 양은 묶지 않아 빠른 연결의 속도는 그대로다)
  const int unsent = 128 * 1024;
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NOTSENT_LOWAT, &unsent, sizeof(unsent));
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
std::uint32_t read_node(const Frame& frame) {
  RpcReader reader(frame.payload.data() + kQosHeaderSize - sizeof(std::uint32_t), sizeof(std::uint32_t));
  return reader.u32();
}

// 보내기 큐에 같은 토픽을 몇 개까지 둘지 = 발행자 depth (KEEP_LAST). 0이면 제한 없음.
std::size_t queue_keep(const Frame& frame) {
  if ((frame.type != kPeerTopic && frame.type != kPeerTopicPacked) || frame.payload.size() < kQosHeaderSize) {
    return 0;
  }
  return static_cast<std::size_t>(frame.payload[0]) | (static_cast<std::size_t>(frame.payload[1]) << 8);
}

// 기다리는 latched (KEEP_LAST): 새 것이 옛 것을 대신할 때만 버린다. 한 번 놓치면 다시 오지 않는다 (지도 · 면 · robot_description).
//   큐의 바이트 상한에 넣지 않는다 — 토픽 · 낸 App 마다 depth 개까지라 느린 상대에게도 그만큼만 쌓이고, 본문은 latched 에 둔 것을 같이 가리킨다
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
// 보내기 큐에서 같은 토픽인가를 볼 때의 이름: 받는 App 까지 (App 마다 다른 명령이 서로 밀어내지 않게), 매번 다른 도장은 빼고
std::string queue_topic(const std::string& topic) {
  const auto nul = topic.find('\0');
  return nul == std::string::npos ? topic : topic.substr(0, nul + 1 + (topic.size() - nul - 1) / (8 + kSealSize) * 8);
}
// 아직 도장을 찍지 않는 큰 센서 토픽 (3.7 MB 구름 30 Hz 를 지금의 SHA-256 으로 해시하면 코어 하나를 넘는다)
//   shortcut: 토큰 있는 App 에게도 위조할 수 있다 — 빠른 해시를 정하면 (libsodium · CPU 의 SHA 명령 · 표본만) 여기를 없앤다
bool unsealed_kind(const Frame& frame) { return frame.type != kFrameActionEvent && (frame.kind == Kind::Image || frame.kind == Kind::PointCloud); }
std::string_view view(const std::vector<std::uint8_t>& data) { return {reinterpret_cast<const char*>(data.data()), data.size()}; }

// KEEP_LAST 를 세는 열쇠 = 토픽 + 낸 App (origin, 헤더는 압축해도 그대로): 중계하는 App 이 여러 로봇의 같은 latched 토픽 (slam_status …) 을
//   한 큐에 넣어도 서로 밀어내지 않게 — 토픽만 보면 나중에 붙은 App 이 로봇 하나 것만 받았다
std::string keep_key(const Frame& frame) { return queue_topic(frame.topic) + '\0' + std::to_string(read_origin(frame).first); }

}  // namespace

// 어느 App 의 시계 − 내 시계
struct ClockEntry {
  double offset = 0.0, uncertainty = 0.0;
  int hops = 0;
  bool simulated = false;
};

struct Peer : public std::enable_shared_from_this<Peer> {
  Peer(PeerNetwork::Impl& owner_value, int fd_value, std::string endpoint_value, std::string token_value)
      : owner(owner_value), fd(fd_value), endpoint(std::move(endpoint_value)), token(std::move(token_value)) {}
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
  void send(std::shared_ptr<const Frame> frame, bool wait = true);  // wait: 큐가 버릴 수 없는 프레임으로 가득일 때 자리를 기다린다 (false 면 버린다)
  void close();
  void read_loop();
  void write_loop();

  PeerNetwork::Impl& owner;
  const int fd;
  std::string endpoint;
  const std::string token;  // 이 연결의 토큰: 붙어 온 것은 이 App 의 token, 붙어 간 것은 그 서버의 것 (비면 인증 없음)
  std::atomic<bool> alive{true};
  std::atomic<bool> retired{false};
  std::mutex threads_mutex;  // reader/writer 핸들 (start의 대입과 reaper의 join이 겹치지 않게)
  std::thread reader;
  std::thread writer;
  std::mutex queue_mutex;
  std::condition_variable queue_cv;   // 쓰기 스레드: 보낼 것이 생겼다
  std::condition_variable space_cv;   // 발행자: 큐에 자리가 났다
  std::deque<std::shared_ptr<const Frame>> queue;  // 작은 프레임 (먼저 나간다)
  std::deque<std::shared_ptr<const Frame>> bulk;   // 큰 프레임 (조각으로 나간다)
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
  std::uint64_t lost = 0;          // 버리면 안 되는데 못 보낸 것 (queue_mutex): dropped 와 달리 KEEP_LAST 로 새 것에 밀린 것은 세지 않는다
  std::size_t queued_bytes = 0;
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
  bool writing = false;                 // 누군가(발행 스레드 또는 쓰기 스레드) 소켓에 쓰는 중
  std::chrono::steady_clock::time_point last_direct_write{};
  std::vector<std::uint8_t> pending;    // 직접 쓰기에서 소켓 버퍼가 차 못 보낸 나머지 (가장 먼저 보낸다)

  // queue_mutex를 잡은 채로 부른다.
  void erase_locked(std::deque<std::shared_ptr<const Frame>>& from, std::deque<std::shared_ptr<const Frame>>::iterator it);
  void push_locked(std::shared_ptr<const Frame> frame);
  void finished_locked(const Frame& frame);  // 큐에서 빠진 프레임의 집계를 내린다
  [[nodiscard]] bool full_locked() const {
    return queue.size() + bulk.size() >= kMaxQueue || queued_bytes >= kMaxQueueBytes;
  }
  [[nodiscard]] bool has_work_locked() const {
    return !queue.empty() || !bulk.empty() || !pending.empty() || sending != nullptr;
  }
  std::mutex subscription_mutex;
  std::set<std::string> subscriptions;              // 이 peer 가 원하는 토픽 (보낼지 볼 때)
  std::map<std::pair<std::string, std::uint64_t>, int> subscription_apps;  // (토픽, 구독한 App) → 거리 (0 = 그 peer 의 것, 1 = 그 peer 너머) — 이어 알릴 때 · 누구에게 가는지 볼 때
  std::string advertised_subscriptions;  // 이 peer 에게 마지막으로 보낸 __subscribe (subscription_mutex) — 바뀔 때만 다시 보낸다
  std::mutex services_mutex;
  std::map<std::pair<std::string, std::uint64_t>, int> services;   // 이 peer 로 닿는 (서비스, 주인 App id) → 거리 (0 = 그 peer 의 것, 1 = 그 peer 가 중계)
  std::string advertised_services;       // 이 peer 에게 마지막으로 보낸 __services (services_mutex)
  bool discovered = false;

  // 핸드셰이크 (읽기 스레드만 쓴다). ready가 되기 전에는 토픽·구독·서비스를 주고받지 않는다.
  std::atomic<bool> ready{false};
  std::string nonce = srf_engine::hash::random_hex(16);  // 이쪽이 보낸 챌린지 (128 비트, 스레드가 뜨기 전에 정한다)
  std::string remote_nonce;  // 상대가 보낸 것 (hello)
  bool inbound = false;     // 상대가 붙어 왔다 (accept) — 토큰 증명의 역할
  bool hello_ok = false;    // 상대 hello를 받았고 버전이 맞다
  std::atomic<bool> remote_packs{false};  // 상대가 압축을 쓴다 (hello 의 pack=zstd). 아니면 풀어서 보낸다
  bool auth_ok = false;     // 상대가 토큰을 안다 (토큰을 쓸 때)
  // 상대 App (hello 로 받는다, ready 전에 쓰고 ready 뒤에는 읽기만)
  std::string remote_name;
  std::uint64_t remote_id = 0;
  const std::chrono::steady_clock::time_point created = std::chrono::steady_clock::now();
  [[nodiscard]] bool usable() const { return alive.load() && ready.load(); }
};

std::string as_bytes(const srf_engine::hash::Sha256& digest) { return {digest.begin(), digest.end()}; }

// 짧은 토큰을 거절한다. 글에는 토큰을 싣지 않는다
void check_token(const std::string& token, const std::string& whose) {
  if (!token.empty() && token.size() < kMinTokenLength)
    throw std::invalid_argument(whose + " 토큰이 너무 짧다 (" + std::to_string(kMinTokenLength) + " 글자 이상 — openssl rand -hex 32 로 만든다)");
}

struct PeerNetwork::Impl {
  Impl(Context& context_value, PeerNetworkOptions options_value)
      : context(context_value), options(std::move(options_value)), relay_filter(parse_filter(options.relay_filter)) {
    check_token(options.token, "이 App 의");
    for (const auto& server : options.servers) check_token(server.token, "서버 " + server.address + " 의");
    for (const auto& entry : options.apps) {
      if (entry.token.empty()) throw std::invalid_argument("App '" + entry.app + "' 의 토큰이 비었다");
      check_token(entry.token, "App '" + entry.app + "' 의");
      app_tokens.emplace_back(parse_app(entry.app), entry.token);
    }
    std::stable_sort(app_tokens.begin(), app_tokens.end(), [](const auto& a, const auto& b) { return (a.first.id_digits > 0) > (b.first.id_digits > 0); });  // id 를 적은 것이 먼저
  }
  ~Impl() { shutdown(); }

  Context& context;
  PeerNetworkOptions options;
  std::atomic<bool> stopping{false};
  int listen_fd = -1;
  std::uint16_t bound_port = 0;
  std::thread accept_thread;
  std::vector<std::thread> connect_threads;
  std::thread reaper_thread;
  std::thread announce_thread;
  std::mutex announce_mutex;
  std::condition_variable announce_cv;
  mutable std::mutex peers_mutex;
  std::vector<std::shared_ptr<Peer>> peers;
  std::mutex retired_mutex;
  std::condition_variable retired_cv;
  std::deque<std::shared_ptr<Peer>> retired;
  std::mutex subscriptions_mutex;
  std::vector<std::string> subscriptions;
  std::mutex latched_mutex;
  // TransientLocal 토픽의 마지막 프레임들 (발행자 depth만큼). 나중에 구독한 피어에게 다시 보낸다.
  // tf_static처럼 발행자마다 메시지가 따로인 토픽도 depth 안에서 모두 남는다.
  std::map<std::string, std::deque<std::shared_ptr<const Frame>>> latched;
  // 다른 peer 에게서 받아 중계한 latched 프레임: 보낸 peer 마다 따로 둔다 — 그 peer 가 끊기면 (retire) 버린다.
  //   한데 두면 끊긴 로봇의 옛 값 (slam_status · tf_static …) 을 나중에 붙은 새 로봇에게 다시 보낸다 (latched_mutex)
  std::map<const Peer*, std::map<std::string, std::deque<std::shared_ptr<const Frame>>>> relayed;
  std::set<std::string> missing_codecs;  // 코덱 없는 타입 경고는 한 번만
  std::map<std::string, std::string> remote_topics;  // 원격이 알린 토픽 → 타입 이름 (latched_mutex)
  // 중계 고리 막기: 이 프로세스의 ID·순번, origin 마다 최근에 본 순번 (seen_mutex)
  const std::uint64_t origin_id = context.id();  // 이 App 의 id (Context 가 시작할 때 만든다)
  static double steady_seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  std::vector<std::pair<AppFilter, std::string>> app_tokens;  // options.apps 를 읽은 것 (id 를 적은 것 먼저)
  Sessions sessions{origin_id, options.token, steady_seconds};
  // 토큰을 하나라도 쓰나. 아니면 세션이 생길 수 없어 아래의 확인을 모두 건너뛴다 (토큰 없는 App 은 전과 같은 길 · 같은 값)
  const bool uses_tokens = !options.token.empty() || !options.apps.empty() || std::any_of(options.servers.begin(), options.servers.end(), [](const PeerServer& server) { return !server.token.empty(); });
  std::atomic<std::uint32_t> next_seq{1};
  std::mutex seen_mutex;
  struct Seen {
    std::unordered_set<std::uint64_t> set;
    std::deque<std::uint64_t> order;
    std::chrono::steady_clock::time_point last;
  };
  std::unordered_map<std::uint64_t, Seen> seen;
  std::unordered_set<std::uint64_t> heard;  // 프레임을 받은 적 있는 App 들 (seen_mutex) — 닿지 않게 되면 그 App 이 남긴 값을 지운다
  std::atomic<std::uint64_t> duplicates{0};
  // 처음 보는 (origin, seq) 면 기억하고 true. 이미 봤거나 내가 발행한 것이 되돌아왔으면 false.
  //   to: 받는 App 을 적은 프레임이면 그 App 들 (갈래마다 받는 App 이 다르다 — 같은 순번이어도 다른 것이다)
  bool first_time(std::uint64_t origin, std::uint32_t number, const Address& to = {}) {
    if (origin == origin_id) return false;
    std::uint64_t seq = number;
    for (const auto& [app, seal] : to) seq = (seq ^ app) * 0x100000001b3ULL;
    std::lock_guard<std::mutex> lock(seen_mutex);
    heard.insert(origin);
    auto& entry = seen[origin];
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
  };
  std::mutex rpc_mutex;
  std::condition_variable rpc_cv;
  std::unordered_map<std::uint32_t, PendingRpc> rpc_pending;
  // 중계한 서비스 요청: 내가 붙인 id → 요청한 peer · 그쪽 id (rpc_mutex). 응답이 안 오면 expire_relayed_rpcs 가 지운다
  struct RelayedRpc {
    std::weak_ptr<Peer> requester;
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
    out["listen"] = options.listen_enabled() ? static_cast<int>(bound_port) : 0;
    out["token"] = !options.token.empty();
    // 이 App 이 처리하는 것이 모두 이 App 의 토큰으로 확인된 것인가 — 셸처럼 아무에게나 주면 안 되는 것이 본다
    out["authenticated"] = locked();
    out["relay"] = options.relay;
    Json filter = Json::array();
    for (const auto& text : options.relay_filter) filter.push(text);
    out["relay_filter"] = filter;
    // 받는 것 (구독 + 서비스, 이 소개 서비스는 빼고) 의 수: 0 이면 명령을 보낼 데가 없는 App 이다 (중계만 하는 router) — viz 가 저절로 대상으로 고르지 않는다
    std::size_t receives = 0;
    for (const auto& name : service_names()) receives += about_app(name) ? 0 : 1;
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      receives += subscriptions.size();
    }
    out["receives"] = static_cast<double>(receives);
    Json servers = Json::array();
    for (const auto& server : options.servers) servers.push(server.address);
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
      out["subscribes"] = list(subscriptions);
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
    Seal seal;  // 요청의 도장 (확인된 것) — 답에 쓴다
  };
  std::thread rpc_worker;
  std::mutex rpc_queue_mutex;
  std::condition_variable rpc_queue_cv;
  std::deque<RpcTask> rpc_queue;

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

  void start() {
    if (started || !enabled()) {
      return;
    }
    started = true;
    if (locked()) {
      system_log(LogLevel::Info, "srf.net", "토큰이 있는 App 이다: 이 토큰으로 확인된 것만 처리한다. 아직 막지 못하는 것 — 카메라 영상 · 점 구름의 위조, 엿보기 (내용은 암호화하지 않는다)");
    }
    if (!options.relay && !relay_filter.empty()) system_log(LogLevel::Warn, "srf.net", "relay 가 꺼져 있어 relay_filter 를 쓰지 않는다");
    publish_hook_id = context.topics().add_publish_hook([this](const std::string& topic, std::type_index type,
                                             const std::shared_ptr<const void>& message, QoS qos, const srf_engine::detail::Delivery& delivery) {
      on_publish(topic, type, message, qos, delivery);
    });
    context.topics().set_subscription_hook([this] { update_subscriptions(); });
    context.topics().set_remote_subscriptions([this](const std::string& topic) { return advertised_by(topic.c_str()).size(); });
    update_subscriptions();
    context.services().set_remote_call(
        [this](const std::string& name, std::type_index request_type, const void* request,
               std::type_index response_type, const AppFilter& to) {
          return remote_call(name, request_type, request, response_type, to);
        });
    context.services().set_change_hook([this] { advertise_services(); });
    rpc_worker = std::thread([this] { rpc_loop(); });
    // srf app graph: 앱마다 자기 연결 · 토픽 · 서비스를 알려 주는 서비스. 이름에 앱 id — 앱마다 다르다 (중계로 어느 앱에서든 다 부를 수 있다)
    graph_service.emplace(context.services().create_service<msgs::Empty, msgs::String>(
        std::string(kGraphServicePrefix) + hex_id(origin_id), [this](const msgs::Empty&) { return msgs::String{graph_json()}; }));

    if (options.listen_enabled()) {
      listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
      if (listen_fd < 0) {
        throw std::runtime_error("PeerNetwork: socket() failed");
      }
      int enabled = 1;
      (void)::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
      sockaddr_in address{};
      address.sin_family = AF_INET;
      address.sin_addr.s_addr = htonl(INADDR_ANY);
      const std::string bind_address = options.host;
      if (!bind_address.empty() && bind_address != "0.0.0.0" && bind_address != "*") {
        if (::inet_pton(AF_INET, bind_address.c_str(), &address.sin_addr) != 1) {
          ::close(listen_fd);
          listen_fd = -1;
          throw std::runtime_error("PeerNetwork: 잘못된 bind 주소: " + bind_address);
        }
      }
      address.sin_port = htons(options.port);
      if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        ::close(listen_fd);
        listen_fd = -1;
        throw std::runtime_error("PeerNetwork: bind failed (port " + std::to_string(options.port) + ")");
      }
      if (::listen(listen_fd, 16) != 0) {
        ::close(listen_fd);
        listen_fd = -1;
        throw std::runtime_error("PeerNetwork: listen failed");
      }
      socklen_t length = sizeof(address);
      if (::getsockname(listen_fd, reinterpret_cast<sockaddr*>(&address), &length) == 0) {
        bound_port = ntohs(address.sin_port);
      } else {
        bound_port = options.port;
      }
      accept_thread = std::thread([this] { accept_loop(); });
      if (options.announce) {
        announce_thread = std::thread([this] { announce_loop(); });
        system_log(LogLevel::Info, "srf.net", "UDP %u로 위치를 알린다 (srf app list 로 보인다, 끄려면 announce=false)",
                   static_cast<unsigned>(options.discovery_port));
      }
    }

    for (const auto& peer : options.servers) {
      connect_threads.emplace_back([this, peer] { connect_loop(peer); });
    }
    reaper_thread = std::thread([this] { reap_loop(); });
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
    {
      std::lock_guard<std::mutex> lock(rpc_queue_mutex);
      rpc_queue.clear();
    }
    rpc_queue_cv.notify_all();
    if (rpc_worker.joinable()) {
      rpc_worker.join();
    }
    // accept 스레드는 poll 주기(200 ms) 안에 stopping을 보고 끝난다. 끝난 뒤에 소켓을 닫는다 (fd를 읽는 중에 바꾸지 않는다).
    if (accept_thread.joinable()) {
      accept_thread.join();
    }
    announce_cv.notify_all();
    if (announce_thread.joinable()) {
      announce_thread.join();
    }
    if (listen_fd >= 0) {
      ::close(listen_fd);
      listen_fd = -1;
    }
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers) {
        if (peer) {
          peer->close();
        }
      }
    }
    for (auto& thread : connect_threads) {
      if (thread.joinable()) {
        thread.join();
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
        const std::string host = std::string(::inet_ntoa(address.sin_addr)) + ":";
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
      auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(::inet_ntoa(address.sin_addr), ntohs(address.sin_port)), options.token);
      peer->inbound = true;
      add_peer(peer);
      send_hello(*peer);  // start 보다 먼저 큐에: 읽기 스레드가 상대 hello 를 먼저 처리하면 내 hello 앞에 다른 프레임이 나가 거절된다
      peer->start();
    }
  }

  void connect_loop(const PeerServer& server) {
    std::string host;
    std::uint16_t port = 9000;
    if (!parse_endpoint(server.address, host, port)) {
      system_log(LogLevel::Error, "srf.net", "잘못된 peer 주소: %s", server.address.c_str());
      return;
    }
    while (!stopping.load()) {
      const int fd = connect_to(host, port);
      if (fd < 0) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        continue;
      }
      configure_socket(fd);
      if (options.socket_send_buffer > 0) {
        const int send_buffer = static_cast<int>(options.socket_send_buffer);
        (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
      }
      auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(host, port), server.token);
      add_peer(peer);
      send_hello(*peer);  // start 보다 먼저 (accept 쪽과 같은 까닭)
      peer->start();
      while (!stopping.load() && peer->alive.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      peer->close();
      if (!stopping.load()) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  void add_peer(const std::shared_ptr<Peer>& peer) {
    std::lock_guard<std::mutex> lock(peers_mutex);
    peers.push_back(peer);
  }

  void retire(const std::shared_ptr<Peer>& peer) {
    if (!peer || peer->retired.exchange(true)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(latched_mutex);
      relayed.erase(peer.get());  // 이 peer 가 보낸 latched 값은 더 이상 참이 아니다
    }
    {
      std::lock_guard<std::mutex> lock(lists_mutex);
      lists.erase(peer->remote_id);  // 큐에 있다가 못 간 latched 도 다시 붙으면 (다음 구독 목록) 다시 준다
    }
    if (!stopping.load()) {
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
        expire_relayed_rpcs();
        forget_idle_origins();
        if (uses_tokens) sweep_sessions();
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
        retired_cv.wait_for(lock, std::chrono::seconds(1), [this] { return stopping.load() || !retired.empty(); });
        if (!retired.empty()) {
          peer = retired.front();
          retired.pop_front();
        } else if (stopping.load()) {
          return;
        }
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
    for (auto it = seen.begin(); it != seen.end();) it = now - it->second.last > kSeenIdle ? seen.erase(it) : std::next(it);
  }

  void expire_relayed_rpcs() {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(rpc_mutex);
    for (auto it = rpc_relayed.begin(); it != rpc_relayed.end();) it = it->second.deadline < now ? rpc_relayed.erase(it) : std::next(it);
  }

  std::chrono::steady_clock::time_point relay_deadline() const {
    return std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::max(60.0, 2.0 * options.rpc_timeout_sec)));
  }

  // 이 부름의 큰 요청이나 답이 아직 가고 있다: 기다림을 처음부터 다시 센다. 중계한 것이면 요청한 쪽에 잇는다
  //   도장은 없다: 가운데 App 이 지어내면 부른 쪽이 더 기다릴 뿐이다
  void rpc_moving(std::uint32_t id) {
    std::shared_ptr<Peer> requester;
    std::uint32_t their_id = 0;
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      if (const auto pending = rpc_pending.find(id); pending != rpc_pending.end()) {
        pending->second.heard = std::chrono::steady_clock::now();
      } else if (const auto relayed = rpc_relayed.find(id); relayed != rpc_relayed.end()) {
        relayed->second.deadline = relay_deadline();
        requester = relayed->second.requester.lock(), their_id = relayed->second.request_id;
      }
    }
    if (requester && requester->usable()) requester->send(rpc_progress(their_id), false);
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
    if (to.id_digits > 0 && to.id_digits < 16) detail::refuse_ambiguous(to, reachable_apps());
  }

  // ---- 무엇을 누구 사이에 넘기나 (relay · relay_filter) ----
  struct RelayEntry {
    AppFilter app;
    std::optional<std::regex> name;  // "/regex/" 로 적은 항목 (app 은 쓰지 않는다)
  };
  const std::vector<RelayEntry> relay_filter;  // options.relay_filter 를 읽은 것
  static std::vector<RelayEntry> parse_filter(const std::vector<std::string>& texts) {
    auto flags = std::regex::ECMAScript | std::regex::optimize;
#ifdef __GLIBCXX__
    flags |= std::regex_constants::__polynomial;  // 이름은 상대가 보내는 글이다: "(a+)+b" 같은 regex 에도 지수 시간이 걸리지 않게 (역참조는 오류). libc++ 는 스스로 멈춘다 (error_complexity)
#endif
    std::vector<RelayEntry> out;
    for (const auto& text : texts) {
      if (text.size() < 2 || text.front() != '/' || text.back() != '/') {
        out.push_back({parse_app(text), {}});
        continue;
      }
      if (text.size() == 2) throw std::invalid_argument("relay_filter '" + text + "' — regex 가 비었다 (모든 App 은 \"/.*/\")");
      try {
        out.push_back({{}, std::regex(text.substr(1, text.size() - 2), flags)});
      } catch (const std::regex_error& error) {
        throw std::invalid_argument("relay_filter '" + text + "' — regex 가 잘못됐다: " + error.what());
      }
    }
    return out;
  }
  bool listed(std::uint64_t app) const {
    return std::any_of(relay_filter.begin(), relay_filter.end(), [&](const RelayEntry& entry) { return !entry.name && entry.app.matches(app); }) || (relay_regex && listed_by_regex(app));
  }
  static constexpr std::size_t kMaxRegexName = 256;  // 이보다 긴 App 이름은 regex 에 맞지 않는 것으로 본다 (이름 길이에는 상한이 없다)
  const bool relay_regex = std::any_of(relay_filter.begin(), relay_filter.end(), [](const RelayEntry& entry) { return entry.name.has_value(); });
  mutable std::mutex regex_mutex;
  mutable std::unordered_map<std::uint64_t, std::pair<std::string, bool>> regex_results;  // App → 맞춰 본 이름과 결과: listed 는 프레임마다 불린다
  bool listed_by_regex(std::uint64_t app) const {
    const std::string name = app_name(app);
    if (name.empty() || name.size() > kMaxRegexName) return false;
    std::lock_guard<std::mutex> lock(regex_mutex);
    auto& [known, result] = regex_results[app];
    if (known != name) {
      known = name;
      result = std::any_of(relay_filter.begin(), relay_filter.end(), [&](const RelayEntry& entry) {
        try {
          return entry.name && std::regex_match(name, *entry.name);
        } catch (const std::regex_error&) {
          return false;
        }
      });
    }
    return result;
  }
  // App 을 알아보는 정보 (자기 소개 토픽 · 서비스): 늘 넘긴다
  static bool about_app(const std::string& name) { return name == kAppsTopic || name.rfind(kGraphServicePrefix, 0) == 0; }
  static bool about_topic(const std::string& name) { return name == kAppsTopic; }  // 토픽은 이것 하나다: "srf/apps/…" 이름의 토픽을 지어내 확인을 비켜 가지 못하게
  // 처음 보낸 App 과 마지막 받는 App 으로 본다 (서비스는 부른 App 과 주인)
  bool relays_topic(const std::string& topic, std::uint64_t sender, std::uint64_t receiver) const { return about_topic(topic) || relays("", sender, receiver); }
  bool relays(const std::string& name, std::uint64_t sender, std::uint64_t receiver) const {
    return about_app(name) || (options.relay && (relay_filter.empty() || listed(sender) || listed(receiver)));
  }
  // 다른 App 의 구독 · 서비스를 이 peer 에게 알릴지: 주인이 목록에 있거나, 이 peer 쪽에 목록의 App 이 있을 때 (실제로 넘길지는 프레임마다 relays 가 다시 본다)
  std::function<bool(const std::string&, std::uint64_t)> advertises_to(Peer& peer) {
    bool all = options.relay && (relay_filter.empty() || listed(peer.remote_id));
    if (options.relay && !all) {
      std::lock_guard<std::mutex> lock(peer.services_mutex);
      all = std::any_of(peer.services.begin(), peer.services.end(), [&](const auto& entry) { return about_app(entry.first.first) && listed(entry.first.second); });
    }
    return [this, all, id = peer.remote_id, known = std::map<std::uint64_t, bool>{}](const std::string& name, std::uint64_t owner) mutable {
      if (owner == id) return false;  // 그 peer 자신의 것
      if (all || about_app(name)) return true;
      if (!options.relay) return false;
      const auto [at, fresh] = known.try_emplace(owner, false);
      if (fresh) at->second = listed(owner);
      return at->second;
    };
  }
  // 목록의 App 이 어느 쪽에 있는지가 바뀌었을 수 있다 (새 이름 · 새 App): 광고를 다시 계산한다 (바뀐 쪽에만 나간다)
  void relay_filter_changed() {
    if (relay_filter.empty()) return;
    propagate_subscriptions();
    advertise_services();
  }
  // id 를 적은 항목인데 닿는 App 중 맞는 것이 없으면 한 번 알린다 (App 을 다시 켜 id 가 바뀐 것을 모르고 막혀 있지 않게)
  std::set<std::size_t> unmatched_filters;  // reap 스레드만
  void warn_unmatched_filters() {
    const auto apps = relay_filter.empty() ? std::set<std::uint64_t>{} : reachable_apps();
    if (apps.empty()) return;
    for (std::size_t i = 0; i < relay_filter.size(); ++i) {
      if (relay_filter[i].app.id_digits == 0) continue;
      if (std::any_of(apps.begin(), apps.end(), [&](std::uint64_t app) { return relay_filter[i].app.matches(app); })) unmatched_filters.erase(i);
      else if (unmatched_filters.insert(i).second)
        system_log(LogLevel::Warn, "srf.net", "relay_filter '%s' 에 맞는 App 이 지금 없다 (id 는 App 을 다시 켜면 바뀐다)", to_string(relay_filter[i].app).c_str());
    }
  }

  // 이 App 의 이 토픽 구독으로 가는 가장 가까운 peer (특정 App 에게 보내는 토픽)
  std::shared_ptr<Peer> subscriber_route(const std::string& topic, std::uint64_t app, const Peer* except) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    std::shared_ptr<Peer> best;
    int best_hops = kMaxHops + 1;
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == except || !peer->usable()) continue;
      std::lock_guard<std::mutex> lock(peer->subscription_mutex);
      if (!peer->discovered && peer->remote_id == app) return peer;
      if (const auto found = peer->subscription_apps.find({topic, app}); found != peer->subscription_apps.end() && found->second < best_hops) best = peer, best_hops = found->second;
    }
    return best;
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

  // ---- 토큰 있는 App 과 끝에서 끝까지 (session.hpp) ----
  [[nodiscard]] bool locked() const { return !options.token.empty(); }  // 내 토큰으로 확인된 것만 처리한다
  static std::string tag(std::uint64_t app) { return app_tag(app_name(app), app); }

  // 말을 걸 App 의 토큰: 토큰으로 붙어 간 서버 → apps (id 를 적은 것 → 이름). 없으면 ""
  struct Tokens {
    std::map<std::uint64_t, std::string> servers;
    const std::vector<std::pair<AppFilter, std::string>>& apps;
    [[nodiscard]] std::string of(std::uint64_t app) const {
      if (const auto found = servers.find(app); found != servers.end()) return found->second;
      for (const auto& [filter, token] : apps)
        if (filter.matches(app)) return token;
      return {};
    }
  };
  Tokens tokens() {
    Tokens out{{}, app_tokens};
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers)
      if (peer && !peer->inbound && peer->usable() && !peer->token.empty()) out.servers[peer->remote_id] = peer->token;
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

  // 이 App 으로 가는 길 (바로 붙었으면 그 연결, 아니면 중계가 허락하는 가장 가까운 길)
  std::shared_ptr<Peer> route_to(std::uint64_t app, const Peer* except = nullptr) {
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers)
        if (peer && peer.get() != except && peer->usable() && peer->remote_id == app) return peer;
    }
    return subscriber_route(kSessionTopic, app, except);
  }
  // 토큰이 있는데 이쪽이 그 토큰을 모르는 App 을 한 번씩 알린다. 구독이 하나라도 있는 App 만 (잇기만 하는 router 는 몰라도 된다)
  std::set<std::uint64_t> told_locked;  // attempts_mutex
  void warn_locked_apps() {
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      if (std::all_of(subscriptions.begin(), subscriptions.end(), about_topic)) return;
    }
    const auto known = tokens();
    for (const auto app : advertised_by(kLockedTopic)) {
      if (!known.of(app).empty() || sessions.has(app)) continue;
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        if (!told_locked.insert(app).second) continue;
      }
      system_log(LogLevel::Warn, "srf.net", "'%s' 은 토큰이 있는 App 이고 이쪽에는 그 토큰이 없다 — 토픽 · 서비스를 주고받지 못한다 (%s)", tag(app).c_str(), kGiveToken);
    }
  }
  static constexpr const char* kGiveToken = "바로 붙으면 --token-file · network.servers 의 token_file, 다른 App 을 거치면 network.apps";
  std::set<std::uint64_t> session_apps() {  // 세션을 열 수 있는 App (바로 붙은 것 + 길이 있는 것)
    auto out = advertised_by(kSessionTopic);
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      for (const auto& peer : peers)
        if (peer && peer->usable()) out.insert(peer->remote_id);
    }
    out.erase(origin_id);
    return out;
  }
  std::set<std::uint64_t> advertised_by(const char* topic) {  // 이 이름을 구독 광고에 실은 App 들
    std::set<std::uint64_t> out;
    std::lock_guard<std::mutex> lock(peers_mutex);
    for (const auto& peer : peers) {
      if (!peer || !peer->usable()) continue;
      std::lock_guard<std::mutex> subscription_lock(peer->subscription_mutex);
      for (auto it = peer->subscription_apps.lower_bound({topic, 0}); it != peer->subscription_apps.end() && it->first.first == topic; ++it) out.insert(it->first.second);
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
    route.send(std::make_shared<const Frame>(Frame{kFrameSession, {}, Kind::Rpc, std::move(writer.data)}), false);
  }

  struct Attempt {
    double next = 0.0;  // 이때부터 다시 연다
    std::optional<Refusal> refused{};
  };
  std::mutex attempts_mutex;
  std::map<std::uint64_t, Attempt> attempts;
  // 토큰을 아는데 세션이 없는 App 마다 세션을 연다 (새로 보인 App · 다시 켜 id 가 바뀐 App · 상대가 잊은 세션). App 마다 1 초에 한 번, 거절당했으면 10 초
  //   again: 세션이 있어도 다시 연다 (상대가 잊었다고 한다. 산 세션은 새것이 설 때까지 그대로 쓴다 — 거짓으로 알려도 끊기지 않는다)
  void open_sessions(std::uint64_t again = 0) {
    if (stopping.load() || !uses_tokens) return;
    const auto known = tokens();
    if (known.servers.empty() && app_tokens.empty()) return;
    const auto apps = session_apps();
    for (const auto app : apps) {
      const std::string token = known.of(app);
      if (token.empty() || (app != again && sessions.opened(app))) continue;
      const auto route = route_to(app);
      if (!route) continue;
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        auto& attempt = attempts[app];
        if (steady_seconds() < attempt.next) continue;
        attempt = {steady_seconds() + 1.0, {}};
      }
      const auto body = sessions.open(app, token);
      send_session(*route, origin_id, app, 0, body.data(), body.size());
    }
    std::lock_guard<std::mutex> lock(attempts_mutex);
    std::erase_if(attempts, [&](const auto& entry) { return apps.count(entry.first) == 0; });
  }
  static std::string refusal_text(std::uint64_t app, Refusal why) {
    switch (why) {
      case Refusal::WrongToken: return "'" + tag(app) + "' 의 토큰이 맞지 않는다 — 그 App 의 토큰 파일인지 본다 (--token-file · network.servers · network.apps)";
      case Refusal::NoToken: return "'" + tag(app) + "' 의 토큰을 적었는데 그 App 에는 토큰이 없다 — 확인 없이 붙지 않는다 (그 App 에 network.token_file 을 두거나 이쪽에서 지운다)";
      default: return "'" + tag(app) + "' 과 토큰을 확인하는 방식이 다르다 — 양쪽을 같은 srf 버전으로 빌드한다";
    }
  }
  // 토큰 있는 App 을 부르기 전에: 세션이 설 때까지 기다린다. 안 서면 까닭을 적어 던진다
  void require_session(std::uint64_t app, double timeout) {
    const double deadline = steady_seconds() + std::min(timeout, 3.0);
    while (!sessions.opened(app)) {
      open_sessions();
      {
        std::lock_guard<std::mutex> lock(attempts_mutex);
        if (const auto found = attempts.find(app); found != attempts.end() && found->second.refused) throw std::runtime_error(refusal_text(app, *found->second.refused));
      }
      if (stopping.load() || steady_seconds() > deadline) throw std::runtime_error("'" + tag(app) + "' 와 토큰을 확인하지 못했다: 답이 없다 (가운데 App 이 두 App 사이를 이어 주는지 — relay)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  // 세션 안에서 (도장과 함께) 받은 구독 목록: 그 App 에게 보낼 토픽들
  std::mutex lists_mutex;
  std::map<std::uint64_t, std::set<std::string>> lists;
  std::set<std::uint64_t> listeners(const std::string& topic, const AppFilter& to = {}) {
    std::set<std::uint64_t> out;
    if (!uses_tokens) return out;
    std::lock_guard<std::mutex> lock(lists_mutex);
    for (const auto& [app, topics] : lists)
      if (topics.count(topic) != 0 && to.matches(app)) out.insert(app);
    return out;
  }
  void send_list(std::uint64_t app) {
    std::string text;
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      text = join_lines(subscriptions);
    }
    const auto route = route_to(app);
    if (!route) return;
    for (const auto& body : sessions.lists(app, text)) send_session(*route, origin_id, app, 0, body.data(), body.size());
  }
  void send_lists() {
    if (!uses_tokens) return;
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
    if (got.opened) {
      system_log(LogLevel::Info, "srf.net", "'%s' 와 토큰을 서로 확인했다", tag(from).c_str());
      send_list(from);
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
    if (!got.list || (locked() && got.trust != Trust::Mine)) return;  // 내 토큰을 모르는 App 에게는 아무 토픽도 주지 않는다
    std::set<std::string> topics, added;
    for (auto& line : split_lines(*got.list)) topics.insert(std::move(line));
    bool first = false;
    {
      std::lock_guard<std::mutex> lock(lists_mutex);
      first = lists.count(from) == 0;
      auto& known = lists[from];
      std::set_difference(topics.begin(), topics.end(), known.begin(), known.end(), std::inserter(added, added.end()));
      known = std::move(topics);
    }
    if (first) send_list(from);  // 상대도 내 구독을 알게
    std::vector<std::shared_ptr<const Frame>> replay;  // 늦게 온 구독자에게 latched 를 주인이 직접
    {
      std::lock_guard<std::mutex> lock(latched_mutex);
      for (const auto& topic : added)
        if (const auto found = latched.find(topic); found != latched.end()) replay.insert(replay.end(), found->second.begin(), found->second.end());
    }
    for (const auto& entry : replay)
      if (!expired(*entry)) deliver({from}, entry, false);  // 읽기 스레드다: 기다리지 않는다
  }

  // 도장이 덮는 것: 프레임 종류 · 자료 종류 · 토픽 이름 · 본문 (QoS 머리의 낸 App · 순번 · 보낸 시각까지)
  static srf_engine::hash::Sha256 frame_digest(const Frame& frame, const std::string& topic) {
    const char kinds[2] = {static_cast<char>(frame.type), static_cast<char>(frame.kind)};
    return digest_of({{kinds, 2}, topic, view(frame.payload)});
  }

  // 고른 App 들에게만 (frame.topic 은 맨이름). 가는 길이 같은 App 은 한 프레임에 묶는다. 세션이 있으면 App 마다 도장을 찍는다
  void deliver(const std::set<std::uint64_t>& apps, const std::shared_ptr<const Frame>& frame, bool wait = true) {
    std::map<std::shared_ptr<Peer>, Address> groups;
    std::optional<srf_engine::hash::Sha256> digest;
    for (const auto app : apps) {
      const auto route = route_to(app);
      if (!route) {  // 잠깐 끊겼다: latched 는 다음 구독 목록이 왔을 때 새로 구독한 것처럼 다시 준다
        std::lock_guard<std::mutex> lock(lists_mutex);
        if (const auto found = lists.find(app); found != lists.end() && read_qos(*frame).latched()) found->second.erase(frame->topic);
        continue;
      }
      Seal seal;
      if (!unsealed_kind(*frame) && sessions.has(app)) {
        if (!digest) {
          const auto plain = frame->type == kPeerTopicPacked ? unpack_frame(*frame) : std::nullopt;  // latched 는 눌린 채 들고 있다. 도장은 푼 본문의 것
          digest = frame_digest(plain ? *plain : *frame, frame->topic);
        }
        seal = sessions.seal(app, "topic " + frame->topic, *digest).value_or(Seal{});
      }
      groups[route].emplace_back(app, seal);
    }
    for (const auto& [route, to] : groups) {
      const auto body = options.compression_level > 0 && route->remote_packs.load() ? packed(frame) : frame;  // 여러 길로 가도 한 번만 누른다
      Frame out = *body;
      out.topic = addressed_topic(frame->topic, to);
      route->send(std::make_shared<const Frame>(std::move(out)), wait);
    }
  }

  // 받은 토픽 · 액션 이벤트를 이 App 안에서 처리해도 되나. frame.topic 은 맨이름, seal: 나를 적어 보낸 프레임의 도장 (적지 않았으면 nullptr)
  // 상대의 토큰으로만 확인된 이 토픽을 받나
  bool takes_theirs(const std::string& local) const { return !locked() || options.receive_from_known_apps || context.topics().only_from_chosen_apps(local); }
  bool accept(const Frame& frame, std::uint64_t origin, const Seal* seal) {
    const std::string& topic = frame.topic;
    if (!uses_tokens) return true;
    if (about_topic(topic)) return frame.kind == Kind::String && !read_qos(frame).latched();  // App 소개: 확인하지 않는다 (남기지도 않는다)
    const auto local = [&] {
      const auto remapped = options.receive_remap.find(topic);
      return remapped == options.receive_remap.end() ? topic : remapped->second;
    };
    if (seal != nullptr && seal->present()) {
      const Trust trust = sessions.check(origin, "topic " + topic, frame_digest(frame, topic), *seal);
      if (trust == Trust::Mine || (trust == Trust::Theirs && (takes_theirs(local()) || frame.type == kFrameActionEvent))) return true;  // 액션 이벤트는 내가 보낸 goal 의 답이다 (ActionClient 가 goal 을 받은 App 의 것만 쓴다)
      if (trust == Trust::None) complain("seal " + hex_id(origin), "'" + tag(origin) + "' 의 '" + topic + "' 을 버렸다: 도장이 맞지 않는다 (가운데서 바뀌었거나, 다시 보낸 것이거나, 끝난 세션의 것)");
      else complain("theirs " + hex_id(origin) + topic, "'" + tag(origin) + "' 의 '" + topic + "' 을 버렸다: 이 App 의 토큰으로 온 것이 아니다 (그 App 에 이 App 의 토큰을 주거나, 여기서 그 App 의 것만 받는다고 적어 구독한다)");
      return false;
    }
    if (seal != nullptr && unsealed_kind(frame) && sessions.has(origin) && (sessions.vouched(origin) || takes_theirs(local()))) return locally_subscribed(topic);  // 아직 도장을 찍지 않는 큰 센서 토픽 (구독한 이름만: 지어낸 이름으로 토픽을 만들어 두지 못하게)
    if (!locked() && !sessions.has(origin) && tokens().of(origin).empty()) return true;
    if (locally_subscribed(topic)) complain("plain " + hex_id(origin) + topic, "'" + tag(origin) + "' 이 토큰 없이 보낸 '" + topic + "' 을 버렸다");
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

  void send_ping(Peer& peer) { send_control(peer, "__ping", std::to_string(steady_ns())); }

  void on_ping(Peer& peer, const std::string& text) {
    const double received = context.now();
    send_control(peer, "__pong", text + (context.time_source().realtime() ? " " + seconds_text(received) + " " + seconds_text(context.now()) : " sim"));
  }

  void on_pong(Peer& peer, const std::string& text) {
    const double t3 = context.now();
    char* end = nullptr;
    const double elapsed = static_cast<double>(steady_ns() - std::strtoll(text.c_str(), &end, 10)) / 1e9;  // 내가 보낸 시각 (같은 steady 시계)
    if (!(elapsed >= 0.0 && elapsed < 60.0)) return;  // 이상한 값은 버린다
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
        if (t1 > 0.0) peer.clock.add(t3 - elapsed, t1, t2, t3, context.time_source().monotonic());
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
      if (!measurable || !peer || !peer->usable() || peer->retired.load()) continue;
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
  //   불확실도가 lifespan 보다 크면 못 잰다 → age_known = false: 멀쩡한 것을 버리지 않게, 도착한 뒤 기다린 시간만 센다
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
    if (lifespan > 0.0 && found->second.uncertainty > lifespan) return received;
    received.age_known = true, received.age = elapsed + found->second.offset, received.uncertainty = found->second.uncertainty;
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
      status.message += (status.message.empty() ? "시계가 어긋났다 — chrony 로 맞춘다: " : ", ") + clock.name + " " + to_string(clock);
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
                               "\nport=" + std::to_string(bound_port) + "\nauth=" + (options.token.empty() ? "0" : "1") + "\nid=" + hex_id(origin_id);
    sockaddr_in broadcast{};
    broadcast.sin_family = AF_INET;
    broadcast.sin_port = htons(options.discovery_port);
    broadcast.sin_addr.s_addr = htonl(INADDR_BROADCAST);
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

  // ---- 핸드셰이크: hello(버전, nonce, 인증 여부) → (토큰을 쓰면) auth → ready ----
  void send_hello(Peer& peer) {
    send_control(peer, "__hello",
                 "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nnonce=" + peer.nonce +
                     "\nauth=" + (peer.token.empty() ? "0" : "1") + "\nname=" + options.name +
                     "\nid=" + std::to_string(origin_id) + "\npack=" + (options.compression_level > 0 ? "zstd" : "none"));  // none = 압축을 안 쓴다: 상대도 이쪽에는 평문으로 보낸다
  }

  // 토큰을 안다는 증명 = HMAC(토큰에서 갈라 낸 키, 역할 · 규격 · 두 App id · 두 nonce). 토큰을 바로 키로 쓰지 않아 다른 쓰임 (끝에서 끝까지의 확인) 의 값과 섞이지 않고,
  //   역할을 넣어 받은 증명을 그대로 되돌려 인증하는 반사 공격이 안 된다
  std::string proof(const Peer& peer, bool by_acceptor) const {
    const bool accepted = peer.inbound;  // 내가 받아들인 쪽인가
    const std::string key = as_bytes(srf_engine::hash::hmac_sha256(peer.token, "srf link"));
    return srf_engine::hash::hex(srf_engine::hash::hmac_sha256(
        key, std::string(by_acceptor ? "accept" : "connect") + "\n" + std::to_string(kPeerProtocolVersion) + "\n" + hex_id(accepted ? peer.remote_id : origin_id) + "\n" +
                 hex_id(accepted ? origin_id : peer.remote_id) + "\n" + (accepted ? peer.remote_nonce : peer.nonce) + "\n" + (accepted ? peer.nonce : peer.remote_nonce)));
  }

  void reject(Peer& peer, const std::string& reason) {
    system_log(LogLevel::Error, "srf.net", "%s 연결 거절: %s", peer.endpoint.c_str(), reason.c_str());
    peer.close();
  }

  void become_ready(Peer& peer) {
    if (!peer.hello_ok || (!peer.token.empty() && !peer.auth_ok) || peer.ready.load()) {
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
               peer.token.empty() ? "" : " (토큰 인증)");
    // 이름표 (구독 · 서비스보다 먼저 — 받는 쪽의 relay_filter 가 이름으로 거른다): 아는 App 이름을 모두 주고, 새로 붙은 이 peer 의 이름은 다른 peer 들에게 (중계로 온 먼 App 도 이름으로 거를 수 있게)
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
    send_ping(peer);  // 시계 차이를 다음 2 초를 기다리지 않고 바로 잰다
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
      if (peer && peer->usable() && !peer->retired.load()) ids.insert(peer->remote_id);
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
      auto& entry = links[id];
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
    const auto mine = direct_links();
    std::set<std::uint64_t> reached{origin_id};
    std::set<std::uint64_t> gone;
    {
      std::lock_guard<std::mutex> lock(links_mutex);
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
          if (reached.count(to) == 0 && (!known || lists(to, at))) {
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
    }
    {
      std::lock_guard<std::mutex> lock(seen_mutex);
      for (auto it = heard.begin(); it != heard.end();) {
        if (reached.count(*it) != 0) {
          ++it;
          continue;
        }
        gone.insert(*it);
        seen.erase(*it);  // 다시 붙어 다시 보내는 latched (같은 seq) 를 중복으로 버리지 않게
        it = heard.erase(it);
      }
    }
    for (const auto id : gone) context.topics().forget_origin(id);
    std::lock_guard<std::mutex> lock(nodes_mutex);
    std::erase_if(other_nodes, [&](const auto& entry) { return gone.count(entry.first.first) != 0; });
  }

  // ---- 노드 이름표 (__nodes: "App id\t번호\t노드\t클래스" 줄들) ----
  // 토픽 프레임은 낸 노드를 번호로만 싣는다. 번호는 그 App 이 1 부터 붙이고 다시 쓰지 않으며, 뜻은 처음 쓰기 전과 연결될 때 한 번 알린다.
  //   이름표를 보내는 일은 모두 nodes_mutex 안에서: 번호를 아는 스레드가 이름표보다 먼저 프레임을 보내지 않게
  static constexpr std::size_t kMaxKnownNodes = 16384, kMaxNodeText = 256;  // 상대가 주는 것이라 묶는다 (넘으면 이름 없이 받는다)
  std::mutex nodes_mutex;  // 아래 둘. 이 안에서 peers_mutex 를 잡는다 (거꾸로는 안 된다)
  std::unordered_map<const detail::NodeName*, std::uint32_t> my_nodes;
  std::map<std::pair<std::uint64_t, std::uint32_t>, const detail::NodeName*> other_nodes;  // (App, 번호) →

  static std::string node_line(std::uint64_t app, std::uint32_t number, const detail::NodeName& node) {
    return hex_id(app) + "\t" + std::to_string(number) + "\t" + node.node + "\t" + node.node_class + "\n";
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
      if (tab3 == std::string::npos) continue;
      const std::uint64_t app = std::strtoull(line.c_str(), nullptr, 16);
      const auto number = static_cast<std::uint32_t>(std::strtoul(line.c_str() + tab + 1, nullptr, 10));
      if (app == 0 || app == origin_id || number == 0 || other_nodes.size() >= kMaxKnownNodes || other_nodes.count({app, number}) != 0) continue;
      const auto* node = detail::node_name(line.substr(tab2 + 1, std::min(tab3 - tab2 - 1, kMaxNodeText)), line.substr(tab3 + 1, kMaxNodeText), 4 * kMaxKnownNodes);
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
      if (fields["name"].find('#') != std::string::npos) {
        reject(peer, "App 이름에 '#' 이 들었다 (이름#id 로 고를 수 없다)");
        return;
      }
      const bool remote_auth = fields["auth"] == "1";
      if (peer.token.empty() && remote_auth) {
        reject(peer, peer.inbound ? "상대는 토큰으로 붙으려는데 이 App 에는 토큰이 없다 (network.token_file)"
                                  : "서버가 토큰을 요구하는데 이 서버의 토큰을 주지 않았다 (--token-file · network.servers 의 token_file)");
        return;
      }
      if (!peer.token.empty() && !remote_auth) {
        reject(peer, peer.inbound ? "상대가 토큰 없이 붙으려 한다 (이 App 의 토큰을 알아야 붙는다)" : "이 서버의 토큰을 줬는데 서버에는 토큰이 없다");
        return;
      }
      {
        std::lock_guard<std::mutex> lock(peers_mutex);  // graph_json · peers() 가 이 잠금 안에서 읽는다 (접속하는 순간과 겹치면 깨진 문자열)
        peer.remote_name = fields["name"];
        peer.remote_id = remote_id;
      }
      peer.hello_ok = true;
      peer.remote_packs.store(fields["pack"] == "zstd");
      peer.remote_nonce = fields["nonce"];
      // 토큰 자체는 보내지 않는다: 안다는 것만 보인다. 붙어 온 쪽이 먼저 — 받는 쪽은 아무나 붙어 와 증명 값 (대입해 볼 재료) 을 얻어 가지 못하게 상대의 것이 맞은 뒤에 낸다
      if (!peer.token.empty() && !peer.inbound) send_control(peer, "__auth", proof(peer, false));
      become_ready(peer);
      return;
    }
    if (!peer.hello_ok || peer.token.empty()) {
      reject(peer, "예상하지 못한 인증 응답");
      return;
    }
    if (!srf_engine::hash::equal(text, proof(peer, !peer.inbound))) {
      reject(peer, "토큰이 맞지 않는다");
      return;
    }
    if (peer.inbound) send_control(peer, "__auth", proof(peer, true));
    peer.auth_ok = true;
    become_ready(peer);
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
      if (offset == 0) complain("large " + peer.endpoint + fragment.topic, "'" + queue_topic(fragment.topic) + "' 을 받지 않았다: " + std::to_string(total) + " 바이트가 max_message_size (" + std::to_string(options.max_message_size) + ") 를 넘는다");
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
  void share_new_topics() {
    std::string fresh;
    for (const auto& info : context.topics().topic_info())
      if (told_topics.insert(info.topic).second) fresh += info.topic + "\t" + info.type + "\n";
    if (!fresh.empty()) send_to_others("__discover", fresh, nullptr);
  }

  void send_discover(Peer& peer) {
    // 이 프로세스의 토픽 + 다른 peer 에게서 들은 토픽 (중계하면 그 너머 토픽도 받을 수 있다)
    std::map<std::string, std::string> topics;
    for (const auto& info : context.topics().topic_info()) topics[info.topic] = info.type;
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
    std::map<std::pair<std::string, std::uint64_t>, int> best;  // (토픽, 구독한 App) → 거리
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      for (const auto& topic : subscriptions)
        if (!locked() || about_topic(topic)) best[{topic, origin_id}] = 0;  // 토큰이 있으면 내 구독은 세션 안에서만 알린다 (send_list) — 토큰을 모르는 App 이 보내도 받지 않으니까
    }
    best[{kSessionTopic, origin_id}] = 0;
    if (locked()) best[{kLockedTopic, origin_id}] = 0;
    const auto tells = advertises_to(peer);
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot) {
      if (!other || other.get() == &peer || !other->usable()) continue;
      std::lock_guard<std::mutex> lock(other->subscription_mutex);
      for (const auto& [key, hops] : other->subscription_apps) {
        if (hops + 1 > kMaxHops || !tells(key.first, key.second)) continue;
        const auto found = best.find(key);
        if (found == best.end() || found->second > hops + 1) best[key] = hops + 1;
      }
    }
    std::string text;  // 토픽 \t 거리 \t 구독한 App id (16 진수)
    for (const auto& [key, hops] : best) text += key.first + "\t" + std::to_string(hops) + "\t" + hex_id(key.second) + "\n";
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
    return std::binary_search(subscriptions.begin(), subscriptions.end(), topic);
  }

  // 받은 피어 토픽 · 액션 이벤트 프레임을 그대로 (디코드 · 다시 인코드 없이) 원하는 다른 peer 들에게. latched 면 나중에 붙을 peer 를 위해 둔다
  void forward(const Peer& from, const std::shared_ptr<const Frame>& frame, const QoS& qos) {
    if (!options.relay && !about_topic(frame->topic)) return;  // 중계 안 함: 직접 연결된 쪽끼리만
    const bool any_receiver = relay_filter.empty() || about_topic(frame->topic) || listed(read_origin(*frame).first);  // 아니면 목록의 App 이 구독했을 때만
    if (qos.latched()) {
      const std::size_t keep = qos.depth.value_or(kMaxQueue);
      std::lock_guard<std::mutex> lock(latched_mutex);
      auto& topics = relayed[&from];
      if (topics.size() < kMaxKnownTopics || topics.count(frame->topic) != 0) {
        auto& entries = topics[frame->topic];
        entries.push_back(frame);
        while (entries.size() > keep) entries.pop_front();
      }
    }
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& peer : snapshot) {
      if (!peer || peer.get() == &from || !peer->usable()) continue;
      bool wanted = false;
      {
        std::lock_guard<std::mutex> lock(peer->subscription_mutex);
        if (any_receiver) {
          wanted = !peer->discovered || peer->subscriptions.count(frame->topic) != 0;
        } else {
          for (auto it = peer->subscription_apps.lower_bound({frame->topic, 0}); !wanted && it != peer->subscription_apps.end() && it->first.first == frame->topic; ++it) wanted = listed(it->first.second);
        }
      }
      if (wanted) peer->send(frame, false);  // 중계는 기다리지 않는다: 이 peer 가 느려도 받은 쪽 읽기 스레드 (다른 peer 들) 를 막지 않게 — 큐가 가득이면 버린다
    }
  }

  void update_subscriptions() {
    std::vector<std::string> topics;
    for (const auto& info : context.topics().topic_info()) {
      if (info.subscribers > 0) {
        topics.push_back(info.topic);
        // receive_remap: 로컬 cmd_vel_teleop을 구독해도 peer에게는 cmd_vel을 달라고 해야 한다.
        for (const auto& [remote, local] : options.receive_remap) {
          if (local == info.topic && remote != info.topic) {
            topics.push_back(remote);
          }
        }
      }
    }
    std::sort(topics.begin(), topics.end());
    topics.erase(std::unique(topics.begin(), topics.end()), topics.end());
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      if (topics == subscriptions) {
        return;
      }
      subscriptions = topics;
    }
    if (peer_debug()) {
      system_log(LogLevel::Debug, "srf.net", "subscribe %zu topics: %s", topics.size(),
                   join_lines(topics).c_str());
    }
    propagate_subscriptions();
    send_lists();
  }

  // 요청 · 답의 도장이 덮는 것. 부른 App · 받는 App 은 세션 키가, 답이 어느 요청의 것인지는 번호가 묶는다
  static srf_engine::hash::Sha256 request_digest(const std::string& service, const RpcEnvelope& envelope) {
    return digest_of({"request", service, envelope.request_type, envelope.response_type, view(envelope.payload)});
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

  std::any remote_call(const std::string& service, std::type_index request_type,
                       const void* request, std::type_index response_type, const AppFilter& chosen) {
    // 대상을 안 줬으면 지금 스레드의 대상 (PublishTargetScope — 웹 viz 가 "보는 로봇" 에게 보낼 때) 을 쓴다
    const AppFilter to = chosen.any() ? detail::publish_target() : chosen;
    if (stopping.load()) {
      throw std::runtime_error("PeerNetwork가 종료됐다");
    }
    std::string request_name;
    if (request_type == std::type_index(typeid(SendGoalRequest))) {
      request_name = "srf/action/SendGoalRequest";
    } else if (request_type == std::type_index(typeid(CancelGoalRequest))) {
      request_name = "srf/action/CancelGoalRequest";
    } else {
      const auto name = rpc_type_name(request_type);
      if (!name) {
        throw std::runtime_error("원격 서비스 요청 타입이 등록되지 않았다: " + service);
      }
      request_name = *name;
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

    // 서비스 광고를 보고 대상 peer를 고른다. 아직 광고 전이면 연결된 모두에게 보낸다.
    std::vector<std::shared_ptr<Peer>> all;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      all = peers;
    }
    std::vector<std::shared_ptr<Peer>> targets;
    std::vector<std::shared_ptr<Peer>> unknown;
    for (const auto& peer : all) {
      if (!peer || !peer->usable()) {
        continue;
      }
      bool advertised = false;
      {
        std::lock_guard<std::mutex> lock(peer->services_mutex);
        advertised = !peer->services.empty();
      }
      if (!advertised) unknown.push_back(peer);
    }
    // 광고한 peer 중 가장 가까운 하나에만 (중계로 여러 길이 있어도 한 번만 불린다). 광고 전이면 광고 안 한 모두에게
    //   App 을 골랐으면 그 App 의 것으로만 (target 을 실어 중계하는 App 들도 그쪽으로만 보낸다). 이름으로 골랐는데 아직 광고 전이면 못 찾는다
    refuse_ambiguous(to);
    std::uint64_t target = to.id_digits == 16 ? to.id : 0;
    std::uint64_t server = target;  // 부를 App (알면)
    const auto known = tokens();
    // 같은 이름의 서비스를 여럿이 알리면 토큰을 아는 App 의 것부터: 가까이 있다고 거짓으로 알린 App 에게 가지 않게
    auto [route, owner] = uses_tokens ? service_route(service, nullptr, to, [&](std::uint64_t app) { return !known.of(app).empty(); }) : std::pair<std::shared_ptr<Peer>, std::uint64_t>{};
    if (!route) std::tie(route, owner) = service_route(service, nullptr, to);
    if (route) {
      targets.push_back(std::move(route));
      server = owner;
      if (!to.any()) target = owner;
    } else if (to.any() || target != 0) {
      targets = std::move(unknown);
      if (server == 0 && targets.size() == 1) server = targets.front()->remote_id;
    }
    if (targets.empty()) {
      throw ServiceNotFoundError("no peer serves '" + service + "'" + (to.any() ? "" : " (app " + to_string(to) + ")"));
    }

    const double timeout = options.rpc_timeout_sec > 0.0 ? options.rpc_timeout_sec : 5.0;
    if (server != 0 && !known.of(server).empty()) require_session(server, timeout);
    const std::uint32_t request_id = next_rpc_id.fetch_add(1);
    RpcEnvelope envelope;
    envelope.request_id = request_id;
    envelope.status = kRpcRequest;
    envelope.request_type = request_name;
    envelope.response_type = *response_name;
    envelope.payload = std::move(payload);
    envelope.caller = origin_id;
    PendingRpc waiting;
    if (server != 0 && uses_tokens) {
      if (const auto seal = sessions.seal(server, "call " + service, request_digest(service, envelope))) {
        waiting.server = target = server;  // 도장은 그 App 에게만 맞는다
        waiting.seal = *seal;
        envelope.seal = seal_bytes(*seal);
      }
    }
    envelope.target = target;
    const std::size_t plain_size = envelope.payload.size();  // 상한은 푼 크기로 본다 (받는 쪽도 그렇게 막는다)
    envelope.packed = pack_body(envelope.payload, options.compression_level, options.compression_min_size);
    const auto frame = std::make_shared<const Frame>(Frame{kFrameRpcRequest, service, Kind::Rpc, encode_rpc_envelope(envelope)});
    envelope = {};  // 큰 요청을 두 벌 쥐지 않는다
    if (const std::size_t size = std::max(plain_size, frame->payload.size()); size > options.max_message_size) throw std::runtime_error("service '" + service + "': 요청이 " + std::to_string(size) + " 바이트로 max_message_size (" + std::to_string(options.max_message_size) + ") 를 넘는다");
    waiting.heard = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      rpc_pending[request_id] = std::move(waiting);
    }
    for (const auto& peer : targets) {
      peer->send(frame);
    }

    PendingRpc result;
    {
      std::unique_lock<std::mutex> lock(rpc_mutex);
      PendingRpc& pending = rpc_pending.at(request_id);  // 지우는 것은 이 함수뿐이다
      while (!pending.done) {
        const auto until = pending.heard + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout));
        if (std::chrono::steady_clock::now() >= until) {
          rpc_pending.erase(request_id);
          throw std::runtime_error("service '" + service + "' timeout");
        }
        rpc_cv.wait_until(lock, until);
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

  void rpc_loop() {
    while (true) {
      RpcTask task;
      {
        std::unique_lock<std::mutex> lock(rpc_queue_mutex);
        rpc_queue_cv.wait(lock, [this] { return stopping.load() || !rpc_queue.empty(); });
        if (rpc_queue.empty()) {
          if (stopping.load()) {
            return;
          }
          continue;
        }
        task = std::move(rpc_queue.front());
        rpc_queue.pop_front();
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
        const detail::OriginScope scope(task.caller);  // 핸들러 안의 net::message_origin()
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
    if (t_origin_peer != nullptr && t_origin_topic == topic) {
      return;  // 받은 프레임을 로컬로 다시 발행한 것: 다른 peer 에게는 on_frame 이 받은 그대로 이미 넘겼다 (forward)
    }
    {  // 이 앱이 내는 토픽 (srf app graph — 같은 토픽을 여러 앱이 내는지)
      std::lock_guard<std::mutex> lock(published_mutex);
      if (published.find(topic) == published.end()) published.insert(topic);
    }
    if (type == std::type_index(typeid(ActionEvent))) {
      // 액션 이벤트는 피드백/결과 타입이 action 이름마다 다르다. 코덱이 없으면 로컬 전용.
      //   payload = [QoS 헤더 (KEEP_ALL · origin · seq)][이벤트] — 토픽처럼 구독한 peer 에게만, 중계 · 고리 중복 제거도 같게
      const auto* event = static_cast<const ActionEvent*>(message.get());
      if (event == nullptr) {
        return;
      }
      std::vector<std::shared_ptr<Peer>> snapshot;
      {
        std::lock_guard<std::mutex> lock(peers_mutex);
        snapshot = peers;
      }
      std::vector<std::shared_ptr<Peer>> targets;
      for (const auto& peer : snapshot) {
        if (locked() || !peer || !peer->usable()) continue;  // 토큰이 있으면 확인된 App 에게만 (audience)
        std::lock_guard<std::mutex> lock(peer->subscription_mutex);
        if (!peer->discovered || peer->subscriptions.count(topic) != 0) targets.push_back(peer);
      }
      const auto audience = listeners(topic);
      if (targets.empty() && audience.empty()) {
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
      for (const auto& peer : targets) {
        peer->send(frame);
      }
      deliver(audience, frame);
      return;
    }
    // 피어가 없거나 아무도 이 토픽을 구독하지 않으면 직렬화/복사를 하지 않는다.
    // latched는 나중에 붙을 피어를 위해 캐시해야 하므로 항상 인코딩한다.
    const AppFilter& to = detail::publish_target();
    refuse_ambiguous(to);
    const bool is_latched = qos.latched() && to.any();
    std::vector<std::shared_ptr<Peer>> targets;
    std::set<std::uint64_t> chosen;  // 받을 App 을 적어 보낼 것: 토큰으로 확인된 구독자 + publish(..., to) 면 이 토픽을 구독한 App 중 고른 것 (중계 너머도)
    bool requested = false;  // 원격이 이 토픽을 명시적으로 구독했는지 (코덱 경고용)
    const bool open = !locked() || about_topic(topic);  // 구독 광고만 보고 보내도 되나 (토큰이 있으면 확인된 구독자에게만)
    const auto find_receivers = [&] {
      std::vector<std::shared_ptr<Peer>> snapshot;
      {
        std::lock_guard<std::mutex> lock(peers_mutex);
        snapshot = peers;
      }
      targets.clear();
      chosen = listeners(topic, to);
      requested = !chosen.empty();
      for (const auto& peer : snapshot) {
        if (!open || !peer || !peer->usable()) {
          continue;
        }
        if (!to.any()) {
          std::lock_guard<std::mutex> lock(peer->subscription_mutex);
          if (!peer->discovered && to.matches(peer->remote_id)) chosen.insert(peer->remote_id);
          for (auto it = peer->subscription_apps.lower_bound({topic, 0}); it != peer->subscription_apps.end() && it->first.first == topic; ++it)
            if (to.matches(it->first.second)) chosen.insert(it->first.second), requested = true;
          continue;
        }
        bool subscribed = true;
        {
          std::lock_guard<std::mutex> lock(peer->subscription_mutex);
          const bool explicit_subscription = peer->subscriptions.count(topic) != 0;
          requested = requested || explicit_subscription;
          subscribed = !peer->discovered || explicit_subscription;
        }
        if (subscribed) {
          targets.push_back(peer);
        }
      }
    };
    find_receivers();
    if (targets.empty() && chosen.empty() && !is_latched) {
      return;
    }
    const TopicType* codec = find_topic_type(type);
    if (codec == nullptr) {
      if (!requested) {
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
    frame.topic = topic;
    frame.kind = codec->kind;
    if (!to.any()) {
      // 대상이 있는 명령: 토픽 이름 뒤에 받을 App 들을 싣는다 — 가운데 App 은 그 App 쪽으로만 넘긴다 (다른 로봇에게 되넘기는 길을 막는다)
      RpcWriter body;
      body.deflate_depth = false;
      write_qos(body, qos, origin_id, next_seq.fetch_add(1), context.now(), node_number(delivery));
      codec->encode(body, message.get());
      frame.payload = std::move(body.data);
      if (frame.payload.size() > options.max_message_size) return refuse_large(topic, frame.payload.size(), false);
      deliver(chosen, std::make_shared<const Frame>(std::move(frame)));
      return;
    }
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
      std::lock_guard<std::mutex> lock(latched_mutex);
      auto& entries = latched[topic];
      entries.push_back(shared);
      while (entries.size() > keep) {
        entries.pop_front();
      }
    }
    if (is_latched) find_receivers();  // 싸고 누르는 사이 구독한 쪽: latched 에 두기 전이라 다시 받기 (replay) 로도 못 받았다. 둘 다로 가면 받는 쪽이 하나를 버린다
    for (const auto& peer : targets) peer->send(shared);
    if (!chosen.empty()) deliver(chosen, shared);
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
      if (!qos.latched() && !locally_subscribed(got.topic)) return std::nullopt;
      auto plain = unpack_frame(got, options.max_message_size);
      if (!plain) complain("packed " + hex_id(origin), "'" + tag(origin) + "' 의 '" + got.topic + "' 을 버렸다: 압축을 풀 수 없다 (깨졌거나, 푼 크기가 max_message_size 를 넘는다)");
      return plain;
    };
    auto addressed = read_address(frame.topic);
    if (!addressed) {
      if (!fresh({})) return nullptr;
      auto shared = std::make_shared<const Frame>(std::move(frame));
      forward(peer, shared, qos);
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
    if (!others.empty() && fresh(others)) {
      std::map<std::shared_ptr<Peer>, Address> groups;
      for (const auto& entry : others)
        if (auto route = subscriber_route(topic, entry.first, &peer); route || (route = route_to(entry.first, &peer))) groups[std::move(route)].push_back(entry);
      for (const auto& [route, apps] : groups) {
        Frame out;
        if (!mine && groups.size() == 1) out = std::move(frame);  // 갈라지지 않으면 옮기기만
        else out = frame;
        out.topic = addressed_topic(topic, apps);
        route->send(std::make_shared<const Frame>(std::move(out)), false);
      }
    }
    if (!mine) return nullptr;
    frame.topic = topic;
    if (frame.type == kPeerTopicPacked) {
      auto plain = usable(frame);
      if (!plain) return nullptr;
      frame = std::move(*plain);
    }
    if (!accept(frame, origin, &*mine)) return nullptr;
    if (locked() && !options.receive_from_known_apps && !sessions.vouched(origin)) frame.payload[2] = 0;  // 상대의 토큰으로만 온 값은 남겨 두지 않는다 (나중에, 누구 것인지 적지 않은 구독이 받지 않게)
    if (mine->present()) {
      std::lock_guard<std::mutex> lock(seen_mutex);
      heard.insert(origin);  // 이 App 이 사라지면 남긴 값을 지운다. 중복은 도장의 번호가 막았다
    } else if (!fresh({{origin_id, {}}})) {
      return nullptr;
    }
    return std::make_shared<const Frame>(std::move(frame));
  }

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
      if (envelope->status == kRpcProgress) return rpc_moving(envelope->request_id);
      std::shared_ptr<Peer> relay_to;  // 중계한 요청의 응답: 잠금을 놓은 뒤 요청한 peer 에게 (보내다 기다려도 다른 RPC 를 막지 않게)
      std::uint32_t relay_id = 0;
      if (envelope->packed) {  // 내가 부른 것의 답만 푼다 (잠금 밖에서)
        std::unique_lock<std::mutex> lock(rpc_mutex);
        const bool mine = rpc_pending.count(envelope->request_id) != 0;
        lock.unlock();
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
        // 내 서비스가 아니다 (또는 다른 App 을 골랐다): 닿는 peer 가 있으면 중계 (새 id 로 — 응답을 요청한 peer 에게 되돌린다), 없으면 무시 (광고 전 broadcast 요청)
        if (envelope->hops >= kMaxHops) return;  // 고리에서 도는 요청 (광고가 아직 맞춰지는 중)
        const AppFilter to = envelope->target != 0 ? app_id(envelope->target) : AppFilter{};
        const auto route = service_route(frame.topic, &peer, to, [&](std::uint64_t owner) { return relays(frame.topic, envelope->caller, owner); }).first;
        if (!route) {
          if (envelope->target != 0 && service_route(frame.topic, &peer, to).first)
            send_rpc_error(peer.shared_from_this(), envelope->request_id, envelope->request_type, "'" + context.name() + "' 이 이 두 App 사이를 중계하지 않는다 (relay · relay_filter)");
          return;
        }
        ++envelope->hops;
        const std::uint32_t id = next_rpc_id.fetch_add(1);
        {
          std::lock_guard<std::mutex> lock(rpc_mutex);
          rpc_relayed[id] = RelayedRpc{peer.shared_from_this(), envelope->request_id, relay_deadline()};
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
      if (uses_tokens) {
        const Trust trust = sessions.check(envelope->caller, "call " + frame.topic, request_digest(frame.topic, *envelope), task.seal);
        if (trust == Trust::None ? locked() || task.seal.present() : locked() && trust != Trust::Mine) {
          complain("call " + hex_id(envelope->caller), "'" + tag(envelope->caller) + "' 의 '" + frame.topic + "' 호출을 거절했다: 이 App 의 토큰으로 확인되지 않았다");
          send_rpc_error(peer.shared_from_this(), envelope->request_id, envelope->request_type,
                         "'" + options.name + "' 은 토큰이 있는 App 이다 — 이 App 의 토큰을 준다 (" + kGiveToken + ")");
          return;
        }
      }
      task.peer = peer.shared_from_this();
      task.request_id = envelope->request_id;
      task.service = frame.topic;
      task.request_type = envelope->request_type;
      task.payload = std::move(envelope->payload);
      task.caller = envelope->caller;
      {
        std::lock_guard<std::mutex> lock(rpc_queue_mutex);
        if (rpc_queue.size() >= 256) {
          rpc_queue.pop_front();  // RPC 폭주 시 오래된 요청을 버린다
        }
        rpc_queue.push_back(std::move(task));
      }
      rpc_queue_cv.notify_one();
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
          if (id == 0 || app_name(id) == name || (uses_tokens && sessions.has(id))) continue;  // 세션이 선 App 의 이름은 가운데서 바꾸지 못한다
          detail::remember_app(id, name);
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
      } else if (frame.topic == "__discover_request") {
        send_discover(peer);  // 상대가 최신 토픽 목록을 달라고 했다
      } else if (frame.topic == "__services") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        std::map<std::pair<std::string, std::uint64_t>, int> services;
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          const std::size_t tab2 = tab == std::string::npos ? tab : line.find('\t', tab + 1);
          if (line.empty() || tab2 == std::string::npos) continue;
          services[{line.substr(0, tab), std::strtoull(line.c_str() + tab2 + 1, nullptr, 16)}] = std::atoi(line.c_str() + tab + 1);
        }
        {
          std::lock_guard<std::mutex> lock(peer.services_mutex);
          if (services == peer.services) return;
          peer.services = std::move(services);
        }
        advertise_services();  // 이 peer 로 닿는 서비스가 바뀌었다: 다른 peer 들에게 이어 알린다
        relay_filter_changed();
      } else if (frame.topic == "__subscribe") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        std::set<std::string> requested;
        std::map<std::pair<std::string, std::uint64_t>, int> apps;
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          const std::size_t tab2 = tab == std::string::npos ? tab : line.find('\t', tab + 1);
          if (tab == 0 || tab2 == std::string::npos) continue;
          const std::uint64_t app = std::strtoull(line.c_str() + tab2 + 1, nullptr, 16);
          if (app == origin_id) continue;  // 고리를 돌아온 내 구독
          const std::string topic = line.substr(0, tab);
          requested.insert(topic);
          apps[{topic, app}] = std::atoi(line.c_str() + tab + 1);
        }
        std::set<std::string> added;
        std::vector<std::pair<std::string, std::uint64_t>> added_apps;  // relay_filter 가 있으면: 토픽은 전에 있었어도 새로 받을 수 있게 된 App
        {
          std::lock_guard<std::mutex> lock(peer.subscription_mutex);
          for (const auto& topic : requested) {
            if (peer.subscriptions.count(topic) == 0) {
              added.insert(topic);
            }
          }
          for (const auto& [key, hops] : apps)
            if (added.count(key.first) != 0 || (!relay_filter.empty() && peer.subscription_apps.count(key) == 0)) added_apps.push_back(key);
          peer.subscriptions = std::move(requested);
          peer.subscription_apps = std::move(apps);
        }
        if (peer_debug()) {
          system_log(LogLevel::Debug, "srf.net", "got __subscribe: %s", text.c_str());
        }
        std::vector<std::shared_ptr<const Frame>> replay;  // 잠금 밖에서 보낸다 (보내다 기다리면 다른 peer 의 forward 가 latched_mutex 에 막힌다)
        {
          std::lock_guard<std::mutex> lock(latched_mutex);
          for (const auto& topic : added) {
            const auto found = latched.find(topic);
            if (found != latched.end() && (!locked() || about_topic(topic))) replay.insert(replay.end(), found->second.begin(), found->second.end());
          }
          std::set<const Frame*> sent;  // 같은 프레임은 이 토픽을 구독한 App 이 여럿이어도 한 번
          for (const auto& [topic, app] : added_apps) {
            for (const auto& [origin, topics] : relayed) {
              if (origin == &peer) continue;  // 보낸 쪽에 되돌려 보내지 않는다
              const auto from = topics.find(topic);
              if (from == topics.end()) continue;
              for (const auto& entry : from->second)
                if (relays_topic(topic, read_origin(*entry).first, app) && sent.insert(entry.get()).second) replay.push_back(entry);
            }
          }
        }
        for (const auto& entry : replay)
          if (!expired(*entry)) peer.send(entry);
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
    if (!shared || (!qos.latched() && !locally_subscribed(shared->topic))) {
      return;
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
    std::string topic = shared->topic;
    if (const auto remapped = options.receive_remap.find(topic);
        remapped != options.receive_remap.end()) {
      topic = remapped->second;
    }
    ReceiveGuard guard(&peer, topic, origin, seq, node_from(origin, read_node(*shared)));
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

void Peer::push_locked(std::shared_ptr<const Frame> frame) {
  if (counts(*frame)) queued_bytes += frame->payload.size();
  if (queue_keep(*frame) > 0) {
    ++queued_per_topic[keep_key(*frame)];
  }
  auto in_bulk = bulk_per_topic.find(queue_topic(frame->topic));
  const std::size_t threshold = owner.options.fragment_threshold > 0 ? std::min(owner.options.fragment_threshold, kAlwaysFragment) : kAlwaysFragment;
  const bool names = frame->type == kPeerControl && frame->topic == "__nodes";  // 커도 앞 줄로: 뒤따르는 작은 토픽이 이름표를 앞지르지 않게
  // RPC 는 저마다 번호가 있어 차례가 없다: 큰 답 하나가 작은 답들을 세우지 않게 작은 것은 늘 앞 줄로
  if (!names && (frame->payload.size() > threshold || (!is_rpc(*frame) && in_bulk != bulk_per_topic.end()))) {
    ++bulk_per_topic[queue_topic(frame->topic)];
    bulk.push_back(std::move(frame));
  } else {
    queue.push_back(std::move(frame));
  }
}

void Peer::finished_locked(const Frame& frame) {
  if (counts(frame)) queued_bytes -= frame.payload.size();
  if (queue_keep(frame) > 0) {
    if (auto count = queued_per_topic.find(keep_key(frame)); count != queued_per_topic.end() && --count->second == 0) {
      queued_per_topic.erase(count);
    }
  }
}

void Peer::erase_locked(std::deque<std::shared_ptr<const Frame>>& from,
                        std::deque<std::shared_ptr<const Frame>>::iterator it) {
  finished_locked(**it);
  if (&from == &bulk) {
    if (auto count = bulk_per_topic.find(queue_topic((*it)->topic)); count != bulk_per_topic.end() && --count->second == 0) {
      bulk_per_topic.erase(count);
    }
  }
  from.erase(it);
}

void Peer::send(std::shared_ptr<const Frame> frame, bool wait) {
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
      if (!plain) return owner.complain("packed " + owner.hex_id(read_origin(*frame).first), "'" + queue_topic(frame->topic) + "' 을 " + endpoint + " 에 넘기지 못했다: 압축을 풀 수 없다 (깨졌다)");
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
      if (!why.empty()) peer.owner.complain("lost " + peer.endpoint + topic, "'" + queue_topic(topic) + "' 을 " + peer.endpoint + " 에 보내지 못하고 버렸다: " + why);
    }
  } say{*this, {}, {}};
  const auto lose_locked = [&](const Frame& gone, const char* why) {
    ++dropped, ++lost;
    say.topic = gone.topic, say.why = why;
  };
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    if (!alive.load()) {
      return;
    }
    if (frame->payload.size() > owner.options.max_message_size) {  // 중계 · RPC (이 App 의 토픽은 발행할 때 보았다)
      lose_locked(*frame, "max_message_size 를 넘는다");
      return;
    }
    if (must_arrive(*frame) && (sending == frame || std::find(bulk.begin(), bulk.end(), frame) != bulk.end())) return;  // 구독과 발행이 겹쳐 같은 것이 두 길로 왔다
    const std::size_t keep = queue_keep(*frame);
    // 보내고 있던 옛 지도: 새 것이 왔으면 나머지를 보내지 않는다 (받는 쪽은 새 것이 오면 모으던 것을 버린다)
    if (sending != nullptr && must_arrive(*frame) && queue_keep(*sending) > 0 && keep_key(*sending) == keep_key(*frame) &&
        queued_per_topic[keep_key(*frame)] >= keep && replaced.insert(keep_key(*frame)).second) {
      finished_locked(*sending);
      if (auto count = bulk_per_topic.find(queue_topic(sending->topic)); count != bulk_per_topic.end() && --count->second == 0) bulk_per_topic.erase(count);
      sending.reset();
      ++dropped;
    }
    // KEEP_LAST: 아직 안 나간 같은 토픽 프레임이 발행자 depth만큼 있으면 가장 오래된 것을 버린다.
    if (keep > 0) {
      const auto key = keep_key(*frame);
      const auto count = queued_per_topic.find(key);
      if (count != queued_per_topic.end() && count->second >= keep) {
        auto& lane = bulk_per_topic.count(queue_topic(frame->topic)) != 0 ? bulk : queue;
        const auto oldest = std::find_if(lane.begin(), lane.end(), [&](const auto& queued) {
          return (queued->type == kPeerTopic || queued->type == kPeerTopicPacked) && keep_key(*queued) == key;
        });
        if (oldest != lane.end()) {
          erase_locked(lane, oldest);
          ++dropped;
        }
      }
    }
    if (full_locked() && !must_arrive(*frame)) {
      // 버릴 수 있는 프레임(KEEP_LAST 토픽, latched 는 빼고)을 오래된 것부터 버린다.
      const auto droppable = [](const auto& queued) { return queue_keep(*queued) > 0 && !must_arrive(*queued); };
      auto victim = std::find_if(bulk.begin(), bulk.end(), droppable);  // 큰 것부터 버린다
      auto* lane = &bulk;
      if (victim == bulk.end()) {
        victim = std::find_if(queue.begin(), queue.end(), droppable);
        lane = &queue;
      }
      if (victim != lane->end()) {
        lose_locked(**victim, "상대가 느려 보내기 큐가 가득하다");
        erase_locked(*lane, victim);
      } else if (keep > 0 || !wait) {
        lose_locked(*frame, "상대가 느려 보내기 큐가 가득하다");  // 큐가 버릴 수 없는 프레임으로만 찼다: 새 KEEP_LAST 프레임 · 기다리지 않는 (중계) 프레임을 버린다
        return;
      } else if (!space_cv.wait_for(lock, kBackpressureTimeout, [&] { return !alive.load() || !full_locked(); })) {
        // ROS의 reliable KEEP_ALL처럼 발행자를 기다리게 했지만 상대가 너무 느리다.
        lose_locked(*frame, "상대가 느려 보내기 큐가 가득하다 (자리를 기다렸다)");
        return;
      }
      if (!alive.load()) {
        return;
      }
    }
    tx_bytes.fetch_add(frame->payload.size() + frame->topic.size(), std::memory_order_relaxed);
    const auto now = std::chrono::steady_clock::now();
    if (!has_work_locked() && !writing && frame->payload.size() <= kDirectWriteMax &&
        now - last_direct_write >= kDirectWriteGap) {
      writing = true;
      last_direct_write = now;
      lock.unlock();
      std::vector<std::uint8_t> rest;
      const TryWrite result = try_write_frame(fd, frame, rest);
      lock.lock();
      writing = false;
      if (result == TryWrite::Error) {
        lock.unlock();
        close();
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

void Peer::read_loop() {
  FrameReader reader(fd);
  Frame frame;
  while (alive.load()) {
    if (!reader.read(frame, ready.load() ? kMaxFrame : kMaxHandshakeFrame)) {
      break;
    }
    rx_bytes.fetch_add(frame.payload.size() + frame.topic.size(), std::memory_order_relaxed);
    owner.on_frame(*this, frame);
  }
  if (!inbound && alive.load() && hello_ok && !ready.load() && !token.empty()) {  // 이쪽 증명을 본 뒤 끊었다
    system_log(LogLevel::Error, "srf.net", "%s 가 이쪽의 토큰을 받지 않고 끊었다 — 그 App 의 토큰 파일인지 본다 (--token-file · network.servers 의 token_file)", endpoint.c_str());
  }
  close();
  owner.retire(shared_from_this());
}

void Peer::write_loop() {
  std::vector<std::shared_ptr<const Frame>> batch;
  std::vector<std::uint8_t> rest;
  batch.reserve(kWriteBatch);
  while (alive.load()) {
    batch.clear();
    std::shared_ptr<const Frame> fragment_of;
    std::size_t fragment_offset = 0;
    std::size_t fragment_size = 0;
    std::uint32_t fragment_id = 0;
    std::vector<std::shared_ptr<const Frame>> moving;  // 가고 있거나 그 뒤에서 기다리는 큰 RPC: 기다리는 쪽에 알린다
    {
      std::unique_lock<std::mutex> lock(queue_mutex);
      queue_cv.wait(lock, [this] { return !alive.load() || (has_work_locked() && !writing); });
      if (!alive.load()) {
        return;
      }
      rest = std::move(pending);
      pending.clear();
      // 작은 프레임은 쌓인 만큼 한 번에.
      while (!queue.empty() && batch.size() < kWriteBatch) {
        batch.push_back(queue.front());
        queue.pop_front();
        finished_locked(*batch.back());
      }
      // 큰 프레임은 이번 차례에 조각 하나만.
      if (sending == nullptr && !bulk.empty()) {
        sending = bulk.front();
        bulk.pop_front();
        sending_offset = 0;
        sending_id = next_fragment_id++;
      }
      if (sending != nullptr) {
        fragment_of = sending;
        fragment_offset = sending_offset;
        fragment_size = std::min(kFragmentSize, sending->payload.size() - sending_offset);
        fragment_id = sending_id;
        if (const auto now = std::chrono::steady_clock::now(); now - told_progress > kProgressEvery) {
          told_progress = now;
          if (is_rpc(*sending)) moving.push_back(sending);
          for (const auto& waiting : bulk) if (is_rpc(*waiting)) moving.push_back(waiting);
        }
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
    }
    space_cv.notify_all();
    const bool ok = write_bytes(fd, rest) && (batch.empty() || write_frames(fd, batch)) &&
                    (fragment_of == nullptr ||
                     write_fragment(fd, kPeerFragment, *fragment_of, fragment_id, fragment_offset, fragment_size));
    {
      std::lock_guard<std::mutex> lock(queue_mutex);
      writing = false;
    }
    if (!ok) {
      close();
      return;
    }
    for (const auto& rpc : moving) {
      if (rpc->type == kFrameRpcRequest) owner.rpc_moving(rpc_id(*rpc));
      else send(rpc_progress(rpc_id(*rpc)), false);
    }
  }
}

std::string read_token_file(const std::string& path) {
  std::ifstream file(path);
  std::stringstream content;
  if (!file || !(content << file.rdbuf())) throw std::runtime_error("토큰 파일을 읽지 못했다 (없거나 비었거나 권한이 없다): " + path);
  std::string token = content.str();
  while (!token.empty() && std::isspace(static_cast<unsigned char>(token.back()))) token.pop_back();
  if (token.empty()) throw std::runtime_error("토큰 파일이 비었다: " + path);
  if (token.find_first_of("\r\n") != std::string::npos) throw std::runtime_error("토큰 파일은 한 줄이어야 한다: " + path);
  if (token.size() < kMinTokenLength) throw std::runtime_error("토큰이 너무 짧다 (" + std::to_string(kMinTokenLength) + " 글자 이상 — openssl rand -hex 32 > 파일): " + path);
  struct stat info {};
  if (::stat(path.c_str(), &info) == 0 && (info.st_mode & (S_IRGRP | S_IROTH)) != 0) {
    system_log(LogLevel::Warn, "srf.net", "토큰 파일을 다른 사용자도 읽을 수 있다: %s (chmod 600 으로 막는다)", path.c_str());
  }
  return token;
}

std::string token_argument(const Args& args, std::string_view option) {
  if (args.flag("--token") || args.value("--token")) throw std::invalid_argument("--token 은 없앴다 (값이 ps 와 셸 기록에 보인다) — 토큰을 파일에 두고 --token-file FILE 로 준다");
  const auto path = args.value(option);
  return path ? read_token_file(*path) : std::string();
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
    peer.host = ::inet_ntoa(from.sin_addr);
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

std::uint16_t PeerNetwork::port() const { return impl_ ? impl_->bound_port : 0; }

std::vector<std::string> PeerNetwork::peer_endpoints() const {
  return impl_ ? impl_->peer_endpoints() : std::vector<std::string>{};
}

std::vector<PeerInfo> PeerNetwork::peers() const { return impl_ ? impl_->peers_info() : std::vector<PeerInfo>{}; }

std::vector<ClockOffset> PeerNetwork::clocks() const { return impl_ ? impl_->clock_offsets() : std::vector<ClockOffset>{}; }

std::string to_string(const ClockOffset& clock) {
  if (clock.simulated) return "시뮬 시간";
  const auto text = [](double seconds, bool sign) {
    const double size = std::abs(seconds);
    char out[32];
    if (size >= 1.0) std::snprintf(out, sizeof(out), sign ? "%+.2f s" : "%.2f s", seconds);
    else std::snprintf(out, sizeof(out), size >= 0.01 ? (sign ? "%+.0f ms" : "%.0f ms") : (sign ? "%+.1f ms" : "%.1f ms"), seconds * 1e3);
    return std::string(out);
  };
  return text(clock.offset, true) + " (±" + text(std::max(clock.uncertainty, 1e-4), false) + ")";  // 0.0 이라고 적지 않는다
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

bool PeerNetwork::receiving() { return t_origin_peer != nullptr; }

std::uint64_t PeerNetwork::duplicates_dropped() const { return impl_ ? impl_->duplicates.load() : 0; }

std::uint64_t PeerNetwork::origin_id() const { return impl_ ? impl_->origin_id : 0; }

}  // namespace srf_engine::net
