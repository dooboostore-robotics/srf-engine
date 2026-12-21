#include "srf_engine/util/hash.hpp"
#include "srf_engine/net/net_peer.hpp"

#include "srf_engine/log/log.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <zlib.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <random>
#include <mutex>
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
#include "srf_engine/log/log.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/rpc_codec.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/util/json.hpp"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace srf_engine::net {

namespace {

// 피어 토픽 프레임. payload = [u16 depth (0 = KEEP_ALL)][u8 durability][u64 origin][u32 seq][메시지].
//   depth·durability: 발행자의 QoS를 그대로 실어 보내, 받는 쪽이 토픽 이름으로 QoS를 추측하지 않게 한다.
//   origin·seq: 처음 발행한 프로세스(PeerNetwork)의 무작위 ID와 그 안의 순번. 받은 토픽은 다른 피어에게
//     중계되므로(사슬·별 구성에서 전체로 퍼진다) 고리(A–B–C–A)에서 같은 메시지가 계속 돌 수 있다 →
//     이미 본 (origin, seq)와 자기 origin 이 되돌아온 것은 버린다. 중계할 때는 원래 origin·seq 를 그대로.
constexpr std::uint8_t kPeerTopic = kFramePeerTopic;
constexpr std::uint8_t kPeerTopicPacked = kFramePeerTopicPacked;
constexpr std::uint8_t kPackZlib = 1;  // 압축 방식 번호 (프레임마다 1 바이트). 새 방식은 번호를 더하고 pack_name · pack_frame · unpack_frame 에 넣는다

// hello 의 pack 목록 · 설정 이름 ↔ 방식 번호
std::uint8_t pack_id(const std::string& name) { return name == "zlib" ? kPackZlib : 0; }
constexpr std::size_t kQosHeaderSize = 15;
constexpr std::size_t kSeenPerOrigin = 4096;  // origin 마다 기억하는 최근 순번 수 (그보다 늦게 도는 중복은 없다고 본다)
constexpr std::uint8_t kPeerControl = kFramePeerControl;
// 피어 프로토콜 버전. 프레임 형식이 바뀌면 올린다. 다르면 연결 직후 분명한 오류와 함께 끊는다.
// (1: 버전 없던 시절, 2: QoS 헤더 + hello/토큰 핸드셰이크)
// v3: 토큰 인증을 HMAC-SHA256(토큰, nonce) + 상수 시간 비교로 (v2: SHA-256(토큰+nonce), 문자열 비교)
// v4: 피어 토픽에 origin·seq (중계 고리에서 중복·무한 순환을 막는다)
// v5: 중계 — 구독을 다른 peer 에게 이어 알리고 (A ← B ← C 에서 C 의 구독이 A 까지), 서비스 광고에 거리, 액션 이벤트에 origin·seq
// v6: 토큰 응답에 역할 (accept/connect — 같은 nonce 를 되돌려 보내는 반사 공격 막기), 구독 광고에 거리, RPC 봉투에 거친 수
// v8: __links (App 연결 지도 — 닿지 않게 된 App 의 latched 값 지우기), latched · KEEP_LAST 를 App 마다
constexpr int kPeerProtocolVersion = 8;
constexpr int kMaxHops = 8;  // 이보다 먼 구독 · 서비스는 광고하지 않고, RPC 는 이만큼 넘게 중계하지 않는다 (고리에서 사라진 것이 계속 돌지 않게)
constexpr std::size_t kMaxPendingPerHost = 4;  // 한 주소에서 핸드셰이크 중인 연결 상한 (한 곳이 전체 상한을 다 쥐지 않게)
constexpr auto kSeenIdle = std::chrono::seconds(60);
constexpr std::size_t kMaxKnownApps = 4096;  // 이름표 상한 (인증된 peer 라도 끝없이 늘리지 못하게)
constexpr const char* kGraphServicePrefix = "srf/apps/";  // + 앱 id (16 진수, 이름은 겹칠 수 있다) — srf graph 가 부르는 App 몫 (전부)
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
  ReceiveGuard(const void* peer, std::string topic, std::uint64_t origin = 0, std::uint32_t seq = 0)
      : previous_peer(t_origin_peer), previous_topic(t_origin_topic), previous_id(detail::receiving_origin()), previous_seq(t_origin_seq) {
    t_origin_peer = peer;
    t_origin_topic = std::move(topic);
    detail::receiving_origin() = origin;
    t_origin_seq = seq;
  }
  ~ReceiveGuard() {
    t_origin_peer = previous_peer;
    t_origin_topic = previous_topic;
    detail::receiving_origin() = previous_id;
    t_origin_seq = previous_seq;
  }
  const void* previous_peer;
  std::string previous_topic;
  std::uint64_t previous_id;
  std::uint32_t previous_seq;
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

void write_qos(RpcWriter& writer, QoS qos, std::uint64_t origin, std::uint32_t seq) {
  const std::size_t depth = qos.depth.value_or(0);
  writer.u16(static_cast<std::uint16_t>(depth > 0xFFFFu ? 0xFFFFu : depth));
  writer.u8(qos.latched() ? 1U : 0U);
  writer.u32(static_cast<std::uint32_t>(origin & 0xFFFFFFFFu));
  writer.u32(static_cast<std::uint32_t>(origin >> 32));
  writer.u32(seq);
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
  return QoS{depth == 0 ? std::nullopt : std::optional<std::size_t>(depth),
             latched ? Durability::TransientLocal : Durability::Volatile};
}

// 토픽 본문 압축: payload = [QoS 헤더 (그대로)] [u8 방식] [u8 옵션 개수 n] [(u8 키, u8 값) × n] [u32 원래 본문 크기] [압축한 본문].
//   옵션 = 그 방식이 쓴 값들 (방식마다 키가 다르다; 모르는 키는 받는 쪽이 건너뛴다). zlib: 1 = 레벨, 2 = 전략, 3 = 메모리 레벨 — 풀 때는 필요 없지만 싣는다 (측정 · 진단 · 다음 방식이 풀 때 필요한 값을 위한 자리).
//   헤더를 그대로 두는 것은 보내기 큐 (queue_keep) · 중계 (origin · seq) 가 압축을 풀지 않고 헤더를 읽기 때문이다. 작아지지 않으면 원래 프레임을 돌려준다.
struct PackOptions {
  int level = 5, strategy = 0, mem_level = 8;
  std::size_t min_size = 1024;
};

std::shared_ptr<const Frame> pack_frame(const std::shared_ptr<const Frame>& frame, std::uint8_t algorithm, const PackOptions& options) {
  const std::size_t min_size = options.min_size;
  if (algorithm != kPackZlib || frame->type != kPeerTopic || frame->payload.size() < kQosHeaderSize + std::max<std::size_t>(min_size, 1)) {
    return frame;
  }
  const std::size_t body = frame->payload.size() - kQosHeaderSize;
  constexpr std::size_t kZlibOptions = 3;
  const std::size_t head = kQosHeaderSize + 2 + 2 * kZlibOptions + 4;  // QoS + 방식 + 옵션 개수 + 옵션 쌍들 + 원래 크기
  z_stream stream{};
  if (deflateInit2(&stream, options.level, Z_DEFLATED, 15, options.mem_level, options.strategy) != Z_OK) return frame;
  uLongf size = deflateBound(&stream, static_cast<uLong>(body));
  Frame out;
  out.type = kPeerTopicPacked;
  out.topic = frame->topic;
  out.kind = frame->kind;
  out.payload.resize(head + size);
  std::copy(frame->payload.begin(), frame->payload.begin() + kQosHeaderSize, out.payload.begin());
  out.payload[kQosHeaderSize] = algorithm;
  out.payload[kQosHeaderSize + 1] = kZlibOptions;
  std::size_t at = kQosHeaderSize + 2;
  for (const auto& [key, value] : {std::pair{1, options.level}, {2, options.strategy}, {3, options.mem_level}}) {
    out.payload[at++] = static_cast<std::uint8_t>(key), out.payload[at++] = static_cast<std::uint8_t>(value);
  }
  for (int i = 0; i < 4; ++i) out.payload[at++] = static_cast<std::uint8_t>(body >> (8 * i));
  stream.next_in = const_cast<Bytef*>(frame->payload.data() + kQosHeaderSize);  // zlib 의 입력은 const 가 아니다 (읽기만 한다)
  stream.avail_in = static_cast<uInt>(body);
  stream.next_out = out.payload.data() + head;
  stream.avail_out = static_cast<uInt>(size);
  const int done = deflate(&stream, Z_FINISH);
  size = stream.total_out;
  deflateEnd(&stream);
  if (done != Z_STREAM_END || head - kQosHeaderSize + size >= body) return frame;
  out.payload.resize(head + size);
  return std::make_shared<const Frame>(std::move(out));
}

// pack_frame 의 반대: 원래 프레임으로 되돌린다. 방식을 모르거나 크기 · zlib 체크섬이 맞지 않으면 false (깨진 본문을 구독자에게 주지 않는다).
bool unpack_frame(Frame& frame) {
  if (frame.payload.size() < kQosHeaderSize + 2 || frame.payload[kQosHeaderSize] != kPackZlib) return false;
  const std::size_t options = frame.payload[kQosHeaderSize + 1];  // 옵션 쌍의 개수 (zlib 은 풀 때 안 쓴다 — 건너뛴다)
  const std::size_t head = kQosHeaderSize + 2 + 2 * options + 4;
  if (frame.payload.size() < head) return false;
  std::size_t raw = 0;
  for (int i = 0; i < 4; ++i) raw |= static_cast<std::size_t>(frame.payload[head - 4 + static_cast<std::size_t>(i)]) << (8 * i);
  if (raw > kMaxFrame) return false;
  std::vector<std::uint8_t> out(kQosHeaderSize + raw);
  std::copy(frame.payload.begin(), frame.payload.begin() + kQosHeaderSize, out.begin());
  uLongf size = static_cast<uLongf>(raw);
  if (uncompress(out.data() + kQosHeaderSize, &size, frame.payload.data() + head, static_cast<uLong>(frame.payload.size() - head)) != Z_OK || size != raw) {
    return false;
  }
  frame.payload = std::move(out);
  frame.type = kPeerTopic;
  return true;
}

// 보내기 큐에 같은 토픽을 몇 개까지 둘지 = 발행자 depth (KEEP_LAST). 0이면 제한 없음.
std::size_t queue_keep(const Frame& frame) {
  if ((frame.type != kPeerTopic && frame.type != kPeerTopicPacked) || frame.payload.size() < kQosHeaderSize) {
    return 0;
  }
  return static_cast<std::size_t>(frame.payload[0]) | (static_cast<std::size_t>(frame.payload[1]) << 8);
}

// KEEP_LAST 를 세는 열쇠 = 토픽 + 낸 App (origin, 헤더는 압축해도 그대로): 중계하는 App 이 여러 로봇의 같은 latched 토픽 (slam_status …) 을
//   한 큐에 넣어도 서로 밀어내지 않게 — 토픽만 보면 나중에 붙은 App 이 로봇 하나 것만 받았다
std::string keep_key(const Frame& frame) { return frame.topic + '\0' + std::to_string(read_origin(frame).first); }

}  // namespace

struct Peer : public std::enable_shared_from_this<Peer> {
  Peer(PeerNetwork::Impl& owner_value, int fd_value, std::string endpoint_value)
      : owner(owner_value), fd(fd_value), endpoint(std::move(endpoint_value)) {}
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
  std::size_t queued_bytes = 0;
  std::unordered_map<std::string, std::size_t> queued_per_topic;  // KEEP_LAST 대기 프레임 수 (keep_key: 토픽 + 낸 App)
  std::uint64_t dropped = 0;
  std::atomic<std::uint64_t> tx_bytes{0};  // 보내려고 큐에 넣은 바이트 (뒤에 KEEP_LAST 로 밀려 버린 것도 셈 — dropped 참고) — srf graph
  std::atomic<std::uint64_t> rx_bytes{0};  // 받은 바이트
  // srf/apps: 2 초마다 잰다 (reap 스레드가 쓰고 아무 스레드나 읽는다). rtt 는 데이터와 같은 큐를 탄다 — 밀려 있으면 그만큼 크다
  std::atomic<double> rtt_ms{-1.0};       // 왕복 지연 (EWMA, -1 = 아직 모름)
  std::atomic<double> rtt_last_ms{-1.0};  // 마지막 한 번
  std::atomic<double> tx_rate{0.0}, rx_rate{0.0};  // 바이트/초 (지난 구간)
  std::uint64_t tx_seen = 0, rx_seen = 0;           // 지난 구간 끝의 누적 (reap 스레드만)
  bool warned_backpressure = false;
  bool warned_oversize = false;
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
  std::map<std::string, int> subscription_hops;    // 같은 것 + 거리 (0 = 그 peer 안의 구독자) — 다른 peer 에게 이어 알릴 때
  std::string advertised_subscriptions;  // 이 peer 에게 마지막으로 보낸 __subscribe (subscription_mutex) — 바뀔 때만 다시 보낸다
  std::mutex services_mutex;
  std::map<std::pair<std::string, std::uint64_t>, int> services;   // 이 peer 로 닿는 (서비스, 주인 App id) → 거리 (0 = 그 peer 의 것, 1 = 그 peer 가 중계)
  std::string advertised_services;       // 이 peer 에게 마지막으로 보낸 __services (services_mutex)
  bool discovered = false;

  // 핸드셰이크 (읽기 스레드만 쓴다). ready가 되기 전에는 토픽·구독·서비스를 주고받지 않는다.
  std::atomic<bool> ready{false};
  std::string nonce = srf_engine::hash::random_hex(16);  // 이쪽이 보낸 챌린지 (128 비트, 스레드가 뜨기 전에 정한다)
  bool inbound = false;     // 상대가 붙어 왔다 (accept) — 토큰 응답의 역할
  bool hello_ok = false;    // 상대 hello를 받았고 버전이 맞다
  std::atomic<unsigned> remote_packs{0};  // 상대가 풀 수 있는 압축 방식 (비트 = 방식 번호, hello 의 pack=zlib,…)
  bool auth_ok = false;     // 상대가 토큰을 안다 (토큰을 쓸 때)
  // 상대 App (hello 로 받는다, ready 전에 쓰고 ready 뒤에는 읽기만)
  std::string remote_name;
  std::uint64_t remote_id = 0;
  const std::chrono::steady_clock::time_point created = std::chrono::steady_clock::now();
  [[nodiscard]] bool usable() const { return alive.load() && ready.load(); }
};

struct PeerNetwork::Impl {
  Impl(Context& context_value, PeerNetworkOptions options_value)
      : context(context_value), options(std::move(options_value)) {}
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
  std::atomic<std::uint32_t> next_seq{1};
  std::mutex seen_mutex;
  struct Seen {
    std::unordered_set<std::uint32_t> set;
    std::deque<std::uint32_t> order;
    std::chrono::steady_clock::time_point last;
  };
  std::unordered_map<std::uint64_t, Seen> seen;
  std::unordered_set<std::uint64_t> heard;  // 프레임을 받은 적 있는 App 들 (seen_mutex) — 닿지 않게 되면 그 App 이 남긴 값을 지운다
  std::atomic<std::uint64_t> duplicates{0};
  // 처음 보는 (origin, seq) 면 기억하고 true. 이미 봤거나 내가 발행한 것이 되돌아왔으면 false.
  bool first_time(std::uint64_t origin, std::uint32_t seq) {
    if (origin == origin_id) return false;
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
    bool done = false;
    bool ok = false;
    std::string response_type;
    std::vector<std::uint8_t> payload;
    std::string error;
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

  // srf graph 한 앱 몫: 앱 · 직접 연결 (방향 · 바이트 · 큐) · 내는 토픽 · 구독 · 서비스 (full=false: srf/apps 토픽 — 목록들 빼고)
  std::string graph_json(bool full = true) {
    Json out = Json::object();
    out["app"] = options.name;
    out["id"] = hex_id(origin_id);
    out["protocol"] = kPeerProtocolVersion;
    out["listen"] = options.listen_enabled() ? static_cast<int>(bound_port) : 0;
    out["token"] = !options.token.empty();
    Json servers = Json::array();
    for (const auto& server : options.servers) servers.push(server);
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
        }
        links.push(link);
      }
    }
    out["links"] = links;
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
    publish_hook_id = context.topics().add_publish_hook([this](const std::string& topic, std::type_index type,
                                             const std::shared_ptr<const void>& message, QoS qos) {
      on_publish(topic, type, message, qos);
    });
    context.topics().set_subscription_hook([this] { update_subscriptions(); });
    update_subscriptions();
    context.services().set_remote_call(
        [this](const std::string& name, std::type_index request_type, const void* request,
               std::type_index response_type, const AppFilter& to) {
          return remote_call(name, request_type, request, response_type, to);
        });
    context.services().set_change_hook([this] { advertise_services(); });
    rpc_worker = std::thread([this] { rpc_loop(); });
    // srf graph: 앱마다 자기 연결 · 토픽 · 서비스를 알려 주는 서비스. 이름에 앱 id — 앱마다 다르다 (중계로 어느 앱에서든 다 부를 수 있다)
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
        system_log(LogLevel::Info, "srf.net", "UDP %u로 위치를 알린다 (srf discover로 보인다, 끄려면 announce=false)",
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
      auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(::inet_ntoa(address.sin_addr), ntohs(address.sin_port)));
      peer->inbound = true;
      add_peer(peer);
      peer->start();
      send_hello(*peer);
    }
  }

  void connect_loop(std::string text) {
    std::string host;
    std::uint16_t port = 9000;
    if (!parse_endpoint(text, host, port)) {
      system_log(LogLevel::Error, "srf.net", "잘못된 peer 주소: %s", text.c_str());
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
      auto peer = std::make_shared<Peer>(*this, fd, endpoint_text(host, port));
      add_peer(peer);
      peer->start();
      send_hello(*peer);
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
        if (now - last_apps >= kAppsEvery && !stopping.load()) {
          measure_links(std::chrono::duration<double>(now - last_apps).count());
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

  // 서비스가 닿는 peer 중 가장 가까운 하나와 그 주인 App (except 는 빼고 — 요청을 보낸 쪽으로 되돌리지 않는다, to: 이 App 의 것만)
  std::pair<std::shared_ptr<Peer>, std::uint64_t> service_route(const std::string& service, const Peer* except,
                                                                const AppFilter& to = {}) {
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
        if (it->second < best_hops && to.matches(it->first.second)) best = peer, best_owner = it->first.second, best_hops = it->second;
    }
    return {best, best_owner};
  }

  // 연결마다 지난 구간의 속도를 정하고 ping 을 보낸다 (pong 이 오면 on_frame 이 rtt 를 적는다)
  void measure_links(double seconds) {
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    for (const auto& peer : snapshot) {
      if (!peer || !peer->usable()) continue;
      const std::uint64_t tx = peer->tx_bytes.load(std::memory_order_relaxed), rx = peer->rx_bytes.load(std::memory_order_relaxed);
      if (seconds > 0.0 && seconds < 3600.0 && (peer->tx_seen | peer->rx_seen) != 0) {
        peer->tx_rate = static_cast<double>(tx - peer->tx_seen) / seconds;
        peer->rx_rate = static_cast<double>(rx - peer->rx_seen) / seconds;
      }
      peer->tx_seen = tx;
      peer->rx_seen = rx;
      send_control(*peer, "__ping", std::to_string(now_ns));
    }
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
                               "\nport=" + std::to_string(bound_port) + "\nauth=" + (options.token.empty() ? "0" : "1");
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
                     "\nauth=" + (options.token.empty() ? "0" : "1") + "\nname=" + options.name +
                     "\nid=" + std::to_string(origin_id) + "\npack=" + (options.compression_level > 0 ? "zlib" : "none"));  // none = 압축을 안 쓴다: 상대도 이쪽에는 평문으로 보낸다
  }

  static std::string auth_role(bool accepted) { return accepted ? "accept\n" : "connect\n"; }

  void reject(Peer& peer, const std::string& reason) {
    system_log(LogLevel::Error, "srf.net", "%s 연결 거절: %s", peer.endpoint.c_str(), reason.c_str());
    peer.close();
  }

  void become_ready(Peer& peer) {
    if (!peer.hello_ok || (!options.token.empty() && !peer.auth_ok) || peer.ready.load()) {
      return;
    }
    peer.ready = true;
    detail::remember_app(peer.remote_id, peer.remote_name);  // 인증이 끝난 뒤에만 (인증 전 hello 로 이름표를 덮거나 늘리지 못하게)
    system_log(LogLevel::Info, "srf.net", "%s 연결됨%s", peer.endpoint.c_str(),
               options.token.empty() ? "" : " (토큰 인증)");
    send_discover(peer);
    send_subscribe(peer, true);
    send_services(peer, true);
    // 이름표: 아는 App 이름을 모두 주고, 새로 붙은 이 peer 의 이름은 다른 peer 들에게 (중계로 온 먼 App 도 이름으로 거를 수 있게)
    std::string apps;
    for (const auto& [id, name] : detail::known_apps()) apps += hex_id(id) + "\t" + name + "\n";
    send_control(peer, "__apps", apps);
    share_apps(hex_id(peer.remote_id) + "\t" + peer.remote_name + "\n", &peer);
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
    std::vector<std::uint64_t> gone;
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
      for (auto it = links.begin(); it != links.end();) it = reached.count(it->first) ? std::next(it) : links.erase(it);
    }
    {
      std::lock_guard<std::mutex> lock(seen_mutex);
      for (auto it = heard.begin(); it != heard.end();) {
        if (reached.count(*it) != 0) {
          ++it;
          continue;
        }
        gone.push_back(*it);
        seen.erase(*it);  // 다시 붙어 다시 보내는 latched (같은 seq) 를 중복으로 버리지 않게
        it = heard.erase(it);
      }
    }
    for (const auto id : gone) context.topics().forget_origin(id);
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
  std::shared_ptr<const Frame> packed(const std::shared_ptr<const Frame>& frame, std::uint8_t algorithm) {
    if (frame->type != kPeerTopic) return frame;
    {
      std::lock_guard<std::mutex> lock(pack_mutex);
      if (pack_source == frame) return pack_result;
    }
    auto result = pack_frame(frame, algorithm, {options.compression_level, options.compression_strategy, options.compression_mem_level, options.compression_min_size});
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
      const bool remote_auth = fields["auth"] == "1";
      if (options.token.empty() && remote_auth) {
        reject(peer, "상대가 토큰을 요구한다 (이쪽도 같은 토큰을 설정하라)");
        return;
      }
      if (!options.token.empty() && !remote_auth) {
        reject(peer, "상대에 토큰이 설정되어 있지 않다");
        return;
      }
      {
        std::lock_guard<std::mutex> lock(peers_mutex);  // graph_json · peers() 가 이 잠금 안에서 읽는다 (접속하는 순간과 겹치면 깨진 문자열)
        peer.remote_name = fields["name"];
        peer.remote_id = remote_id;
      }
      peer.hello_ok = true;
      unsigned packs = 0;  // "zlib,…": 상대가 풀 수 있는 방식들 (모르는 이름은 무시)
      for (const auto& name : split(fields["pack"], ',')) {
        if (const auto id = pack_id(name); id != 0) packs |= 1u << id;
      }
      peer.remote_packs.store(packs);
      if (!options.token.empty()) {
        // 토큰 자체는 보내지 않는다: HMAC-SHA256(토큰, 역할 + 상대 nonce)로 안다는 것만 보인다. 역할을 넣어, 우리 nonce 를 다른 연결의
        //   hello 로 보내 받은 응답을 그대로 되돌려 인증하는 반사 공격이 안 된다 (받는 쪽은 반대 역할로 맞춰 본다)
        send_control(peer, "__auth", srf_engine::hash::hex(srf_engine::hash::hmac_sha256(options.token, auth_role(peer.inbound) + fields["nonce"])));
      }
      become_ready(peer);
      return;
    }
    if (!peer.hello_ok || options.token.empty()) {
      reject(peer, "예상하지 못한 인증 응답");
      return;
    }
    if (!srf_engine::hash::equal(text, srf_engine::hash::hex(srf_engine::hash::hmac_sha256(options.token, auth_role(!peer.inbound) + peer.nonce)))) {
      reject(peer, "토큰이 맞지 않는다");
      return;
    }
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
    if (total > kMaxFrame) {
      return;
    }
    if (offset == 0) {
      if (fragment.payload[12] == kPeerFragment) return;  // 조각 안의 조각: 되부름으로 스택 · 메모리를 먹는다
      peer.assembling.clear();  // 보내는 쪽은 큰 프레임을 한 번에 하나만 조각낸다: 앞의 것은 끝났거나 버려졌다 (새 id 로 4 MiB 씩 잡아 두지 못하게)
      Peer::Assembly assembly;
      assembly.frame.type = fragment.payload[12];
      assembly.frame.topic = fragment.topic;
      assembly.frame.kind = fragment.kind;
      assembly.frame.payload.reserve(total);
      assembly.total = total;
      peer.assembling[id] = std::move(assembly);
    }
    const auto found = peer.assembling.find(id);
    if (found == peer.assembling.end() || found->second.frame.payload.size() != offset) {
      peer.assembling.erase(id);  // 순서가 어긋났다: 버린다
      return;
    }
    auto& payload = found->second.frame.payload;
    payload.insert(payload.end(), fragment.payload.begin() + 13, fragment.payload.end());
    if (payload.size() >= found->second.total) {
      Frame complete = std::move(found->second.frame);
      peer.assembling.erase(found);
      on_frame(peer, complete);
    }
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
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot) {
      if (!other || other.get() == &peer || !other->usable()) continue;
      std::lock_guard<std::mutex> lock(other->services_mutex);
      for (const auto& [key, hops] : other->services) {
        if (hops + 1 > kMaxHops) continue;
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
    std::map<std::string, int> best;
    {
      std::lock_guard<std::mutex> lock(subscriptions_mutex);
      for (const auto& topic : subscriptions) best[topic] = 0;
    }
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    for (const auto& other : snapshot) {
      if (!options.relay) break;  // 다른 peer 의 구독을 이 peer 에게 이어 알리지 않는다
      if (!other || other.get() == &peer || !other->usable()) continue;
      std::lock_guard<std::mutex> lock(other->subscription_mutex);
      for (const auto& [topic, hops] : other->subscription_hops) {
        if (hops + 1 > kMaxHops) continue;
        const auto found = best.find(topic);
        if (found == best.end() || found->second > hops + 1) best[topic] = hops + 1;
      }
    }
    std::string text;
    for (const auto& [topic, hops] : best) text += topic + "\t" + std::to_string(hops) + "\n";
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

  // 이 프로세스 안에 이 토픽 구독자가 있나 (받은 프레임을 디코드할지)
  bool locally_subscribed(const std::string& topic) {
    std::lock_guard<std::mutex> lock(subscriptions_mutex);
    return std::binary_search(subscriptions.begin(), subscriptions.end(), topic);
  }

  // 받은 피어 토픽 · 액션 이벤트 프레임을 그대로 (디코드 · 다시 인코드 없이) 원하는 다른 peer 들에게. latched 면 나중에 붙을 peer 를 위해 둔다
  void forward(const Peer& from, const std::shared_ptr<const Frame>& frame, const QoS& qos) {
    if (!options.relay) return;  // 중계 안 함: 직접 연결된 쪽끼리만
    if (qos.latched()) {
      const std::size_t keep = qos.depth.value_or(kMaxQueue);
      std::lock_guard<std::mutex> lock(latched_mutex);
      auto& entries = relayed[&from][frame->topic];
      entries.push_back(frame);
      while (entries.size() > keep) entries.pop_front();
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
        wanted = !peer->discovered || peer->subscriptions.count(frame->topic) != 0;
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
  }

  void send_rpc_error(const std::shared_ptr<Peer>& peer, std::uint32_t request_id,
                      const std::string& request_type, const std::string& error) {
    if (!peer || !peer->usable()) {
      return;
    }
    RpcEnvelope response;
    response.request_id = request_id;
    response.status = kRpcError;
    response.request_type = request_type;
    response.error = error;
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
    std::uint64_t target = to.id;
    if (auto [route, owner] = service_route(service, nullptr, to); route) {
      targets.push_back(std::move(route));
      if (!to.any()) target = owner;
    } else if (to.name.empty()) {
      targets = std::move(unknown);
    }
    if (targets.empty()) {
      throw ServiceNotFoundError("no peer serves '" + service + "'" + (to.any() ? "" : " (app " + (to.name.empty() ? hex_id(to.id) : to.name) + ")"));
    }

    const std::uint32_t request_id = next_rpc_id.fetch_add(1);
    {
      std::lock_guard<std::mutex> lock(rpc_mutex);
      rpc_pending[request_id] = PendingRpc{};
    }
    RpcEnvelope envelope;
    envelope.request_id = request_id;
    envelope.status = kRpcRequest;
    envelope.request_type = request_name;
    envelope.response_type = *response_name;
    envelope.payload = std::move(payload);
    envelope.target = target;
    Frame frame;
    frame.type = kFrameRpcRequest;
    frame.topic = service;
    frame.kind = Kind::Rpc;
    frame.payload = encode_rpc_envelope(envelope);
    for (const auto& peer : targets) {
      peer->send(frame);
    }

    const double timeout = options.rpc_timeout_sec > 0.0 ? options.rpc_timeout_sec : 5.0;
    PendingRpc result;
    {
      std::unique_lock<std::mutex> lock(rpc_mutex);
      auto it = rpc_pending.find(request_id);
      if (!rpc_cv.wait_for(lock, std::chrono::duration<double>(timeout), [&] {
            return it == rpc_pending.end() || it->second.done;
          })) {
        rpc_pending.erase(request_id);
        throw std::runtime_error("service '" + service + "' timeout");
      }
      if (it == rpc_pending.end()) {
        throw std::runtime_error("service '" + service + "' 취소됨");
      }
      result = std::move(it->second);
      rpc_pending.erase(it);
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
                       "service request type mismatch: " + task.service);
        continue;
      }
      const auto response_name = rpc_type_name(types->second);
      if (!response_name || !rpc_type_registered(types->second)) {
        send_rpc_error(task.peer, task.request_id, task.request_type,
                       "service response type is not registered: " + task.service);
        continue;
      }
      std::vector<std::uint8_t> payload;
      try {
        const detail::OriginScope scope(task.peer->remote_id);  // 핸들러 안의 net::message_origin()
        payload = context.services().invoke_encoded(
            task.service, request, [](std::type_index type, const void* value) {
              return encode_rpc_value(type, value);
            });
      } catch (const std::exception& error) {
        send_rpc_error(task.peer, task.request_id, task.request_type, error.what());
        continue;
      }
      if (payload.empty() && *response_name != "std_msgs/Empty") {
        send_rpc_error(task.peer, task.request_id, task.request_type,
                       "service response encoding failed: " + task.service);
        continue;
      }
      RpcEnvelope envelope;
      envelope.request_id = task.request_id;
      envelope.status = kRpcOk;
      envelope.request_type = task.request_type;
      envelope.response_type = *response_name;
      envelope.payload = payload;
      Frame frame;
      frame.type = kFrameRpcResponse;
      frame.kind = Kind::Rpc;
      frame.payload = encode_rpc_envelope(envelope);
      if (task.peer) {
        task.peer->send(frame);
      }
    }
  }

  void on_publish(const std::string& topic, std::type_index type,
                  const std::shared_ptr<const void>& message, QoS qos) {
    if (stopping.load()) {
      return;
    }
    if (t_origin_peer != nullptr && t_origin_topic == topic) {
      return;  // 받은 프레임을 로컬로 다시 발행한 것: 다른 peer 에게는 on_frame 이 받은 그대로 이미 넘겼다 (forward)
    }
    {  // 이 앱이 내는 토픽 (srf graph — 같은 토픽을 여러 앱이 내는지)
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
        if (!peer || !peer->usable()) continue;
        std::lock_guard<std::mutex> lock(peer->subscription_mutex);
        if (!peer->discovered || peer->subscriptions.count(topic) != 0) targets.push_back(peer);
      }
      if (targets.empty()) {
        return;
      }
      const std::vector<std::uint8_t> body = encode_action_event(topic, *event);
      if (body.empty()) {
        return;
      }
      RpcWriter writer;
      write_qos(writer, QOS_KEEP_ALL, origin_id, next_seq.fetch_add(1));
      writer.data.insert(writer.data.end(), body.begin(), body.end());
      auto frame = std::make_shared<const Frame>(Frame{kFrameActionEvent, topic, Kind::Rpc, std::move(writer.data)});
      for (const auto& peer : targets) {
        peer->send(frame);
      }
      return;
    }
    // 피어가 없거나 아무도 이 토픽을 구독하지 않으면 직렬화/복사를 하지 않는다.
    // latched는 나중에 붙을 피어를 위해 캐시해야 하므로 항상 인코딩한다.
    const AppFilter& to = detail::publish_target();
    const bool is_latched = qos.latched() && to.any();
    std::vector<std::shared_ptr<Peer>> snapshot;
    {
      std::lock_guard<std::mutex> lock(peers_mutex);
      snapshot = peers;
    }
    std::vector<std::shared_ptr<Peer>> targets;
    targets.reserve(snapshot.size());
    bool requested = false;  // 원격이 이 토픽을 명시적으로 구독했는지 (코덱 경고용)
    for (const auto& peer : snapshot) {
      if (!peer || !peer->usable()) {
        continue;
      }
      if (!to.any() && !(to.id != 0 ? peer->remote_id == to.id : peer->remote_name == to.name)) {
        continue;  // publish(..., to): 고른 App 이 아니다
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
    if (targets.empty() && !is_latched) {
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
    RpcWriter writer;
    write_qos(writer, qos, origin_id, next_seq.fetch_add(1));  // 중계는 on_frame 이 받은 프레임 그대로 (원래 origin · seq)
    codec->encode(writer, message.get());
    frame.payload = std::move(writer.data);
    auto shared = std::make_shared<const Frame>(std::move(frame));
    if (is_latched) {
      const std::size_t keep = qos.depth.value_or(kMaxQueue);
      std::lock_guard<std::mutex> lock(latched_mutex);
      auto& entries = latched[topic];
      entries.push_back(shared);
      while (entries.size() > keep) {
        entries.pop_front();
      }
    }
    for (const auto& peer : targets) {
      if (to.any()) {
        peer->send(shared);
        continue;
      }
      // 대상이 있는 명령: 토픽 이름 뒤에 받을 App 의 id 를 싣는다 — 받는 쪽이 내 것이 아니면 버리고 중계도 하지 않는다 (viz 가 다른 로봇에게 되넘기는 길을 막는다)
      Frame addressed = *shared;
      addressed.topic += '\0' + hex_id(peer->remote_id);
      peer->send(std::make_shared<const Frame>(std::move(addressed)));
    }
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
    if (frame.type == kPeerTopicPacked && !unpack_frame(frame)) {
      reject(peer, "압축된 토픽을 풀 수 없다 (크기 · 체크섬이 맞지 않는다)");
      return;
    }
    if (frame.type == kFrameRpcResponse) {
      auto envelope = decode_rpc_envelope(frame.payload);
      if (!envelope) {
        return;
      }
      std::shared_ptr<Peer> relay_to;  // 중계한 요청의 응답: 잠금을 놓은 뒤 요청한 peer 에게 (보내다 기다려도 다른 RPC 를 막지 않게)
      std::uint32_t relay_id = 0;
      {
        std::lock_guard<std::mutex> lock(rpc_mutex);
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
        Frame out;
        out.type = kFrameRpcResponse;
        out.kind = Kind::Rpc;
        out.payload = encode_rpc_envelope(*envelope);
        relay_to->send(out);
      }
      return;
    }
    if (frame.type == kFrameRpcRequest) {
      auto envelope = decode_rpc_envelope(frame.payload);
      if (!envelope || envelope->status != kRpcRequest) {
        return;
      }
      const bool mine = (envelope->target == 0 || envelope->target == origin_id) && context.services().service_types(frame.topic);
      if (!mine) {
        // 내 서비스가 아니다 (또는 다른 App 을 골랐다): 닿는 peer 가 있으면 중계 (새 id 로 — 응답을 요청한 peer 에게 되돌린다), 없으면 무시 (광고 전 broadcast 요청)
        if (envelope->hops >= kMaxHops) return;  // 고리에서 도는 요청 (광고가 아직 맞춰지는 중)
        const auto route = service_route(frame.topic, &peer, envelope->target != 0 ? app_id(envelope->target) : AppFilter{}).first;
        if (!route) return;
        ++envelope->hops;
        const std::uint32_t id = next_rpc_id.fetch_add(1);
        const double timeout = options.rpc_timeout_sec > 0.0 ? options.rpc_timeout_sec : 5.0;
        {
          std::lock_guard<std::mutex> lock(rpc_mutex);
          rpc_relayed[id] = RelayedRpc{peer.shared_from_this(), envelope->request_id,
                                       std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                                              std::chrono::duration<double>(std::max(60.0, 2.0 * timeout)))};
        }
        envelope->request_id = id;
        Frame out;
        out.type = kFrameRpcRequest;
        out.topic = frame.topic;
        out.kind = Kind::Rpc;
        out.payload = encode_rpc_envelope(*envelope);
        route->send(out);
        return;
      }
      RpcTask task;
      task.peer = peer.shared_from_this();
      task.request_id = envelope->request_id;
      task.service = frame.topic;
      task.request_type = envelope->request_type;
      task.payload = envelope->payload;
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
      if (!first_time(origin, seq)) {
        duplicates.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      const auto shared = std::make_shared<const Frame>(std::move(frame));
      forward(peer, shared, QOS_KEEP_ALL);
      if (!locally_subscribed(shared->topic)) return;
      const auto event = decode_action_event(shared->topic, shared->payload.data() + kQosHeaderSize, shared->payload.size() - kQosHeaderSize);
      if (!event) {
        return;
      }
      ReceiveGuard guard(&peer, shared->topic, origin, seq);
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
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          if (tab == 0 || tab == std::string::npos) continue;
          std::lock_guard<std::mutex> lock(latched_mutex);
          remote_topics[line.substr(0, tab)] = line.substr(tab + 1);
        }
      } else if (frame.topic == "__ping") {
        send_control(peer, "__pong", std::string(frame.payload.begin(), frame.payload.end()));  // 받은 그대로 돌려준다
      } else if (frame.topic == "__pong") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        const long long sent = std::atoll(text.c_str());
        const long long now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (sent > 0 && now_ns >= sent && now_ns - sent < 60'000'000'000LL) {  // 내가 보낸 시각 (같은 steady 시계) — 이상한 값은 버린다
          const double rtt = static_cast<double>(now_ns - sent) / 1e6;
          const double previous = peer.rtt_ms.load();
          peer.rtt_last_ms = rtt;
          peer.rtt_ms = previous < 0.0 ? rtt : previous * 0.7 + rtt * 0.3;
        }
      } else if (frame.topic == "__apps") {
        // 새로 안 이름만 기억하고 다른 peer 들에게 잇는다 (이미 아는 것은 멈춘다 — 고리에서도 끝난다)
        std::string fresh;
        std::size_t known = detail::known_apps().size();
        for (const auto& line : split_lines(std::string(frame.payload.begin(), frame.payload.end()))) {
          const std::size_t tab = line.find('\t');
          if (tab == std::string::npos || known >= kMaxKnownApps) continue;
          const std::uint64_t id = std::strtoull(line.c_str(), nullptr, 16);
          const std::string name = line.substr(tab + 1);
          if (id == 0 || app_name(id) == name) continue;
          detail::remember_app(id, name);
          ++known;
          fresh += line + "\n";
        }
        if (!fresh.empty()) share_apps(fresh, &peer);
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
      } else if (frame.topic == "__subscribe") {
        const std::string text(frame.payload.begin(), frame.payload.end());
        std::set<std::string> requested;
        std::map<std::string, int> hops;
        for (const auto& line : split_lines(text)) {
          const std::size_t tab = line.find('\t');
          if (tab == 0 || tab == std::string::npos) continue;
          const std::string topic = line.substr(0, tab);
          requested.insert(topic);
          hops[topic] = std::atoi(line.c_str() + tab + 1);
        }
        std::set<std::string> added;
        {
          std::lock_guard<std::mutex> lock(peer.subscription_mutex);
          for (const auto& topic : requested) {
            if (peer.subscriptions.count(topic) == 0) {
              added.insert(topic);
            }
          }
          peer.subscriptions = std::move(requested);
          peer.subscription_hops = std::move(hops);
        }
        if (peer_debug()) {
          system_log(LogLevel::Debug, "srf.net", "got __subscribe: %s", text.c_str());
        }
        std::vector<std::shared_ptr<const Frame>> replay;  // 잠금 밖에서 보낸다 (보내다 기다리면 다른 peer 의 forward 가 latched_mutex 에 막힌다)
        {
          std::lock_guard<std::mutex> lock(latched_mutex);
          for (const auto& topic : added) {
            const auto found = latched.find(topic);
            if (found != latched.end()) replay.insert(replay.end(), found->second.begin(), found->second.end());
            for (const auto& [origin, topics] : relayed) {
              if (origin == &peer) continue;  // 보낸 쪽에 되돌려 보내지 않는다
              const auto from = topics.find(topic);
              if (from != topics.end()) replay.insert(replay.end(), from->second.begin(), from->second.end());
            }
          }
        }
        for (const auto& entry : replay) peer.send(entry);
        propagate_subscriptions();  // 이 peer 의 구독을 다른 peer 들에게 이어 알린다 (바뀐 쪽에만 나간다)
      }
      return;
    }
    if (frame.type != kPeerTopic || frame.payload.size() < kQosHeaderSize) {
      return;
    }
    bool addressed = false;  // "토픽\0id": 그 id 의 App 만 받는다. 내 것이 아니면 버린다
    if (const auto nul = frame.topic.find('\0'); nul != std::string::npos) {
      if (frame.topic.compare(nul + 1, std::string::npos, hex_id(origin_id)) != 0) return;
      frame.topic.resize(nul);
      addressed = true;
    }
    // 고리로 돌아 다시 온 것·내가 보낸 것이 되돌아온 것은 버린다 (다른 길로 먼저 받았다)
    {
      const auto [origin, seq] = read_origin(frame);
      if (!first_time(origin, seq)) {
        duplicates.fetch_add(1, std::memory_order_relaxed);
        return;
      }
    }
    // 받은 그대로 원하는 다른 peer 들에게 (payload 를 옮겨 복사 · 다시 인코드 없음), 이 프로세스에 구독자가 있을 때만 디코드.
    //   latched 는 늘 디코드 (로컬 토픽에 남겨 나중에 생기는 구독자가 받게 — 드물고 작다)
    const QoS qos = read_qos(frame);
    const auto [origin, seq] = read_origin(frame);
    const auto shared = std::make_shared<const Frame>(std::move(frame));
    if (!addressed) forward(peer, shared, qos);  // 특정 App 에게 온 것은 더 넘기지 않는다
    if (!qos.latched() && !locally_subscribed(shared->topic)) {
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
    ReceiveGuard guard(&peer, topic, origin, seq);
    try {
      codec->publish(context.topics(), topic, message, qos);
    } catch (const std::exception&) {  // 같은 이름을 다른 타입으로 쓰는 프로세스 · 종료 중: 그 메시지만 버린다 (읽기 스레드가 죽으면 프로세스가 죽는다)
    }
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
  queued_bytes += frame->payload.size();
  if (queue_keep(*frame) > 0) {
    ++queued_per_topic[keep_key(*frame)];
  }
  auto in_bulk = bulk_per_topic.find(frame->topic);
  const std::size_t threshold = owner.options.fragment_threshold;
  if ((threshold > 0 && frame->payload.size() > threshold) || in_bulk != bulk_per_topic.end()) {
    ++bulk_per_topic[frame->topic];
    bulk.push_back(std::move(frame));
  } else {
    queue.push_back(std::move(frame));
  }
}

void Peer::finished_locked(const Frame& frame) {
  queued_bytes -= frame.payload.size();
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
    if (auto count = bulk_per_topic.find((*it)->topic); count != bulk_per_topic.end() && --count->second == 0) {
      bulk_per_topic.erase(count);
    }
  }
  from.erase(it);
}

void Peer::send(std::shared_ptr<const Frame> frame, bool wait) {
  if (!frame || !alive.load()) {
    return;
  }
  if (owner.options.compression_level > 0) {
    const std::uint8_t algorithm = pack_id(owner.options.compression);
    if (algorithm != 0 && (remote_packs.load() & (1u << algorithm)) != 0) frame = owner.packed(frame, algorithm);
  }
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    if (!alive.load()) {
      return;
    }
    if (4 + frame->topic.size() + frame->payload.size() > kMaxFrame) {
      // 쓰기까지 가면 연결이 닫히고, latched 면 다시 붙을 때마다 또 닫힌다: 이 프레임만 버린다
      ++dropped;
      if (!warned_oversize) {
        warned_oversize = true;
        system_log(LogLevel::Warn, "srf.net", "%s: %s 프레임이 %zu 바이트 — 한 프레임 상한 (%u) 을 넘어 버린다", endpoint.c_str(),
                   frame->topic.c_str(), frame->payload.size(), kMaxFrame);
      }
      return;
    }
    const std::size_t keep = queue_keep(*frame);
    // KEEP_LAST: 아직 안 나간 같은 토픽 프레임이 발행자 depth만큼 있으면 가장 오래된 것을 버린다.
    if (keep > 0) {
      const auto key = keep_key(*frame);
      const auto count = queued_per_topic.find(key);
      if (count != queued_per_topic.end() && count->second >= keep) {
        auto& lane = bulk_per_topic.count(frame->topic) != 0 ? bulk : queue;
        const auto oldest = std::find_if(lane.begin(), lane.end(), [&](const auto& queued) {
          return (queued->type == kPeerTopic || queued->type == kPeerTopicPacked) && keep_key(*queued) == key;
        });
        if (oldest != lane.end()) {
          erase_locked(lane, oldest);
          ++dropped;
        }
      }
    }
    if (full_locked()) {
      // 버릴 수 있는 프레임(KEEP_LAST 토픽)을 오래된 것부터 버린다.
      const auto droppable = [](const auto& queued) { return queue_keep(*queued) > 0; };
      auto victim = std::find_if(bulk.begin(), bulk.end(), droppable);  // 큰 것부터 버린다
      auto* lane = &bulk;
      if (victim == bulk.end()) {
        victim = std::find_if(queue.begin(), queue.end(), droppable);
        lane = &queue;
      }
      if (victim != lane->end()) {
        erase_locked(*lane, victim);
        ++dropped;
      } else if (keep > 0 || !wait) {
        ++dropped;  // 큐가 버릴 수 없는 프레임으로만 찼다: 새 KEEP_LAST 프레임 · 기다리지 않는 (중계) 프레임을 버린다
        return;
      } else if (!space_cv.wait_for(lock, kBackpressureTimeout, [&] { return !alive.load() || !full_locked(); })) {
        // ROS의 reliable KEEP_ALL처럼 발행자를 기다리게 했지만 상대가 너무 느리다.
        ++dropped;
        if (!warned_backpressure) {
          warned_backpressure = true;
          system_log(LogLevel::Warn, "srf.net", "%s 보내기 큐가 가득 차 KEEP_ALL 프레임을 버린다", endpoint.c_str());
        }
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
        sending_offset += fragment_size;
        if (sending_offset >= sending->payload.size()) {
          finished_locked(*sending);
          if (auto count = bulk_per_topic.find(sending->topic); count != bulk_per_topic.end() && --count->second == 0) {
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
    }
    // 같은 앱을 브로드캐스트와 loopback으로 두 번 받는다: 이름+포트로 합치고, loopback보다 실제 주소를 남긴다.
    auto same = std::find_if(found.begin(), found.end(),
                             [&](const DiscoveredPeer& p) { return p.name == peer.name && p.port == peer.port; });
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

bool PeerNetwork::receiving() { return t_origin_peer != nullptr; }

std::uint64_t PeerNetwork::duplicates_dropped() const { return impl_ ? impl_->duplicates.load() : 0; }

std::uint64_t PeerNetwork::origin_id() const { return impl_ ? impl_->origin_id : 0; }

}  // namespace srf_engine::net
