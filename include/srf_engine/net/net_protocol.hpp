#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace srf_engine::net {

// TCP 프레임 프로토콜. 로봇 서버/PC 클라이언트/웹 게이트웨이가 같은 정의를 쓴다.
//   [u32 length][body]
//   body = [u8 type][u16 topic_len][topic][u8 kind][payload]
// 프레임 타입 번호는 모두 여기서만 정한다 (겹치면 조용히 잘못 해석된다).
constexpr std::uint8_t kFrameTopic = 1;         // 웹 게이트웨이 → 브라우저 토픽
constexpr std::uint8_t kFramePublish = 2;       // 브라우저 → 웹 게이트웨이 명령
constexpr std::uint8_t kFramePeerTopic = 3;     // 피어 토픽 (QoS 헤더 포함)
constexpr std::uint8_t kFramePeerControl = 4;   // 피어 제어 (hello, auth, discover, subscribe, services)
constexpr std::uint8_t kFrameRpcRequest = 5;
constexpr std::uint8_t kFrameRpcResponse = 6;
constexpr std::uint8_t kFrameActionEvent = 7;
constexpr std::uint8_t kFramePeerFragment = 8;  // 큰 프레임의 조각
constexpr std::uint8_t kFramePeerTopicPacked = 9;  // 피어 토픽의 본문을 압축한 것 (QoS 헤더는 그대로, src/net/pack.hpp) — 받는 쪽이 kFramePeerTopic 으로 되돌린다
constexpr std::uint8_t kFrameSession = 10;  // 목록 (clients) 이 있는 App 과의 세션 (열기 · 구독 목록) — 가운데 App 은 받는 App 쪽으로 넘기기만 한다
constexpr std::uint32_t kMaxFrame = 32u * 1024u * 1024u;  // 연결 위의 프레임 하나. 이보다 큰 메시지는 조각으로 간다 (net_peer.cpp)
constexpr std::uint32_t kMaxMessage = 512u * 1024u * 1024u;  // 메시지 하나 (조각을 모은 것 · 압축을 푼 것). 연결마다의 상한은 PeerNetworkOptions::max_message_size

enum class Kind : std::uint8_t {
  Twist = 1,
  String = 2,
  TF = 3,
  Scan = 4,
  Imu = 5,
  Odometry = 6,
  JointState = 7,
  Grid = 8,
  Path = 9,
  Diagnostics = 10,
  Log = 11,
  Pose = 12,
  PoseCov = 13,
  Empty = 14,
  Bool = 15,
  Rpc = 16,
  Image = 17,
  ParameterEvent = 18,
  MapMarkers = 19,
  DiagnosticStatus = 20,
  PointCloud = 21,
  NavSatFix = 22,
  CameraInfo = 23,
  Mesh = 24,
  ServiceEvent = 25,
  TransitionEvent = 26,
  Joy = 27,
  JoyFeedback = 28,
  BatteryState = 29,
  Audio = 30,
  // 1~63은 SRF 예약. 사용자 타입은 64~255 (register_topic_type).
};

struct Frame {
  std::uint8_t type = kFramePublish;
  std::string topic;
  Kind kind = Kind::String;
  std::vector<std::uint8_t> payload;
};

// length prefix 없는 body. 웹소켓으로 브라우저에 넘기는 단위와 같다.
[[nodiscard]] std::vector<std::uint8_t> encode_body(const Frame& frame);
[[nodiscard]] std::optional<Frame> decode_body(const std::vector<std::uint8_t>& body);

// length prefix 포함. TCP 소켓에 그대로 쓰는 단위다.
[[nodiscard]] std::vector<std::uint8_t> encode_frame(const Frame& frame);

class CipherState;  // src/net/noise.hpp

// 암호 연결 (cipher 를 준 쓰기 · 읽기): 프레임이 이어진 바이트 줄기를 기록으로 잘라 감싼다 — [u16 크기][암호문 + 꼬리표 16]. 프레임의 꼴은 그대로다.
//   번호가 기록마다 하나씩 늘므로, 한 연결에 쓰는 것은 한 번에 한 스레드뿐이어야 하고 암호화한 것은 그 차례대로 다 보내야 한다.
inline constexpr std::size_t kMaxRecord = 65535 - 16;  // 기록 하나의 맨글 (Noise 의 메시지 상한)

// 쌓인 프레임을 sendmsg 한 번에 보낸다 (헤더만 모으고 페이로드는 복사하지 않는다. 암호 연결은 기록들로 옮겨 가며).
[[nodiscard]] bool write_frames(int fd, const std::vector<std::shared_ptr<const Frame>>& frames, CipherState* cipher = nullptr);

// 프레임 하나를 논블로킹으로 보내 본다. 소켓 버퍼가 차서 다 못 보냈으면 나머지 바이트 (암호 연결이면 암호문) 를 rest에 담는다 — write_bytes 로 그대로 이어 보낸다.
enum class TryWrite { Sent, Partial, Error };
[[nodiscard]] TryWrite try_write_frame(int fd, const std::shared_ptr<const Frame>& frame, std::vector<std::uint8_t>& rest, CipherState* cipher = nullptr);
[[nodiscard]] bool write_bytes(int fd, const std::vector<std::uint8_t>& bytes);

// 큰 프레임의 한 조각을 보낸다 (페이로드는 복사하지 않고 가리킨다).
// 조각 프레임 payload = [u32 id][u32 offset][u32 total][u8 원래 type] + 원래 payload[offset, offset+size)
[[nodiscard]] bool write_fragment(int fd, std::uint8_t fragment_type, const Frame& frame, std::uint32_t id,
                                  std::size_t offset, std::size_t size, CipherState* cipher = nullptr);

// 소켓에서 프레임을 읽는다. 작은 프레임 여러 개는 recv 한 번으로 받고,
// 큰 페이로드는 버퍼를 거치지 않고 Frame::payload로 바로 읽는다.
class FrameReader {
 public:
  explicit FrameReader(int fd, std::size_t buffer_size = 64 * 1024);
  [[nodiscard]] bool read(Frame& frame, std::uint32_t max_length = kMaxFrame);  // max_length 넘는 프레임: false (연결을 끊는다)
  // 다음 바이트부터 암호 연결이다. 이미 읽어 둔 맨글이 남았으면 false (끊는다): 확인되지 않은 것을 앞에 끼워 넣지 못하게
  [[nodiscard]] bool decrypt_with(CipherState& cipher);
  [[nodiscard]] bool broken() const { return broken_; }  // 기록이 풀리지 않았다 (바뀌었거나 빠졌거나 다시 왔다)

 private:
  bool fill();
  bool take(std::uint8_t* out, std::size_t size);
  std::size_t pull(std::uint8_t* out, std::size_t size);  // 다음 맨글 (1 ~ size 바이트). 0 = 끊겼다
  std::size_t receive(std::uint8_t* out, std::size_t size);

  CipherState* cipher_ = nullptr;
  bool broken_ = false;
  std::vector<std::uint8_t> sealed_, opened_;  // 받은 암호문 · 풀었는데 아직 안 가져간 것
  std::size_t sealed_begin_ = 0, sealed_end_ = 0, opened_at_ = 0;

  int fd_;
  std::vector<std::uint8_t> buffer_;
  std::size_t begin_ = 0;
  std::size_t end_ = 0;
};

// 캐시 키 등에 쓰는 topic 이름만 빠르게 꺼낸다.
[[nodiscard]] std::optional<std::string> frame_topic(const std::vector<std::uint8_t>& body);

}  // namespace srf_engine::net
