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
constexpr std::uint8_t kFrameSession = 10;  // 토큰 있는 App 과의 세션 (열기 · 구독 목록) — 가운데 App 은 받는 App 쪽으로 넘기기만 한다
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

// 쌓인 프레임을 sendmsg 한 번에 보낸다 (헤더만 모으고 페이로드는 복사하지 않는다).
[[nodiscard]] bool write_frames(int fd, const std::vector<std::shared_ptr<const Frame>>& frames);

// 프레임 하나를 논블로킹으로 보내 본다. 소켓 버퍼가 차서 다 못 보냈으면 나머지 바이트를 rest에 담는다.
enum class TryWrite { Sent, Partial, Error };
[[nodiscard]] TryWrite try_write_frame(int fd, const std::shared_ptr<const Frame>& frame, std::vector<std::uint8_t>& rest);
[[nodiscard]] bool write_bytes(int fd, const std::vector<std::uint8_t>& bytes);

// 큰 프레임의 한 조각을 보낸다 (페이로드는 복사하지 않고 가리킨다).
// 조각 프레임 payload = [u32 id][u32 offset][u32 total][u8 원래 type] + 원래 payload[offset, offset+size)
[[nodiscard]] bool write_fragment(int fd, std::uint8_t fragment_type, const Frame& frame, std::uint32_t id,
                                  std::size_t offset, std::size_t size);

// 소켓에서 프레임을 읽는다. 작은 프레임 여러 개는 recv 한 번으로 받고,
// 큰 페이로드는 버퍼를 거치지 않고 Frame::payload로 바로 읽는다.
class FrameReader {
 public:
  explicit FrameReader(int fd, std::size_t buffer_size = 64 * 1024);
  [[nodiscard]] bool read(Frame& frame, std::uint32_t max_length = kMaxFrame);  // max_length 넘는 프레임: false (연결을 끊는다)

 private:
  bool fill();
  bool take(std::uint8_t* out, std::size_t size);

  int fd_;
  std::vector<std::uint8_t> buffer_;
  std::size_t begin_ = 0;
  std::size_t end_ = 0;
};

// 캐시 키 등에 쓰는 topic 이름만 빠르게 꺼낸다.
[[nodiscard]] std::optional<std::string> frame_topic(const std::vector<std::uint8_t>& body);

}  // namespace srf_engine::net
