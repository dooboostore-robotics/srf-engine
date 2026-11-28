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

namespace srf::net {

// TCP 프레임 프로토콜. 로봇 서버/PC 클라이언트/웹 게이트웨이가 같은 정의를 쓴다.
//   [u32 length][body]
//   body = [u8 type][u16 topic_len][topic][u8 kind][payload]
constexpr std::uint8_t kFrameTopic = 1;    // 서버 -> 클라이언트 토픽
constexpr std::uint8_t kFramePublish = 2;  // 클라이언트 -> 서버 명령
constexpr std::uint32_t kMaxFrame = 4u * 1024u * 1024u;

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

// 소켓에서 프레임을 읽는다. 작은 프레임 여러 개는 recv 한 번으로 받고,
// 큰 페이로드는 버퍼를 거치지 않고 Frame::payload로 바로 읽는다.
class FrameReader {
 public:
  explicit FrameReader(int fd, std::size_t buffer_size = 64 * 1024);
  [[nodiscard]] bool read(Frame& frame);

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

}  // namespace srf::net
