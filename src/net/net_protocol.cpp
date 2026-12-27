#include "srf_engine/net/net_protocol.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <chrono>
#include <thread>
#include <utility>

#include "noise.hpp"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace srf_engine::net {

std::vector<std::uint8_t> encode_body(const Frame& frame) {
  if (frame.topic.size() > 0xFFFFu) {
    return {};
  }
  std::vector<std::uint8_t> body;
  body.reserve(3 + frame.topic.size() + 1 + frame.payload.size());
  body.push_back(frame.type);
  const std::uint16_t topic_size = static_cast<std::uint16_t>(frame.topic.size());
  body.push_back(static_cast<std::uint8_t>(topic_size & 0xFFu));
  body.push_back(static_cast<std::uint8_t>((topic_size >> 8) & 0xFFu));
  body.insert(body.end(), frame.topic.begin(), frame.topic.end());
  body.push_back(static_cast<std::uint8_t>(frame.kind));
  body.insert(body.end(), frame.payload.begin(), frame.payload.end());
  return body;
}

std::optional<Frame> decode_body(const std::vector<std::uint8_t>& body) {
  if (body.size() < 4) {
    return std::nullopt;
  }
  Frame frame;
  std::size_t position = 0;
  frame.type = body[position++];
  const std::uint16_t topic_size =
      static_cast<std::uint16_t>(body[position]) |
      static_cast<std::uint16_t>(static_cast<std::uint16_t>(body[position + 1]) << 8);
  position += 2;
  if (position + topic_size + 1 > body.size()) {
    return std::nullopt;
  }
  frame.topic.assign(reinterpret_cast<const char*>(body.data() + position), topic_size);
  position += topic_size;
  frame.kind = static_cast<Kind>(body[position++]);
  frame.payload.assign(body.begin() + static_cast<std::ptrdiff_t>(position), body.end());
  return frame;
}

std::vector<std::uint8_t> encode_frame(const Frame& frame) {
  const std::vector<std::uint8_t> body = encode_body(frame);
  if (body.empty()) {
    return {};
  }
  std::vector<std::uint8_t> encoded;
  encoded.reserve(4 + body.size());
  const std::uint32_t size = static_cast<std::uint32_t>(body.size());
  encoded.push_back(static_cast<std::uint8_t>(size & 0xFFu));
  encoded.push_back(static_cast<std::uint8_t>((size >> 8) & 0xFFu));
  encoded.push_back(static_cast<std::uint8_t>((size >> 16) & 0xFFu));
  encoded.push_back(static_cast<std::uint8_t>((size >> 24) & 0xFFu));
  encoded.insert(encoded.end(), body.begin(), body.end());
  return encoded;
}

// ---- 읽기: 버퍼 하나로 작은 프레임 여러 개를 recv 한 번에, 큰 페이로드는 버퍼 없이 바로 ----

FrameReader::FrameReader(int fd, std::size_t buffer_size) : fd_(fd), buffer_(buffer_size) {}

bool FrameReader::fill() {
  if (begin_ == end_) {
    begin_ = end_ = 0;
  } else if (begin_ > 0) {
    std::memmove(buffer_.data(), buffer_.data() + begin_, end_ - begin_);
    end_ -= begin_;
    begin_ = 0;
  }
  const std::size_t received = pull(buffer_.data() + end_, buffer_.size() - end_);
  end_ += received;
  return received > 0;
}

std::size_t FrameReader::receive(std::uint8_t* out, std::size_t size) {
  ssize_t received = -1;
  do {
    received = ::recv(fd_, out, size, 0);
  } while (received < 0 && errno == EINTR);
  return received > 0 ? static_cast<std::size_t>(received) : 0;
}

bool FrameReader::decrypt_with(CipherState& cipher) {
  if (begin_ != end_) return false;
  cipher_ = &cipher;
  sealed_.resize(2 * (2 + kMaxRecord + kTagSize));
  return true;
}

std::size_t FrameReader::pull(std::uint8_t* out, std::size_t size) {
  if (cipher_ == nullptr) return receive(out, size);
  while (opened_at_ == opened_.size()) {
    const auto have = [&](std::size_t need) {
      if (sealed_begin_ + need > sealed_.size()) {
        std::memmove(sealed_.data(), sealed_.data() + sealed_begin_, sealed_end_ - sealed_begin_);
        sealed_end_ -= sealed_begin_;
        sealed_begin_ = 0;
      }
      while (sealed_end_ - sealed_begin_ < need) {
        const std::size_t received = receive(sealed_.data() + sealed_end_, sealed_.size() - sealed_end_);
        if (received == 0) return false;
        sealed_end_ += received;
      }
      return true;
    };
    if (sealed_begin_ == sealed_end_) sealed_begin_ = sealed_end_ = 0;
    if (!have(2)) return 0;
    const std::size_t record = static_cast<std::size_t>(sealed_[sealed_begin_]) | (static_cast<std::size_t>(sealed_[sealed_begin_ + 1]) << 8);
    if (!have(2 + record)) return 0;
    const std::uint8_t* data = sealed_.data() + sealed_begin_ + 2;
    sealed_begin_ += 2 + record;
    const std::size_t plain = record < kTagSize ? 0 : record - kTagSize;
    const bool direct = plain <= size;  // 자리가 넉넉하면 복사 없이 바로
    if (!direct) opened_.resize(plain), opened_at_ = 0;
    if (!cipher_->open(data, record, direct ? out : opened_.data())) {
      broken_ = true;
      opened_.clear(), opened_at_ = 0;
      return 0;
    }
    if (direct && plain > 0) return plain;
  }
  const std::size_t chunk = std::min(size, opened_.size() - opened_at_);
  std::memcpy(out, opened_.data() + opened_at_, chunk);
  opened_at_ += chunk;
  return chunk;
}

bool FrameReader::take(std::uint8_t* out, std::size_t size) {
  while (size > 0) {
    if (begin_ == end_) {
      if (size >= buffer_.size() / 2) {
        // 큰 덩어리는 버퍼를 거치지 않고 최종 위치로 바로 읽는다 (복사 1번 절약).
        const std::size_t received = pull(out, size);
        if (received == 0) return false;
        out += received;
        size -= received;
        continue;
      }
      if (!fill()) {
        return false;
      }
    }
    const std::size_t chunk = std::min(size, end_ - begin_);
    std::memcpy(out, buffer_.data() + begin_, chunk);
    begin_ += chunk;
    out += chunk;
    size -= chunk;
  }
  return true;
}

bool FrameReader::read(Frame& frame, std::uint32_t max_length) {
  std::uint8_t header[7];  // [u32 length][u8 type][u16 topic_len]
  if (!take(header, sizeof(header))) {
    return false;
  }
  const std::uint32_t length = static_cast<std::uint32_t>(header[0]) | (static_cast<std::uint32_t>(header[1]) << 8) |
                               (static_cast<std::uint32_t>(header[2]) << 16) |
                               (static_cast<std::uint32_t>(header[3]) << 24);
  const std::size_t topic_size = static_cast<std::size_t>(header[5]) | (static_cast<std::size_t>(header[6]) << 8);
  if (length > std::min(max_length, kMaxFrame) || length < 4 + topic_size) {
    return false;
  }
  frame.type = header[4];
  frame.topic.resize(topic_size);
  std::uint8_t kind = 0;
  if (!take(reinterpret_cast<std::uint8_t*>(frame.topic.data()), topic_size) || !take(&kind, 1)) {
    return false;
  }
  frame.kind = static_cast<Kind>(kind);
  frame.payload.resize(length - 4 - topic_size);
  return take(frame.payload.data(), frame.payload.size());
}

// ---- 쓰기: 쌓인 프레임을 sendmsg 한 번에 ----

namespace {

// 맨글 조각들을 기록으로 옮겨 out 뒤에 붙인다. 기록 하나 = 번호 하나
//   use: out 이 이만큼 찼을 때마다 (없으면 끝까지 모은다)
template <class Use>
bool seal_records(CipherState& cipher, const iovec* vectors, std::size_t count, std::vector<std::uint8_t>& out, const Use& use) {
  std::size_t left = 0;
  for (std::size_t i = 0; i < count; ++i) left += vectors[i].iov_len;
  std::vector<std::uint8_t> plain;  // 조각의 경계를 걸친 기록만 모은다. 프레임은 여러 연결이 같이 쓰니 제자리에서 바꾸지 않는다
  std::size_t at = 0;               // 지금 조각에서
  while (left > 0) {
    const std::size_t size = std::min(left, kMaxRecord), record = size + kTagSize;
    while (at == vectors->iov_len) ++vectors, at = 0;
    const std::uint8_t* from = static_cast<const std::uint8_t*>(vectors->iov_base) + at;
    if (vectors->iov_len - at >= size) {
      at += size;
    } else {
      plain.clear();
      while (plain.size() < size) {
        while (at == vectors->iov_len) ++vectors, at = 0;
        const std::size_t chunk = std::min(size - plain.size(), vectors->iov_len - at);
        const auto* bytes = static_cast<const std::uint8_t*>(vectors->iov_base) + at;
        plain.insert(plain.end(), bytes, bytes + chunk);
        at += chunk;
      }
      from = plain.data();
    }
    const std::size_t start = out.size();
    out.resize(start + 2 + record);
    out[start] = static_cast<std::uint8_t>(record & 0xFF);
    out[start + 1] = static_cast<std::uint8_t>(record >> 8);
    cipher.seal(from, size, out.data() + start + 2);
    left -= size;
    if (!use(out)) return false;
  }
  return true;
}

bool send_all(int fd, iovec* vectors, std::size_t count, CipherState* cipher = nullptr) {
  if (cipher != nullptr) {
    std::vector<std::uint8_t> sealed;
    const auto flush = [&](std::vector<std::uint8_t>& out) {
      iovec all{out.data(), out.size()};
      const bool ok = out.empty() || send_all(fd, &all, 1);
      out.clear();
      return ok;
    };
    return seal_records(*cipher, vectors, count, sealed, [&](std::vector<std::uint8_t>& out) { return out.size() < 256 * 1024 || flush(out); }) && flush(sealed);
  }
  msghdr message{};
  message.msg_iov = vectors;
  message.msg_iovlen = static_cast<decltype(message.msg_iovlen)>(count);
  while (message.msg_iovlen > 0) {
    const ssize_t sent = ::sendmsg(fd, &message, MSG_NOSIGNAL);
    if (sent < 0) {
      // SO_SNDTIMEO (1 s) 가 끝나도 기다린다: 손실 많은 Wi-Fi 에서 1 s 막힘마다 끊고 다시 붙어 큰 토픽 (map) 이 끝내 안 갔다.
      //   죽은 상대는 TCP_USER_TIMEOUT (configure_socket) 이 ETIMEDOUT 으로, close() 는 shutdown 으로 깨운다.
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      return false;
    }
    if (sent == 0) {
      return false;
    }
    std::size_t remaining = static_cast<std::size_t>(sent);
    while (remaining > 0 && message.msg_iovlen > 0) {
      iovec& current = message.msg_iov[0];
      if (remaining >= current.iov_len) {
        remaining -= current.iov_len;
        ++message.msg_iov;
        --message.msg_iovlen;
      } else {
        current.iov_base = static_cast<std::uint8_t*>(current.iov_base) + remaining;
        current.iov_len -= remaining;
        remaining = 0;
      }
    }
  }
  return true;
}

}  // namespace

namespace {

// [u32 length][u8 type][u16 topic_len][topic][u8 kind] 를 header에 쓰고 크기를 돌려준다.
std::size_t write_header(std::uint8_t* header, const Frame& frame) {
  const auto length = static_cast<std::uint32_t>(4 + frame.topic.size() + frame.payload.size());
  const auto topic_size = static_cast<std::uint16_t>(frame.topic.size());
  header[0] = static_cast<std::uint8_t>(length & 0xFF);
  header[1] = static_cast<std::uint8_t>((length >> 8) & 0xFF);
  header[2] = static_cast<std::uint8_t>((length >> 16) & 0xFF);
  header[3] = static_cast<std::uint8_t>((length >> 24) & 0xFF);
  header[4] = frame.type;
  header[5] = static_cast<std::uint8_t>(topic_size & 0xFF);
  header[6] = static_cast<std::uint8_t>((topic_size >> 8) & 0xFF);
  std::memcpy(header + 7, frame.topic.data(), frame.topic.size());
  header[7 + frame.topic.size()] = static_cast<std::uint8_t>(frame.kind);
  return 8 + frame.topic.size();
}

bool valid(const Frame& frame) {
  return frame.topic.size() <= 0xFFFFu && 4 + frame.topic.size() + frame.payload.size() <= kMaxFrame;
}

// 헤더는 한 버퍼에 이어 붙이고, 페이로드는 복사하지 않고 iovec으로 가리킨다.
bool build_vectors(const std::vector<std::shared_ptr<const Frame>>& frames, std::vector<std::uint8_t>& headers,
                   std::vector<iovec>& vectors) {
  std::size_t header_bytes = 0;
  for (const auto& frame : frames) {
    if (!valid(*frame)) {
      return false;
    }
    header_bytes += 8 + frame->topic.size();
  }
  headers.resize(header_bytes);
  vectors.clear();
  vectors.reserve(frames.size() * 2);
  std::uint8_t* cursor = headers.data();
  for (const auto& frame : frames) {
    const std::size_t size = write_header(cursor, *frame);
    vectors.push_back({cursor, size});
    cursor += size;
    if (!frame->payload.empty()) {
      vectors.push_back({const_cast<std::uint8_t*>(frame->payload.data()), frame->payload.size()});
    }
  }
  return true;
}

}  // namespace

bool write_frames(int fd, const std::vector<std::shared_ptr<const Frame>>& frames, CipherState* cipher) {
  std::vector<std::uint8_t> headers;
  std::vector<iovec> vectors;
  if (!build_vectors(frames, headers, vectors)) {
    return false;
  }
  // IOV_MAX(보통 1024)를 넘지 않게 나눠 보낸다.
  constexpr std::size_t kMaxVectors = 512;
  for (std::size_t offset = 0; offset < vectors.size(); offset += kMaxVectors) {
    if (!send_all(fd, vectors.data() + offset, std::min(kMaxVectors, vectors.size() - offset), cipher)) {
      return false;
    }
  }
  return true;
}

// 자리가 없으면 기다리지 않고 돌아오는 보내기.
#ifdef __APPLE__  // macOS 는 보낼 때 MSG_DONTWAIT 를 무시하고 막힌다 (느린 상대 하나가 publish 를 세운다). O_NONBLOCK 은 같은 fd 를 읽는 쪽까지 바꾸므로 커널의 MSG_NBIO (헤더에는 없다)
constexpr int kNoWait = 0x20000;
#else
constexpr int kNoWait = MSG_DONTWAIT;
#endif

TryWrite try_write_frame(int fd, const std::shared_ptr<const Frame>& frame, std::vector<std::uint8_t>& rest, CipherState* cipher) {
  if (!valid(*frame)) {
    return TryWrite::Error;
  }
  // 흔한 경우(짧은 토픽 이름)는 힙 할당 없이 스택에 헤더를 쓴다.
  std::array<std::uint8_t, 8 + 256> stack{};
  std::vector<std::uint8_t> heap;
  std::uint8_t* header = stack.data();
  if (frame->topic.size() > 256) {
    heap.resize(8 + frame->topic.size());
    header = heap.data();
  }
  std::array<iovec, 2> vectors{};
  vectors[0] = {header, write_header(header, *frame)};
  std::size_t count = 1;
  if (!frame->payload.empty()) {
    vectors[1] = {const_cast<std::uint8_t*>(frame->payload.data()), frame->payload.size()};
    count = 2;
  }
  std::vector<std::uint8_t> sealed;
  if (cipher != nullptr) {
    (void)seal_records(*cipher, vectors.data(), count, sealed, [](const auto&) { return true; });
    vectors[0] = {sealed.data(), sealed.size()};
    count = 1;
  }
  const std::size_t total = vectors[0].iov_len + (count == 2 ? vectors[1].iov_len : 0);
  msghdr message{};
  message.msg_iov = vectors.data();
  message.msg_iovlen = static_cast<decltype(message.msg_iovlen)>(count);
  ssize_t sent = -1;
  do {
    sent = ::sendmsg(fd, &message, MSG_NOSIGNAL | kNoWait);
  } while (sent < 0 && errno == EINTR);
  if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    return TryWrite::Error;
  }
  std::size_t done = sent > 0 ? static_cast<std::size_t>(sent) : 0;
  if (done == total) {
    return TryWrite::Sent;
  }
  // 소켓 버퍼가 찼다: 못 보낸 나머지를 복사해 쓰기 스레드에 넘긴다 (드문 경우).
  rest.clear();
  rest.reserve(total - done);
  for (std::size_t i = 0; i < count; ++i) {
    const auto& vector = vectors[i];
    const auto* bytes = static_cast<const std::uint8_t*>(vector.iov_base);
    if (done >= vector.iov_len) {
      done -= vector.iov_len;
      continue;
    }
    rest.insert(rest.end(), bytes + done, bytes + vector.iov_len);
    done = 0;
  }
  return TryWrite::Partial;
}

bool write_fragment(int fd, std::uint8_t fragment_type, const Frame& frame, std::uint32_t id, std::size_t offset,
                    std::size_t size, CipherState* cipher) {
  if (offset + size > frame.payload.size()) {
    return false;
  }
  std::vector<std::uint8_t> header(8 + frame.topic.size() + 13);  // 받는 App 이 많으면 토픽 자리가 길다 (App 마다 36 바이트)
  Frame shape;  // 헤더만 쓰기 위한 모양: 길이 = 조각 헤더 13바이트 + 조각 크기
  shape.type = fragment_type;
  shape.topic = frame.topic;
  shape.kind = frame.kind;
  shape.payload.resize(0);
  const std::size_t base = write_header(header.data(), shape);
  const auto length = static_cast<std::uint32_t>(4 + frame.topic.size() + 13 + size);
  for (int i = 0; i < 4; ++i) {
    header[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(length >> (8 * i));
  }
  std::uint8_t* extra = header.data() + base;
  const auto put = [&](std::size_t at, std::uint32_t value) {
    for (int i = 0; i < 4; ++i) {
      extra[at + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(value >> (8 * i));
    }
  };
  put(0, id);
  put(4, static_cast<std::uint32_t>(offset));
  put(8, static_cast<std::uint32_t>(frame.payload.size()));
  extra[12] = frame.type;
  std::array<iovec, 2> vectors{{{header.data(), base + 13},
                                {const_cast<std::uint8_t*>(frame.payload.data() + offset), size}}};
  return send_all(fd, vectors.data(), size > 0 ? 2 : 1, cipher);
}

bool write_bytes(int fd, const std::vector<std::uint8_t>& bytes) {
  iovec vector{const_cast<std::uint8_t*>(bytes.data()), bytes.size()};
  return bytes.empty() || send_all(fd, &vector, 1);
}

std::optional<std::string> frame_topic(const std::vector<std::uint8_t>& body) {
  // payload를 디코드/복사하지 않고 topic만 읽는다 (웹 게이트웨이의 고주기 경로).
  if (body.size() < 4) {
    return std::nullopt;
  }
  const std::uint16_t topic_size =
      static_cast<std::uint16_t>(body[1]) |
      static_cast<std::uint16_t>(static_cast<std::uint16_t>(body[2]) << 8);
  if (3u + topic_size > body.size()) {
    return std::nullopt;
  }
  return std::string(reinterpret_cast<const char*>(body.data() + 3), topic_size);
}


}  // namespace srf_engine::net
