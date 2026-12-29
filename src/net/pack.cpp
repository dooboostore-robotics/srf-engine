#include "pack.hpp"

#include <zstd.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"

namespace srf_engine::net {

namespace {

// 앞손질: 본문 안의 배열 (점 · 화소) 을 zstd 가 잘 누르게 바꿔 놓는다. 레코드 (점 하나 · 화소 하나) 의 같은 자리 낱말끼리 앞 레코드와의 차 (정수) 를 구해
//   zigzag 로 부호를 접고, 바이트 자리끼리 모은다. 정수로만 다루므로 NaN 도 비트까지 그대로 돌아온다. 배열 앞의 머리와 뒤에 남는 바이트는 그대로 둔다.
//   실물 점구름 753 KB: 이것 없이 zstd 1 은 65 %, 있으면 53 % 이고 시간은 같다
struct Layout {
  std::uint32_t at = 0;     // 본문에서 배열이 시작하는 자리
  std::uint32_t width = 0;  // 레코드의 바이트 수 (0 = 앞손질하지 않는다)
  std::uint32_t word = 1;   // 낱말의 바이트 수 (1 · 2 · 4)
  bool operator==(const Layout&) const = default;
};
constexpr std::uint32_t kMaxWidth = 1024;

bool valid(const Layout& layout, std::size_t size) {
  return layout.at <= size && layout.width > 0 && layout.width <= kMaxWidth && (layout.word == 1 || layout.word == 2 || layout.word == 4) && layout.width % layout.word == 0;
}

// 메시지에서 배열의 모양을 읽는다 (topic_codec.cpp 의 encode 와 같은 차례). nullopt = 이미 눌린 것이라 압축하지 않는다
std::optional<Layout> layout_of(const Frame& frame) {
  const std::size_t size = frame.payload.size() - kQosHeaderSize;
  RpcReader r(frame.payload.data() + kQosHeaderSize, size);
  Layout out;
  if (frame.kind == Kind::Image) {
    (void)r.f64(), (void)r.str();  // header
    const std::uint32_t width = r.u32();
    (void)r.u32();  // height
    const std::string encoding = r.str();
    const std::uint32_t step = r.u32();
    (void)r.u32();  // 바이트 수
    if (r.ok() && (step == 0 || encoding == "jpeg")) return std::nullopt;  // step 0 = 화소가 아니라 파일의 바이트 (JPEG · PNG …)
    const auto has = [&](const char* bits) { return encoding.find(bits) != std::string::npos; };
    out.width = width == 0 ? 0 : step / width;
    out.word = has("16") ? 2 : has("32") || has("64") ? 4 : 1;  // 16UC1 · mono16 · 32FC1 · rgb8
  } else if (frame.kind == Kind::PointCloud) {
    (void)r.f64(), (void)r.str();  // header
    (void)r.u32(), (void)r.u32();  // height · width
    for (std::uint32_t fields = r.u32(); fields > 0 && r.ok(); --fields) (void)r.str(), (void)r.u32(), (void)r.u8(), (void)r.u32();
    (void)r.u8();  // is_bigendian
    out.width = r.u32();
    (void)r.u32(), (void)r.u32();  // row_step · 바이트 수
    out.word = 4;
  }
  out.at = static_cast<std::uint32_t>(size - r.remaining());
  if (out.width % out.word != 0) out.word = 1;
  return r.ok() && valid(out, size) ? out : Layout{};
}

template <class T>
T load(const std::uint8_t* from) {  // 정렬되지 않은 주소, little-endian
  T value = 0;
  for (std::size_t i = 0; i < sizeof(T); ++i) value = static_cast<T>(value | static_cast<T>(static_cast<T>(from[i]) << (8 * i)));
  return value;
}
template <class T>
void store(std::uint8_t* to, T value) {
  for (std::size_t i = 0; i < sizeof(T); ++i) to[i] = static_cast<std::uint8_t>(value >> (8 * i));
}

constexpr std::size_t kBlock = 1024;  // 한 번에 다루는 레코드 수 (캐시 안에서)

template <class T>
void split(const std::uint8_t* in, std::uint8_t* out, std::size_t records, std::size_t width) {
  std::array<T, kBlock> column;
  for (std::size_t field = 0; field < width; field += sizeof(T), out += records * sizeof(T)) {
    T previous = 0;
    for (std::size_t begin = 0; begin < records; begin += kBlock) {
      const std::size_t count = std::min(kBlock, records - begin);
      const std::uint8_t* from = in + begin * width + field;
      for (std::size_t i = 0; i < count; ++i, from += width) {
        const T value = load<T>(from), step = static_cast<T>(value - previous);
        previous = value;
        column[i] = static_cast<T>((step << 1) ^ (0 - (step >> (8 * sizeof(T) - 1))));
      }
      for (std::size_t byte = 0; byte < sizeof(T); ++byte) {
        std::uint8_t* to = out + byte * records + begin;
        for (std::size_t i = 0; i < count; ++i) to[i] = static_cast<std::uint8_t>(column[i] >> (8 * byte));
      }
    }
  }
}

template <class T>
void join(const std::uint8_t* in, std::uint8_t* out, std::size_t records, std::size_t width) {
  std::array<T, kBlock> column;
  for (std::size_t field = 0; field < width; field += sizeof(T), in += records * sizeof(T)) {
    T previous = 0;
    for (std::size_t begin = 0; begin < records; begin += kBlock) {
      const std::size_t count = std::min(kBlock, records - begin);
      column.fill(0);
      for (std::size_t byte = 0; byte < sizeof(T); ++byte) {
        const std::uint8_t* from = in + byte * records + begin;
        for (std::size_t i = 0; i < count; ++i) column[i] = static_cast<T>(column[i] | static_cast<T>(static_cast<T>(from[i]) << (8 * byte)));
      }
      std::uint8_t* to = out + begin * width + field;
      for (std::size_t i = 0; i < count; ++i, to += width) {
        previous = static_cast<T>(previous + ((column[i] >> 1) ^ (0 - (column[i] & 1))));
        store<T>(to, previous);
      }
    }
  }
}

// in → out (같은 크기). forward: 누르기 전, 아니면 푼 뒤
void arrange(const std::uint8_t* in, std::uint8_t* out, std::size_t size, const Layout& layout, bool forward) {
  const std::size_t records = (size - layout.at) / layout.width, end = layout.at + records * layout.width;
  std::copy(in, in + layout.at, out);
  std::copy(in + end, in + size, out + end);
  const auto run = layout.word == 4 ? (forward ? split<std::uint32_t> : join<std::uint32_t>)
                   : layout.word == 2 ? (forward ? split<std::uint16_t> : join<std::uint16_t>)
                                      : (forward ? split<std::uint8_t> : join<std::uint8_t>);
  run(in + layout.at, out + layout.at, records, layout.width);
}

// out 뒤에 zstd 프레임 (원래 크기 · 체크섬이 들어 있다) 을 붙인다. 못 했으면 false
bool compress(std::vector<std::uint8_t>& out, const std::uint8_t* body, std::size_t size, int level) {
  const std::size_t head = out.size();
  out.resize(head + ZSTD_compressBound(size));
  const std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> context(ZSTD_createCCtx(), &ZSTD_freeCCtx);
  ZSTD_CCtx_setParameter(context.get(), ZSTD_c_compressionLevel, level);
  ZSTD_CCtx_setParameter(context.get(), ZSTD_c_checksumFlag, 1);
  const std::size_t packed = ZSTD_compress2(context.get(), out.data() + head, out.size() - head, body, size);
  if (ZSTD_isError(packed)) return false;
  out.resize(head + packed);
  return true;
}

}  // namespace

// payload = [QoS 머리 (그대로)] [u8 옵션 개수 n] [(u8 키, u32 값) × n] [zstd 프레임 (원래 크기 · 체크섬이 들어 있다)]. 옵션 = 앞손질의 1 자리 · 2 폭 · 3 낱말 (n = 0: 앞손질 없음)
std::shared_ptr<const Frame> pack_frame(const std::shared_ptr<const Frame>& frame, int level, std::size_t min_size) {
  if (frame->type != kFramePeerTopic || frame->payload.size() < kQosHeaderSize + std::max<std::size_t>(min_size, 1)) return frame;
  if (frame->payload.size() > kMaxMessage) return frame;  // 눌러서 들어가도 받는 쪽이 거절한다: 보내기 큐가 상한을 넘었다고 알리게 그대로 둔다
  const auto layout = layout_of(*frame);
  if (!layout) return frame;
  const std::size_t size = frame->payload.size() - kQosHeaderSize;
  const std::uint8_t* body = frame->payload.data() + kQosHeaderSize;
  std::vector<std::uint8_t> arranged;
  RpcWriter out;
  out.data.reserve(kQosHeaderSize + 16 + ZSTD_compressBound(size));
  out.bytes(frame->payload.data(), kQosHeaderSize);
  if (layout->width == 0) {
    out.u8(0);
  } else {
    arranged.resize(size);
    arrange(body, arranged.data(), size, *layout, true);
    body = arranged.data();
    out.u8(3), out.u8(1), out.u32(layout->at), out.u8(2), out.u32(layout->width), out.u8(3), out.u32(layout->word);
  }
  if (!compress(out.data, body, size, level) || out.data.size() >= frame->payload.size()) return frame;
  return std::make_shared<const Frame>(Frame{kFramePeerTopicPacked, frame->topic, frame->kind, std::move(out.data)});
}

std::optional<Frame> unpack_frame(const Frame& frame, std::size_t max_size) {
  if (frame.type != kFramePeerTopicPacked || frame.payload.size() < kQosHeaderSize) return std::nullopt;
  RpcReader r(frame.payload.data() + kQosHeaderSize, frame.payload.size() - kQosHeaderSize);
  Layout layout;
  const std::uint8_t options = r.u8();
  for (int i = 0; i < options && r.ok(); ++i) {
    const std::uint8_t key = r.u8();
    const std::uint32_t value = r.u32();
    if (key == 1) layout.at = value;
    else if (key == 2) layout.width = value;
    else if (key == 3) layout.word = value;
    else return std::nullopt;
  }
  if (!r.ok()) return std::nullopt;
  const unsigned long long size = ZSTD_getFrameContentSize(r.rest(), r.remaining());  // 모름 · 오류는 아주 큰 수다
  if (size > std::min<std::size_t>(max_size, kMaxMessage) || (options != 0 && !valid(layout, size))) return std::nullopt;
  Frame out{kFramePeerTopic, frame.topic, frame.kind, std::vector<std::uint8_t>(kQosHeaderSize + size)};
  std::copy(frame.payload.begin(), frame.payload.begin() + kQosHeaderSize, out.payload.begin());
  std::vector<std::uint8_t> arranged(options != 0 ? size : 0);
  std::uint8_t* body = out.payload.data() + kQosHeaderSize;
  if (ZSTD_decompress(options != 0 ? arranged.data() : body, size, r.rest(), r.remaining()) != size) return std::nullopt;  // 체크섬도 여기서 본다
  if (options == 0) return out;
  arrange(arranged.data(), body, size, layout, false);
  if (layout_of(out) != layout) return std::nullopt;  // 옵션은 체크섬 밖이다: 메시지가 말하는 모양과 같은지 본다
  return out;
}

bool pack_body(std::vector<std::uint8_t>& body, int level, std::size_t min_size) {
  if (level <= 0 || body.size() < std::max<std::size_t>(min_size, 1)) return false;
  std::vector<std::uint8_t> out;
  constexpr std::size_t kTaste = 64 * 1024;
  if (body.size() >= 16 * kTaste) {  // 이미 눌린 큰 파일 (PNG · 압축본): 가운데 조금만 눌러 보고 3 % 도 안 줄면 그만둔다
    if (!compress(out, body.data() + body.size() / 2, kTaste, level) || out.size() * 100 > kTaste * 97) return false;
    out.clear();
  }
  if (!compress(out, body.data(), body.size(), level) || out.size() >= body.size()) return false;
  body = std::move(out);
  return true;
}

bool unpack_body(std::vector<std::uint8_t>& body, std::size_t max_size) {
  const unsigned long long size = ZSTD_getFrameContentSize(body.data(), body.size());  // 모름 · 오류는 아주 큰 수다
  if (size > std::min<std::size_t>(max_size, kMaxMessage)) return false;
  std::vector<std::uint8_t> out(size);
  if (ZSTD_decompress(out.data(), size, body.data(), body.size()) != size) return false;
  body = std::move(out);
  return true;
}

}  // namespace srf_engine::net
