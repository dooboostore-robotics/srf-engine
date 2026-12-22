#pragma once

// srf net/RPC 공용 바이너리 리더/라이터와 타입 코덱 등록 API.
// 프로토콜은 little-endian 고정폭 + u16 길이 문자열이다.

#include <algorithm>
#include <any>
#include <bit>
#include <cstring>
#include <cstdint>
#include <functional>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

namespace srf_engine::net {

// 와이어 형식은 little-endian 고정. little-endian 기기(x86, ARM)에서는 memcpy 한 번으로 쓰고 읽는다.
inline constexpr bool kLittleEndianHost = std::endian::native == std::endian::little;

class RpcWriter {
 public:
  std::vector<std::uint8_t> data;
  bool deflate_depth = true;  // Image 16UC1 을 "16UC1;zlib" 으로 (브라우저 · bag). App 사이는 연결이 누르므로 (src/net/pack.hpp) 끈다

  void u8(std::uint8_t value) { data.push_back(value); }
  void u16(std::uint16_t value) { put(value); }
  void u32(std::uint32_t value) { put(value); }
  void u64(std::uint64_t value) { put(value); }
  void i64(std::int64_t value) { u64(static_cast<std::uint64_t>(value)); }
  void f32(float value) { u32(std::bit_cast<std::uint32_t>(value)); }
  void f64(double value) { u64(std::bit_cast<std::uint64_t>(value)); }
  // 배열을 한 번에 (scan ranges, 공분산 등). 와이어는 원소를 차례로 쓴 것과 같다.
  void f32s(const float* values, std::size_t count) { put_array(values, count); }
  void f64s(const double* values, std::size_t count) { put_array(values, count); }
  // 길이 u16 + 바이트. 65535 바이트부터는 u16 0xFFFF + 길이 u32 + 바이트 (예전에는 말없이 65535 에서 잘랐다 — 큰 URDF · JSON)
  void str(const std::string& value) {
    if (value.size() < 0xFFFF) {
      u16(static_cast<std::uint16_t>(value.size()));
    } else {
      u16(0xFFFF);
      u32(static_cast<std::uint32_t>(value.size()));
    }
    data.insert(data.end(), value.begin(), value.end());
  }
  void bytes(const std::uint8_t* pointer, std::size_t count) {
    data.insert(data.end(), pointer, pointer + count);
  }
  void bytes(const std::vector<std::uint8_t>& value) { data.insert(data.end(), value.begin(), value.end()); }

 private:
  template <class T>
  void put(T value) {
    const std::size_t at = data.size();
    data.resize(at + sizeof(T));
    if constexpr (kLittleEndianHost) {
      std::memcpy(data.data() + at, &value, sizeof(T));
    } else {
      for (std::size_t i = 0; i < sizeof(T); ++i) {
        data[at + i] = static_cast<std::uint8_t>(static_cast<std::uint64_t>(value) >> (8 * i));
      }
    }
  }
  template <class T>
  void put_array(const T* values, std::size_t count) {
    if (count == 0) {
      return;  // 빈 vector의 data()는 nullptr일 수 있고, memcpy(nullptr, ..)는 UB
    }
    if constexpr (kLittleEndianHost) {
      const std::size_t at = data.size();
      data.resize(at + count * sizeof(T));
      std::memcpy(data.data() + at, values, count * sizeof(T));
    } else {
      for (std::size_t i = 0; i < count; ++i) {
        if constexpr (sizeof(T) == 4) {
          u32(std::bit_cast<std::uint32_t>(values[i]));
        } else {
          u64(std::bit_cast<std::uint64_t>(values[i]));
        }
      }
    }
  }
};

class RpcReader {
 public:
  explicit RpcReader(const std::vector<std::uint8_t>& data) : pointer_(data.data()), size_(data.size()) {}
  RpcReader(const std::uint8_t* data, std::size_t size) : pointer_(data), size_(size) {}

  [[nodiscard]] bool ok() const { return ok_; }
  [[nodiscard]] std::size_t remaining() const { return ok_ ? size_ - position_ : 0; }
  [[nodiscard]] const std::uint8_t* rest() const { return pointer_ + position_; }

  std::uint8_t u8() {
    if (!need(1)) {
      return 0;
    }
    return pointer_[position_++];
  }
  std::uint16_t u16() { return get<std::uint16_t>(); }
  std::uint32_t u32() { return get<std::uint32_t>(); }
  std::uint64_t u64() { return get<std::uint64_t>(); }
  // 배열을 한 번에. 남은 바이트가 모자라면 ok()가 false가 되고 values는 건드리지 않는다.
  void f32s(float* values, std::size_t count) { get_array(values, count); }
  void f64s(double* values, std::size_t count) { get_array(values, count); }
  std::int64_t i64() { return static_cast<std::int64_t>(u64()); }
  float f32() { return std::bit_cast<float>(u32()); }
  double f64() { return std::bit_cast<double>(u64()); }
  std::string str() {
    std::size_t length = u16();
    if (length == 0xFFFF) {
      length = u32();
    }
    if (!ok_ || !need(length)) {
      return {};
    }
    std::string value(reinterpret_cast<const char*>(pointer_ + position_), length);
    position_ += length;
    return value;
  }
  void skip(std::size_t count) {
    if (need(count)) {
      position_ += count;
    }
  }

 private:
  template <class T>
  T get() {
    if (!need(sizeof(T))) {
      return 0;
    }
    T value{};
    if constexpr (kLittleEndianHost) {
      std::memcpy(&value, pointer_ + position_, sizeof(T));
    } else {
      std::uint64_t bits = 0;
      for (std::size_t i = 0; i < sizeof(T); ++i) {
        bits |= static_cast<std::uint64_t>(pointer_[position_ + i]) << (8 * i);
      }
      value = static_cast<T>(bits);
    }
    position_ += sizeof(T);
    return value;
  }
  template <class T>
  void get_array(T* values, std::size_t count) {
    if (count == 0) {
      return;
    }
    if (count > (size_ - std::min(size_, position_)) / sizeof(T) || !need(count * sizeof(T))) {
      ok_ = false;
      return;
    }
    if constexpr (kLittleEndianHost) {
      std::memcpy(values, pointer_ + position_, count * sizeof(T));
      position_ += count * sizeof(T);
    } else {
      for (std::size_t i = 0; i < count; ++i) {
        if constexpr (sizeof(T) == 4) {
          values[i] = std::bit_cast<T>(get<std::uint32_t>());
        } else {
          values[i] = std::bit_cast<T>(get<std::uint64_t>());
        }
      }
    }
  }

  bool need(std::size_t count) {
    if (!ok_ || count > size_ - position_) {
      ok_ = false;
      return false;
    }
    return true;
  }

  const std::uint8_t* pointer_;
  std::size_t size_;
  std::size_t position_ = 0;
  bool ok_ = true;
};

}  // namespace srf_engine::net

namespace srf_engine::net::detail {
using Writer = RpcWriter;
using Reader = RpcReader;
}  // namespace srf_engine::net::detail


namespace srf_engine::net {

// 타입별 RPC 코덱. 전송 계층은 이 레지스트리만 알고, 도메인 타입은 각 도메인에서 등록한다.
struct RpcCodec {
  std::string name;
  std::function<std::vector<std::uint8_t>(const void*)> encode;
  std::function<std::any(const std::uint8_t*, std::size_t)> decode;
};

void register_rpc_codec(std::type_index type, RpcCodec codec);

// 도메인 코드에서 쓰는 헬퍼. encode는 RpcWriter에 쓰고, decode는 성공 시 true.
template <class T>
void register_rpc_codec(std::string name,
                        std::function<void(RpcWriter&, const T&)> encode,
                        std::function<bool(RpcReader&, T&)> decode) {
  RpcCodec codec;
  codec.name = std::move(name);
  codec.encode = [encoder = std::move(encode)](const void* value) {
    RpcWriter writer;
    encoder(writer, *static_cast<const T*>(value));
    return std::move(writer.data);
  };
  codec.decode = [decoder = std::move(decode)](const std::uint8_t* data,
                                               std::size_t size) -> std::any {
    RpcReader reader(data, size);
    T value{};
    if (!decoder(reader, value) || !reader.ok()) {
      return {};
    }
    return std::any(std::move(value));
  };
  register_rpc_codec(std::type_index(typeid(T)), std::move(codec));
}

}  // namespace srf_engine::net
