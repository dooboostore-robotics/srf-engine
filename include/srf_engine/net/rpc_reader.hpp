#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "srf_engine/net/endian.hpp"

namespace srf_engine::net {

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

using Reader = RpcReader;

}  // namespace srf_engine::net::detail
