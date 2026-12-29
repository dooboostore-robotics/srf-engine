#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "srf_engine/net/endian.hpp"

namespace srf_engine::net {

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

}  // namespace srf_engine::net

namespace srf_engine::net::detail {

using Writer = RpcWriter;

}  // namespace srf_engine::net::detail
