#pragma once

// srf net/RPC 공용 바이너리 리더/라이터와 타입 코덱 등록 API.
// 프로토콜은 little-endian 고정폭 + u16 길이 문자열이다.

#include <any>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"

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
