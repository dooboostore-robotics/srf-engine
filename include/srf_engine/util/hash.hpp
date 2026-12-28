#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace srf_engine::hash {

// 외부 의존 없는 해시·MAC (FIPS 180-4 SHA-1/SHA-256, RFC 2104 HMAC). 보안 용도는 아래 규칙대로:
//   - 비밀(키)로 메시지를 증명할 때는 hmac_sha256 (sha256(키+메시지) 는 길이 확장 공격에 약하다)
//   - 받은 값과 기대값 비교는 equal (일치 길이에 따라 시간이 달라지지 않는다)
//   - 챌린지 nonce 는 random_hex
// SHA-1 은 WebSocket 핸드셰이크처럼 규약이 정한 곳에만 쓴다 (충돌 저항이 깨졌다).
using Sha1 = std::array<std::uint8_t, 20>;
using Sha256 = std::array<std::uint8_t, 32>;

Sha1 sha1(std::string_view data);
Sha256 sha256(std::string_view data);
Sha256 hmac_sha256(std::string_view key, std::string_view message);

// 바이트 → 소문자 16진 문자열
std::string hex(const std::uint8_t* data, std::size_t size);
template <std::size_t N>
std::string hex(const std::array<std::uint8_t, N>& digest) {
  return hex(digest.data(), N);
}

// 상수 시간 비교 (길이가 다르면 false. 길이 말고는 내용에 대한 시간 정보가 새지 않는다)
bool equal(std::string_view a, std::string_view b);

// 운영체제 난수(std::random_device)로 bytes 바이트 → 16진 문자열 (nonce·세션 id)
std::string random_hex(std::size_t bytes);
std::uint64_t random_id();  // App · 노드의 id: 0 이 아니다

}  // namespace srf_engine::hash
