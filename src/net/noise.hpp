#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "srf_engine/net/keys.hpp"

namespace srf_engine::net {

// Noise_IK_25519_ChaChaPoly_SHA256 (noiseprotocol.org, revision 34) 을 규격 그대로. 셈은 모두 libsodium 의 함수고 여기는 부르는 차례뿐이다.
//   여는 쪽 (I) 이 받는 쪽 (R) 의 공개키를 미리 안다.
//     1  I → R   e, es, s, ss   R 의 비밀키가 있어야 열린다. R 은 I 의 공개키를 안다. 다시 보낸 것일 수 있다 — 3 까지는 믿지 않는다
//     2  R → I   e, ee, se      I 는 R 이 진짜임을 안다
//     3  I → R   첫 암호문이나 첫 도장 (부르는 쪽의 일)   R 은 I 가 지금 저기 있음을 안다
//   시험: tests/test_noise.cpp (공개된 시험값)
struct KeyPair {
  Key secret{}, open{};  // open: 공개키
};
[[nodiscard]] Key random_key();
[[nodiscard]] KeyPair key_pair(const Key& secret);

inline constexpr std::size_t kTagSize = 16;

// 한 방향의 암호 (Noise 의 CipherState). 번호 (nonce) 는 보내지 않고 양쪽이 센다: 하나라도 빠지거나 바뀌거나 다시 오면 그 뒤로 풀리지 않는다
class CipherState {
 public:
  explicit CipherState(const Key& key) : key_(key) {}
  void seal(const std::uint8_t* in, std::size_t size, std::uint8_t* out, std::string_view about = {});                // out: size + kTagSize
  [[nodiscard]] bool open(const std::uint8_t* in, std::size_t size, std::uint8_t* out, std::string_view about = {});  // size: 꼬리표까지, out: size - kTagSize

 private:
  Key key_;
  std::uint64_t number_ = 0;
};

class Handshake {
 public:
  using Bytes = std::vector<std::uint8_t>;
  // remote: 여는 쪽이 아는 상대의 공개키 (받는 쪽은 비운다 — 1 을 읽으면 안다). about: 양쪽이 같은 글이어야 한다 (prologue). ephemeral: 시험만
  Handshake(bool opener, const KeyPair& self, const std::optional<Key>& remote, std::string_view about, const std::optional<Key>& ephemeral = {});
  // 차례대로 하나씩: 여는 쪽 write → read, 받는 쪽 read → write. 실패 (틀린 키 · 바뀐 글 · 나쁜 공개키) 는 nullopt 이고 이 객체는 더 쓸 수 없다
  [[nodiscard]] std::optional<Bytes> write(std::string_view text = {});
  [[nodiscard]] std::optional<std::string> read(const std::uint8_t* data, std::size_t size);
  [[nodiscard]] const Key& remote() const { return remote_; }
  [[nodiscard]] const Key& hash() const { return hash_; }  // 이 악수의 이름표 (양쪽이 같다, 비밀이 아니다)
  [[nodiscard]] std::pair<Key, Key> split() const;         // {보내는, 받는} 방향의 키

 private:
  void mix_hash(const std::uint8_t* data, std::size_t size);
  [[nodiscard]] bool mix_key(const Key& secret, const Key& open);
  void encrypt(const std::uint8_t* data, std::size_t size, Bytes& out);
  [[nodiscard]] bool decrypt(const std::uint8_t* data, std::size_t size, std::uint8_t* out);

  bool opener_;
  KeyPair self_;
  KeyPair ephemeral_;
  Key remote_{}, remote_ephemeral_{};
  Key chain_{}, hash_{};
  std::optional<CipherState> cipher_{};
};

}  // namespace srf_engine::net
