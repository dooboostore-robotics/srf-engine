#include "noise.hpp"

#include <sodium.h>

#include <algorithm>
#include <stdexcept>

#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine::net {

namespace {

void ready() {
  static const bool ok = sodium_init() >= 0;
  if (!ok) throw i18n::Error("srf-engine.noise.libsodium_did_not_start");
}
const std::uint8_t* raw(std::string_view text) { return reinterpret_cast<const std::uint8_t*>(text.data()); }
Key hmac(const Key& key, const std::uint8_t* data, std::size_t size) {
  Key out;
  crypto_auth_hmacsha256(out.data(), data, size, key.data());
  return out;
}
// Noise 의 HKDF, 둘을 뽑는 꼴
std::pair<Key, Key> hkdf(const Key& chain, const std::uint8_t* data, std::size_t size) {
  const Key temp = hmac(chain, data, size);
  const std::uint8_t one = 1;
  const Key first = hmac(temp, &one, 1);
  std::array<std::uint8_t, 33> more{};
  std::copy(first.begin(), first.end(), more.begin());
  more[32] = 2;
  return {first, hmac(temp, more.data(), more.size())};
}

}  // namespace

Key random_key() {
  ready();
  Key out;
  randombytes_buf(out.data(), out.size());
  return out;
}

KeyPair key_pair(const Key& secret) {
  ready();
  KeyPair out{secret, {}};
  crypto_scalarmult_base(out.open.data(), secret.data());
  return out;
}

namespace {
// 규격의 nonce 자리: 0 네 바이트 + 번호 8 바이트 (little-endian)
std::array<std::uint8_t, crypto_aead_chacha20poly1305_ietf_NPUBBYTES> nonce_of(std::uint64_t number) {
  std::array<std::uint8_t, crypto_aead_chacha20poly1305_ietf_NPUBBYTES> out{};
  for (std::size_t i = 0; i < 8; ++i) out[4 + i] = static_cast<std::uint8_t>(number >> (8 * i));
  return out;
}
}  // namespace

void CipherState::seal(const std::uint8_t* in, std::size_t size, std::uint8_t* out, std::string_view about) {
  crypto_aead_chacha20poly1305_ietf_encrypt(out, nullptr, in, size, raw(about), about.size(), nullptr, nonce_of(number_++).data(), key_.data());
}

bool CipherState::open(const std::uint8_t* in, std::size_t size, std::uint8_t* out, std::string_view about) {
  if (size < kTagSize || crypto_aead_chacha20poly1305_ietf_decrypt(out, nullptr, nullptr, in, size, raw(about), about.size(), nonce_of(number_).data(), key_.data()) != 0) return false;
  ++number_;
  return true;
}

Handshake::Handshake(bool opener, const KeyPair& self, const std::optional<Key>& remote, std::string_view about, const std::optional<Key>& ephemeral)
    : opener_(opener), self_(self), ephemeral_(key_pair(ephemeral ? *ephemeral : random_key())), remote_(remote.value_or(Key{})) {
  static constexpr std::string_view kName = "Noise_IK_25519_ChaChaPoly_SHA256";
  static_assert(kName.size() == std::tuple_size_v<Key>);  // 32 바이트라 해시하지 않고 그대로 h 가 된다
  std::copy(kName.begin(), kName.end(), hash_.begin());
  chain_ = hash_;
  mix_hash(raw(about), about.size());
  const Key& accepter = opener_ ? remote_ : self_.open;
  mix_hash(accepter.data(), accepter.size());
}

void Handshake::mix_hash(const std::uint8_t* data, std::size_t size) {
  crypto_hash_sha256_state state;
  crypto_hash_sha256_init(&state);
  crypto_hash_sha256_update(&state, hash_.data(), hash_.size());
  crypto_hash_sha256_update(&state, data, size);
  crypto_hash_sha256_final(&state, hash_.data());
}

bool Handshake::mix_key(const Key& secret, const Key& open) {
  Key shared;
  if (crypto_scalarmult(shared.data(), secret.data(), open.data()) != 0) return false;  // 결과가 늘 0 이 되는 나쁜 공개키
  auto [chain, key] = hkdf(chain_, shared.data(), shared.size());
  chain_ = chain;
  cipher_.emplace(key);
  return true;
}

void Handshake::encrypt(const std::uint8_t* data, std::size_t size, Bytes& out) {
  const std::size_t at = out.size();
  out.resize(at + size + kTagSize);
  cipher_->seal(data, size, out.data() + at, {reinterpret_cast<const char*>(hash_.data()), hash_.size()});
  mix_hash(out.data() + at, size + kTagSize);
}

bool Handshake::decrypt(const std::uint8_t* data, std::size_t size, std::uint8_t* out) {
  if (!cipher_->open(data, size, out, {reinterpret_cast<const char*>(hash_.data()), hash_.size()})) return false;
  mix_hash(data, size);
  return true;
}

std::optional<Handshake::Bytes> Handshake::write(std::string_view text) {
  Bytes out(ephemeral_.open.begin(), ephemeral_.open.end());
  mix_hash(out.data(), out.size());
  if (opener_) {
    if (!mix_key(ephemeral_.secret, remote_)) return std::nullopt;  // es
    encrypt(self_.open.data(), self_.open.size(), out);             // s
    if (!mix_key(self_.secret, remote_)) return std::nullopt;       // ss
  } else {
    if (!mix_key(ephemeral_.secret, remote_ephemeral_) || !mix_key(ephemeral_.secret, remote_)) return std::nullopt;  // ee, se
  }
  encrypt(raw(text), text.size(), out);
  return out;
}

std::optional<std::string> Handshake::read(const std::uint8_t* data, std::size_t size) {
  const std::size_t head = remote_ephemeral_.size() + (opener_ ? 0 : remote_.size() + kTagSize);
  if (size < head + kTagSize) return std::nullopt;
  std::copy_n(data, remote_ephemeral_.size(), remote_ephemeral_.begin());
  mix_hash(data, remote_ephemeral_.size());
  if (opener_) {
    if (!mix_key(ephemeral_.secret, remote_ephemeral_) || !mix_key(self_.secret, remote_ephemeral_)) return std::nullopt;  // ee, se
  } else {
    if (!mix_key(self_.secret, remote_ephemeral_)) return std::nullopt;                                              // es
    if (!decrypt(data + remote_ephemeral_.size(), remote_.size() + kTagSize, remote_.data())) return std::nullopt;  // s
    if (!mix_key(self_.secret, remote_)) return std::nullopt;                                                        // ss
  }
  std::string text(size - head - kTagSize, '\0');
  if (!decrypt(data + head, size - head, reinterpret_cast<std::uint8_t*>(text.data()))) return std::nullopt;
  return text;
}

std::pair<Key, Key> Handshake::split() const {
  auto [opener, accepter] = hkdf(chain_, nullptr, 0);
  return opener_ ? std::pair{opener, accepter} : std::pair{accepter, opener};
}

}  // namespace srf_engine::net
