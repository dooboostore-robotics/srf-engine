#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "../src/net/noise.hpp"
#include "srf_engine/util/hash.hpp"
#include "test_framework.hpp"

using namespace srf_engine::net;

namespace {
using Bytes = Handshake::Bytes;
Bytes bytes(const std::string& hex) {
  Bytes out;
  for (std::size_t i = 0; i + 1 < hex.size(); i += 2) out.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  return out;
}
Key key(const std::string& hex) {
  Key out{};
  const auto all = bytes(hex);
  std::copy_n(all.begin(), out.size(), out.begin());
  return out;
}
std::string text(const std::string& hex) {
  const auto all = bytes(hex);
  return {all.begin(), all.end()};
}
std::string hex(const Bytes& data) { return srf_engine::hash::hex(data.data(), data.size()); }
Bytes sealed(CipherState& cipher, const std::string& plain) {
  Bytes out(plain.size() + kTagSize);
  cipher.seal(reinterpret_cast<const std::uint8_t*>(plain.data()), plain.size(), out.data());
  return out;
}
bool opens(CipherState& cipher, const Bytes& data, const std::string& plain) {
  std::string out(data.size() - kTagSize, '\0');
  return cipher.open(data.data(), data.size(), reinterpret_cast<std::uint8_t*>(out.data())) && out == plain;
}
}  // namespace

// 다른 구현이 만든 공개 시험값: cacophony (Haskell) 의 vectors/cacophony.txt 에서 "Noise_IK_25519_ChaChaPoly_SHA256" 항목 하나 (Unlicense, https://github.com/haskell-cryptography/cacophony)
SRF_TEST(noise_matches_the_published_vector) {
  const std::string prologue = text("4a6f686e2047616c74");
  const KeyPair i = key_pair(key("e61ef9919cde45dd5f82166404bd08e38bceb5dfdfded0a34c8df7ed542214d1"));
  const KeyPair r = key_pair(key("4a3acbfdb163dec651dfa3194dece676d437029c62a408b4c5ea9114246e4893"));
  CHECK(r.open == key("31e0303fd6418d2f8c0e78b91f22e8caed0fbe48656dcf4767e4834f701b8f62"));
  Handshake opener(true, i, r.open, prologue, key("893e28b9dc6ca8d611ab664754b8ceb7bac5117349a4439a6b0569da977c464a"));
  Handshake accepter(false, r, {}, prologue, key("bbdb4cdbd309f1a1f2e1456967fe288cadd6f712d65dc7b7793d5e63da6b375b"));
  const std::vector<std::pair<std::string, std::string>> messages = {
      {"4c756477696720766f6e204d69736573",
       "ca35def5ae56cec33dc2036731ab14896bc4c75dbb07a61f879f8e3afa4c7944718da798efbcd91528520204f904b9bd6c7413dccdc214d951e15253e39987f18146e8cd0873654207148333479d4d16c289f0294b29960a72f48e0b7bba2e89083169825e59642148d492020664ccf7"},
      {"4d757272617920526f746862617264",
       "95ebc60d2b1fa672c1f46a8aa265ef51bfe38e7ccb39ec5be34069f1448088435361e70b2ed446e6c9ec387d1d6b3b840f194e373979d241b203c4acafccf5"},
      {"462e20412e20486179656b",
       "050e9f3c8fac16b68dbce8f8c4bfbf6617c897f9ada4aa29aa19c8"},
      {"4361726c204d656e676572",
       "344233a6cabb7141d80f3da2fedc311d9646bbb0f505afe403a667"},
      {"4a65616e2d426170746973746520536179",
       "62cdeeb172ad7ade7aa7d9e069da5790f12331bfa00177787a1d0810c67dc3b2b4"},
      {"457567656e2042f6686d20766f6e2042617765726b",
       "029bead1b40992327044d409d9a1f3ad8f36c3c452775d557e18bbeb2e8dfcead32d514024"},
  };
  const auto first = opener.write(text(messages[0].first));
  CHECK(first && hex(*first) == messages[0].second);
  CHECK(accepter.read(first->data(), first->size()) == text(messages[0].first) && accepter.remote() == i.open);
  const auto second = accepter.write(text(messages[1].first));
  CHECK(second && hex(*second) == messages[1].second);
  CHECK(opener.read(second->data(), second->size()) == text(messages[1].first));
  const Key hash = key("0b0f68fb0c27e03ce9b97565995ed4838cc0581b762ef72b062f6a546419fad7");
  CHECK(opener.hash() == hash && accepter.hash() == hash);
  const auto [i_out, i_in] = opener.split();
  const auto [r_out, r_in] = accepter.split();
  CipherState to_r(i_out), at_r(r_in), to_i(r_out), at_i(i_in);
  for (std::size_t n = 2; n < messages.size(); ++n) {
    auto& from = n % 2 == 0 ? to_r : to_i;
    auto& at = n % 2 == 0 ? at_r : at_i;
    const auto got = sealed(from, text(messages[n].first));
    CHECK_EQ(messages[n].second, hex(got));
    CHECK(opens(at, got, text(messages[n].first)));
  }
}

SRF_TEST(noise_refuses_wrong_keys_and_changed_messages) {
  const KeyPair i = key_pair(random_key()), r = key_pair(random_key()), other = key_pair(random_key());
  const auto first = [&](const Key& to, const std::string& about) { return *Handshake(true, i, to, about).write("pc"); };
  const auto reads = [&](const KeyPair& self, const Bytes& data) { return Handshake(false, self, {}, "link").read(data.data(), data.size()); };
  CHECK(reads(r, first(r.open, "link")) == "pc");
  CHECK(!reads(other, first(r.open, "link")) && !reads(r, first(other.open, "link")) && !reads(r, first(r.open, "session")));
  auto message = first(r.open, "link");
  for (std::size_t at = 0; at < message.size(); at += 7) {
    auto changed = message;
    changed[at] ^= 1;
    CHECK(!reads(r, changed));
  }
  for (std::size_t size = 0; size < message.size(); ++size) CHECK(!reads(r, Bytes(message.begin(), message.begin() + static_cast<std::ptrdiff_t>(size))));
  // 상대의 비밀키 없이는 2 를 만들지 못한다 (공개키만 안다)
  Handshake opener(true, i, r.open, "link");
  (void)opener.write();
  Handshake fake(false, KeyPair{other.secret, r.open}, {}, "link");
  const auto asked = first(r.open, "link");
  CHECK(!fake.read(asked.data(), asked.size()));
  // 누구와 셈해도 같은 값이 나오는 나쁜 공개키
  Key one{};
  one[0] = 1;
  for (const Key& bad : {Key{}, one}) CHECK(!Handshake(true, i, bad, "link").write());
  Bytes zero(96 + 16, 0);
  CHECK(!reads(r, zero));
}

SRF_TEST(cipher_numbers_never_repeat) {
  const Key key = random_key();
  CipherState out(key), in(key);
  const auto a = sealed(out, "same"), b = sealed(out, "same"), c = sealed(out, "same");
  CHECK(a != b && b != c && a != c);
  auto flipped = a;
  flipped[2] ^= 1;
  CHECK(!opens(in, flipped, "same") && !opens(in, b, "same"));  // 바뀐 것 · 앞의 것이 빠진 것
  CHECK(opens(in, a, "same") && !opens(in, a, "same"));         // 두 번 온 것
  CHECK(!opens(in, c, "same") && opens(in, b, "same") && opens(in, c, "same"));
}
