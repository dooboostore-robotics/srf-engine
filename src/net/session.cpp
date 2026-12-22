#include "session.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <utility>

namespace srf_engine::net {

namespace {
constexpr std::uint8_t kScheme = 1;       // 확인 방식 번호. 다른 번호는 받지 않는다 (낮추라는 요청도)
constexpr std::size_t kNonce = 32;        // random_hex(16)
constexpr const char* kListChannel = "list";
enum class Step : std::uint8_t { Open = 1, Accept = 2, List = 3, Refuse = 4 };

std::string bytes(const hash::Sha256& digest) { return {digest.begin(), digest.end()}; }
std::string u64_text(std::uint64_t value) {
  std::string out(8, '\0');
  for (int i = 0; i < 8; ++i) out[static_cast<std::size_t>(i)] = static_cast<char>(value >> (8 * i));
  return out;
}
std::string mac(const std::string& key, const std::string& label, const std::string& text) { return bytes(hash::hmac_sha256(key, label + '\0' + text)); }
Sessions::Bytes message(Step step, const std::string& text = {}) {
  Sessions::Bytes out{kScheme, static_cast<std::uint8_t>(step)};
  out.insert(out.end(), text.begin(), text.end());
  return out;
}
}  // namespace

void write_seal(RpcWriter& writer, const Seal& seal) {
  writer.u32(seal.session);
  writer.u64(seal.number);
  for (const auto byte : seal.tag) writer.u8(byte);
}

Seal read_seal(RpcReader& reader) {
  Seal seal;
  seal.session = reader.u32();
  seal.number = reader.u64();
  for (auto& byte : seal.tag) byte = reader.u8();
  return seal;
}

hash::Sha256 digest_of(std::initializer_list<std::string_view> parts) {
  std::string all;
  for (const auto part : parts) all += bytes(hash::sha256(part));
  return hash::sha256(all);
}

Sessions::Sessions(std::uint64_t self, std::string token, std::function<double()> clock)
    : self_(self), psk_(token.empty() ? std::string() : bytes(hash::hmac_sha256(token, "srf app"))), clock_(std::move(clock)) {}

std::string Sessions::transcript(std::uint64_t opener, std::uint64_t accepter, const std::string& nonces) const {
  return std::string(1, static_cast<char>(kScheme)) + u64_text(opener) + u64_text(accepter) + nonces;
}

Sessions::Session Sessions::derive(const std::string& psk, bool mine, const std::string& transcript) const {
  Session session;
  session.mine = mine;
  session.heard = clock_();
  const std::string id = mac(psk, "session", transcript);
  std::memcpy(&session.id, id.data(), sizeof(session.id));
  const std::string opener = mac(psk, "key opener", transcript), accepter = mac(psk, "key accepter", transcript);
  session.out = mine ? accepter : opener;
  session.in = mine ? opener : accepter;
  return session;
}

Sessions::Bytes Sessions::open(std::uint64_t app, const std::string& token) {
  const std::string psk = bytes(hash::hmac_sha256(token, "srf app"));
  std::lock_guard<std::mutex> lock(mutex_);
  auto& opening = opening_[app];
  // 답을 기다리는 동안은 같은 요청을 다시 낸다 — 매번 새로 만들면 왕복이 다시 여는 간격보다 긴 길에서는 답이 늘 늦는다
  if (opening.psk != psk || clock_() - opening.at > kOpening) opening = {hash::random_hex(kNonce / 2), psk, clock_()};
  return message(Step::Open, opening.nonce + mac(psk, "open", transcript(self_, app, opening.nonce)));
}

Sessions::Received Sessions::receive(std::uint64_t from, const Bytes& body) {
  Received out;
  if (body.size() < 2) return out;
  const auto step = static_cast<Step>(body[1]);
  const std::string text(body.begin() + 2, body.end());
  const auto refuse = [&](Refusal why, const std::string& about) { out.reply = message(Step::Refuse, std::string(1, static_cast<char>(why)) + about); };
  if (step == Step::Open) {
    if (text.size() != kNonce + 32 && body[0] == kScheme) return out;
    const std::string nonce = text.substr(0, kNonce);
    if (body[0] != kScheme) return refuse(Refusal::Scheme, nonce), out;
    if (psk_.empty()) return refuse(Refusal::NoToken, nonce), out;
    if (!hash::equal(text.substr(kNonce), mac(psk_, "open", transcript(from, self_, nonce)))) return refuse(Refusal::WrongToken, nonce), out;
    const std::string mine = hash::random_hex(kNonce / 2), both = transcript(from, self_, nonce + mine);
    Session session = derive(psk_, true, both);
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t waiting = 0;
    for (const auto& [app, list] : sessions_) waiting += static_cast<std::size_t>(std::count_if(list.begin(), list.end(), [](const Session& s) { return !s.confirmed; }));
    if (waiting >= kMaxOpening) return out;
    auto& list = sessions_[from];
    if (std::count_if(list.begin(), list.end(), [](const Session& s) { return !s.confirmed; }) >= static_cast<std::ptrdiff_t>(kMaxPerApp)) {
      list.erase(std::next(std::find_if(list.rbegin(), list.rend(), [](const Session& s) { return !s.confirmed; })).base());  // 가장 오래 기다린 것
    }
    list.push_front(std::move(session));
    out.reply = message(Step::Accept, nonce + mine + mac(psk_, "accept", both));
    return out;
  }
  if (body[0] != kScheme) return out;
  if (step == Step::Accept) {
    if (text.size() != 2 * kNonce + 32) return out;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = opening_.find(from);
    if (found == opening_.end() || !hash::equal(text.substr(0, kNonce), found->second.nonce)) return out;
    const std::string both = transcript(self_, from, text.substr(0, 2 * kNonce));
    if (!hash::equal(text.substr(2 * kNonce), mac(found->second.psk, "accept", both))) return out;
    Session session = derive(found->second.psk, false, both);
    session.confirmed = true;
    opening_.erase(found);
    auto& list = sessions_[from];
    list.push_front(std::move(session));
    int kept = 0;  // 앞의 것 몇은 남긴다: 상대가 그 키로 이미 보낸 것이 오는 중이다
    list.erase(std::remove_if(list.begin(), list.end(), [&](const Session& s) { return !s.mine && ++kept > 4; }), list.end());
    out.opened = true;
    return out;
  }
  if (step == Step::List) {
    if (text.size() < kSealSize) return out;
    RpcReader reader(reinterpret_cast<const std::uint8_t*>(text.data()), kSealSize);
    const Seal seal = read_seal(reader);
    std::string list = text.substr(kSealSize);
    out.trust = check(from, kListChannel, digest_of({list}), seal);
    if (out.trust != Trust::None) {
      out.list = std::move(list);
      return out;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (find(from, seal.session) == nullptr) refuse(Refusal::Unknown, text.substr(0, 4));  // 이쪽이 그 세션을 잊었다: 다시 열게
    return out;
  }
  if (step == Step::Refuse && !text.empty()) {
    const auto why = static_cast<Refusal>(text[0]);
    std::lock_guard<std::mutex> lock(mutex_);
    if (why == Refusal::Unknown) {
      std::uint32_t id = 0;
      if (text.size() != 5) return out;
      std::memcpy(&id, text.data() + 1, sizeof(id));
      if (const auto* session = find(from, id); session != nullptr && !session->mine) out.refused = why;
      return out;
    }
    const auto found = opening_.find(from);  // 내가 보낸 요청의 nonce 를 되돌려야 한다 (길 밖의 App 이 거짓 거절을 지어내지 못하게)
    if (found == opening_.end() || text.substr(1) != found->second.nonce) return out;
    opening_.erase(found);
    out.refused = why;
  }
  return out;
}

std::vector<Sessions::Bytes> Sessions::lists(std::uint64_t app, const std::string& text) {
  const auto digest = digest_of({text});
  std::vector<Bytes> out;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = sessions_.find(app);
  if (found == sessions_.end()) return out;
  bool done[2] = {false, false};  // 방향마다 가장 새것에만
  for (auto& session : found->second) {
    if (!session.confirmed || std::exchange(done[session.mine ? 1 : 0], true)) continue;
    RpcWriter writer;
    write_seal(writer, stamp(session, kListChannel, digest));
    out.push_back(message(Step::List, std::string(writer.data.begin(), writer.data.end()) + text));
  }
  return out;
}

Sessions::Session* Sessions::find(std::uint64_t app, std::uint32_t id) {
  const auto found = sessions_.find(app);
  if (found == sessions_.end()) return nullptr;
  for (auto& session : found->second)
    if (session.id == id) return &session;
  return nullptr;
}

Sessions::Session* Sessions::outgoing(std::uint64_t app) {
  const auto found = sessions_.find(app);
  if (found == sessions_.end()) return nullptr;
  Session* mine = nullptr;
  for (auto& session : found->second) {
    if (!session.confirmed) continue;
    if (!session.mine) return &session;
    if (mine == nullptr) mine = &session;
  }
  return mine;
}

Seal Sessions::stamp(Session& session, const std::string& channel, const hash::Sha256& digest) {
  Seal seal;
  seal.session = session.id;
  seal.number = ++session.sent[channel];
  const std::string tag = mac(session.out, channel, u64_text(seal.number) + bytes(digest));
  std::copy_n(tag.begin(), seal.tag.size(), seal.tag.begin());
  return seal;
}

std::optional<Seal> Sessions::seal(std::uint64_t app, const std::string& channel, const hash::Sha256& digest) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto* session = outgoing(app);
  return session == nullptr ? std::nullopt : std::optional<Seal>(stamp(*session, channel, digest));
}

Trust Sessions::check(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal) {
  std::lock_guard<std::mutex> lock(mutex_);
  return verify(app, channel, digest, seal);
}

Trust Sessions::verify(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal) {
  auto* session = seal.present() ? find(app, seal.session) : nullptr;
  if (session == nullptr) return Trust::None;
  const std::string tag = mac(session->in, channel, u64_text(seal.number) + bytes(digest));
  if (!hash::equal({tag.data(), seal.tag.size()}, {reinterpret_cast<const char*>(seal.tag.data()), seal.tag.size()})) return Trust::None;
  const double now = clock_();
  if (session->received.size() >= kMaxChannels && session->received.count(channel) == 0) return Trust::None;
  auto& lane = session->received[channel];
  if (seal.number > lane.last) {
    for (std::uint64_t skipped = std::max(lane.last + 1, seal.number > 64 ? seal.number - 64 : 1); skipped < seal.number; ++skipped) lane.missing[skipped] = now;
    lane.last = seal.number;
    for (auto it = lane.missing.begin(); it != lane.missing.end();) it = now - it->second > kLate || lane.missing.size() > 64 ? lane.missing.erase(it) : std::next(it);
  } else {
    const auto late = lane.missing.find(seal.number);
    if (late == lane.missing.end() || now - late->second > kLate) return Trust::None;
    lane.missing.erase(late);
  }
  session->heard = now;
  const bool mine = session->mine;
  if (!session->confirmed) {
    session->confirmed = true;  // 여는 쪽이 정말 키를 안다. 이보다 앞서 연 것 중 바로 앞의 하나만 남긴다 (그 키로 보낸 것이 오는 중이다)
    auto& list = sessions_[app];
    int kept = 0;
    list.erase(std::remove_if(list.begin(), list.end(), [&](const Session& s) { return s.mine && s.confirmed && ++kept > 4; }), list.end());
  }
  return mine ? Trust::Mine : Trust::Theirs;
}

std::optional<Seal> Sessions::answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto* session = find(app, request.session);
  if (session == nullptr) return std::nullopt;
  Seal seal = request;
  const std::string tag = mac(session->out, "answer", u64_text(request.number) + std::string(request.tag.begin(), request.tag.end()) + bytes(digest));
  std::copy_n(tag.begin(), seal.tag.size(), seal.tag.begin());
  return seal;
}

bool Sessions::check_answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest, const Seal& seal) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto* session = find(app, request.session);
  if (session == nullptr || seal.session != request.session || seal.number != request.number) return false;
  const std::string tag = mac(session->in, "answer", u64_text(request.number) + std::string(request.tag.begin(), request.tag.end()) + bytes(digest));
  return hash::equal({tag.data(), seal.tag.size()}, {reinterpret_cast<const char*>(seal.tag.data()), seal.tag.size()});
}

bool Sessions::has(std::uint64_t app) {
  std::lock_guard<std::mutex> lock(mutex_);
  return outgoing(app) != nullptr;
}

bool Sessions::opened(std::uint64_t app) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto* session = outgoing(app);
  return session != nullptr && !session->mine;
}

bool Sessions::vouched(std::uint64_t app) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = sessions_.find(app);
  return found != sessions_.end() && std::any_of(found->second.begin(), found->second.end(), [](const Session& s) { return s.mine && s.confirmed; });
}

std::vector<std::uint64_t> Sessions::apps() {
  std::vector<std::uint64_t> out;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [app, list] : sessions_)
    if (outgoing(app) != nullptr) out.push_back(app);
  return out;
}

void Sessions::expire() {
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = clock_();
  for (auto it = opening_.begin(); it != opening_.end();) it = now - it->second.at > kOpening ? opening_.erase(it) : std::next(it);
  for (auto it = sessions_.begin(); it != sessions_.end();) {
    auto& list = it->second;
    list.erase(std::remove_if(list.begin(), list.end(), [&](const Session& s) { return now - s.heard > (s.confirmed ? kIdle : kOpening); }), list.end());
    it = list.empty() ? sessions_.erase(it) : std::next(it);
  }
}

}  // namespace srf_engine::net
