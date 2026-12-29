#include "session.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/net/received.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace srf_engine::net {

namespace {
constexpr std::uint8_t kScheme = 2;  // 확인 방식 번호 (1: 토큰, 2: Noise_IK). 다른 번호는 받지 않는다 (낮추라는 요청도)
constexpr std::size_t kEcho = 32;  // Open 의 앞머리 (일회용 공개키): 거절이 되돌린다
constexpr const char* kListChannel = "list";
enum class Step : std::uint8_t { Open = 1, Accept = 2, List = 3, Refuse = 4 };

std::string bytes(const hash::Sha256& digest) { return {digest.begin(), digest.end()}; }
std::string u64_text(std::uint64_t value) {
  std::string out(8, '\0');
  for (int i = 0; i < 8; ++i) out[static_cast<std::size_t>(i)] = static_cast<char>(value >> (8 * i));
  return out;
}
std::string mac(const std::string& key, const std::string& label, const std::string& text) { return bytes(hash::hmac_sha256(key, label + '\0' + text)); }
std::string about_session(std::uint64_t opener, std::uint64_t accepter) {
  const auto digest = digest_of({"srf session", {reinterpret_cast<const char*>(&kScheme), 1}, u64_text(opener), u64_text(accepter)});
  return bytes(digest);
}
std::string text_of(const Handshake::Bytes& data) { return {data.begin(), data.end()}; }
std::string view_of(const Key& key) { return {key.begin(), key.end()}; }
Sessions::Bytes message(Step step, const std::string& text = {}) {
  Sessions::Bytes out{kScheme, static_cast<std::uint8_t>(step)};
  out.insert(out.end(), text.begin(), text.end());
  return out;
}
}  // namespace

std::optional<std::regex> parse_name_regex(const std::string& text, const std::string& where) {
  if (text.empty() || text.front() != '/') return std::nullopt;
  if (text.size() < 2 || text.back() != '/') throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.a_text_that_starts_with", where.c_str(), text.c_str());
  if (text.size() == 2) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.the_regex_is_empty_all", where.c_str(), text.c_str());
  if (text.find("/:", 1) != std::string::npos) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.takes_no_node", where.c_str(), text.c_str());  // "/pa.*/:/lidar.*/" 를 regex 하나로 읽으면 아무것도 맞지 않는다
  auto flags = std::regex::ECMAScript | std::regex::optimize;
#ifdef __GLIBCXX__
  flags |= std::regex_constants::__polynomial;  // 이름은 상대가 보내는 글이다: "(a+)+b" 같은 regex 에도 지수 시간이 걸리지 않게 (역참조는 오류). libc++ 는 스스로 멈춘다 (error_complexity)
#endif
  try {
    return std::regex(text.substr(1, text.size() - 2), flags);
  } catch (const std::regex_error& error) {
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.wrong_regex", where.c_str(), text.c_str(), error.what());
  }
}

bool fits(const std::string& name, const std::regex& regex) {
  if (name.empty() || name.size() > kMaxMatchedName) return false;
  try {
    return std::regex_match(name, regex);
  } catch (const std::regex_error&) {
    return false;
  }
}

std::string shown(const std::string& name) {
  std::string out = name.substr(0, kMaxMatchedName);
  std::replace_if(out.begin(), out.end(), [](unsigned char c) { return c < 0x20 || c == 0x7f; }, '?');
  return out;
}

Door::Door(const std::vector<PeerClient>& clients) {
  for (const auto& client : clients) {
    const std::string where = "clients[" + std::to_string(lines_.size()) + "]";
    if (client.names.empty() || std::count(client.names.begin(), client.names.end(), "") != 0) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.a_name_is_empty", where.c_str());
    if (client.public_keys.empty()) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.the_public_key_is_missing", where.c_str(), client.names.front().c_str());
    Line line;
    for (const auto& key : client.public_keys) line.keys.push_back(parse_public_key(key, where + " '" + client.names.front() + "'"));
    for (const auto& name : client.names) {
      line.names.push_back({name, parse_name_regex(name, where)});
      if (line.names.back().regex) continue;
      check_app_name(name);
      if (const std::size_t above = line_of(name); above < lines_.size())
        throw i18n::ErrorOf<std::invalid_argument>("srf-engine.session.is_never_used_above_fits", where.c_str(), name.c_str(), lines_[above].names.front().text.c_str());
    }
    lines_.push_back(std::move(line));
  }
}

std::size_t Door::line_of(const std::string& name) const {
  return static_cast<std::size_t>(std::find_if(lines_.begin(), lines_.end(), [&](const Line& line) {
    return std::any_of(line.names.begin(), line.names.end(), [&](const Name& one) { return one.regex ? fits(name, *one.regex) : one.text == name; });
  }) - lines_.begin());
}

std::optional<std::size_t> Door::admits(const std::string& name, const Key& key) const {
  const std::size_t line = line_of(name);
  if (line == lines_.size() || std::find(lines_[line].keys.begin(), lines_[line].keys.end(), key) == lines_[line].keys.end()) return std::nullopt;
  return line;
}

std::string Door::refusal(const std::string& name, const Key& key) const {
  const std::size_t line = line_of(name);
  return "'" + shown(name) + (line == lines_.size() ? "' is not a name in network.clients" : "' has another key than line " + std::to_string(line + 1) + " of network.clients") + " (the key it gave: " + public_key_text(key) + ". Before you accept it, compare it with srf key show on that machine)";
}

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

std::uint32_t key_mark(const Key& open) {
  const auto digest = digest_of({"srf app id", view_of(open)});
  return RpcReader(digest.data(), sizeof(std::uint32_t)).u32();
}

Sessions::Sessions(std::uint64_t self, std::string name, const KeyPair& keys, const Door& door, std::function<double()> clock) : self_(self), name_(std::move(name)), keys_(keys), door_(door), clock_(std::move(clock)) {}

bool Sessions::clashes(const std::deque<Session>& list, const std::string& peer) {
  return std::any_of(list.begin(), list.end(), [&](const Session& s) { return s.confirmed && s.peer != peer; });
}

Sessions::Session Sessions::derive(const Handshake& noise, bool mine, std::string peer) const {
  Session session;
  session.peer = std::move(peer);
  session.mine = mine;
  session.heard = clock_();
  std::memcpy(&session.id, noise.hash().data(), sizeof(session.id));
  const auto [out, in] = noise.split();
  session.out = mac(view_of(out), "seal", {}), session.in = mac(view_of(in), "seal", {});  // Noise 의 키를 다른 셈 (HMAC) 에 바로 쓰지 않는다
  return session;
}

Sessions::Bytes Sessions::open(std::uint64_t app, const Key& remote, const std::string& expected) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& opening = opening_[app];
  // 답을 기다리는 동안은 같은 요청을 다시 낸다 — 매번 새로 만들면 왕복이 다시 여는 간격보다 긴 길에서는 답이 늘 늦는다
  if (!opening.noise || opening.remote != remote || clock_() - opening.at > kOpening) {
    opening = {remote, std::optional<Handshake>(std::in_place, true, keys_, remote, about_session(self_, app)), {}, {}, clock_()};
    if (auto request = opening.noise->write(name_)) opening.request = std::move(*request);  // 나쁜 공개키면 빈 것: 상대가 거절한다
  }
  opening.expected = expected;
  return message(Step::Open, text_of(opening.request));
}

Sessions::Received Sessions::receive(std::uint64_t from, const Bytes& body) {
  Received out;
  if (body.size() < 2) return out;
  const auto step = static_cast<Step>(body[1]);
  const std::string text(body.begin() + 2, body.end());
  const auto refuse = [&](Refusal why, const std::string& about) { out.reply = message(Step::Refuse, std::string(1, static_cast<char>(why)) + about); };
  if (step == Step::Open) {
    const std::string echo = text.substr(0, kEcho);
    if (body[0] != kScheme) return refuse(Refusal::Scheme, echo), out;
    if (text.size() > kEcho + sizeof(Key) + 2 * kTagSize + kMaxMatchedName) return out;
    Handshake noise(false, keys_, {}, about_session(from, self_));
    const auto name = noise.read(body.data() + 2, body.size() - 2);
    if (!name) return out.denied = "cannot be opened: the other App has a wrong public key for this App (the right one: " + public_key_text(keys_.open) + ")", refuse(Refusal::Denied, echo), out;
    const auto line = door_.admits(*name, noise.remote());
    if (!line) return out.denied = door_.refusal(*name, noise.remote()), refuse(Refusal::Denied, echo), out;
    const auto accept = noise.write(name_);
    if (!accept) return out;
    Session session = derive(noise, true, *name);
    session.line = *line;
    const auto waits = [&](const Session& s) { return !s.confirmed && s.line == *line; };
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t waiting = 0;
    for (const auto& [app, list] : sessions_) waiting += static_cast<std::size_t>(std::count_if(list.begin(), list.end(), waits));
    if (waiting >= kMaxOpening) return out;
    auto& list = sessions_[from];
    if (clashes(list, *name)) return out.denied = "'" + shown(*name) + "' wants to connect with the id of an App of another name", out;
    if (std::count_if(list.begin(), list.end(), waits) >= static_cast<std::ptrdiff_t>(kMaxPerApp)) {
      list.erase(std::next(std::find_if(list.rbegin(), list.rend(), waits)).base());  // 가장 오래 기다린 것
    }
    list.push_front(std::move(session));
    out.reply = message(Step::Accept, text_of(*accept));
    return out;
  }
  if (body[0] != kScheme) return out;
  if (step == Step::Accept) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = opening_.find(from);
    if (found == opening_.end() || !found->second.noise) return out;
    Handshake noise = *found->second.noise;  // 복사: 지어낸 답이 기다리는 것을 망치지 못하게
    const auto read = noise.read(body.data() + 2, body.size() - 2);
    if (!read || read->size() > kMaxMatchedName) return out;
    const std::string& name = *read;
    auto& list = sessions_[from];
    if ((!found->second.expected.empty() && name != found->second.expected) || clashes(list, name)) return out.denied = "the App with the public key of '" + shown(found->second.expected) + "' gives another name: '" + shown(name) + "'", out;
    Session session = derive(noise, false, name);
    session.confirmed = true;
    detail::remember_app(from, name, true);
    opening_.erase(found);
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
    const auto found = opening_.find(from);  // 내가 보낸 요청의 앞머리를 되돌려야 한다 (길 밖의 App 이 거짓 거절을 지어내지 못하게)
    if (found == opening_.end() || text.substr(1) != text_of(found->second.request).substr(0, kEcho)) return out;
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
  if (!session->confirmed && clashes(sessions_[app], session->peer)) return Trust::None;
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
    detail::remember_app(app, session->peer, true);  // 이 메시지를 처리하기 전에: 이름은 소문이 아니라 키가 정한다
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
