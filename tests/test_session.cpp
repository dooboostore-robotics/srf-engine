// 목록 (clients) 이 있는 App 과 끝에서 끝까지 (src/net/session.hpp): 세션 기계만 따로, 그리고 가운데 App (중계) 이 나쁜 짓을 할 때
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "../src/net/session.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"
#include "test_console.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::Context;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;

namespace {

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }
KeyPair pair(const std::string& who) { return key_pair(parse_secret_key(secret_key(who), who)); }

const Door kOpen{{}};      // 붙어 가기만 하는 App
const Door kDoor{{{{"viz"}, {public_key("viz")}}}};
struct Pair {  // I (id 1, viz) 가 R (id 2, robot) 에게 세션을 연다
  double now = 100.0;
  Sessions opener{1, "viz", pair("viz"), kOpen, [this] { return now; }}, accepter{2, "robot", pair("robot"), kDoor, [this] { return now; }};
  bool open() {
    const auto accept = accepter.receive(1, opener.open(2, pair("robot").open));
    return accept.reply && opener.receive(2, *accept.reply).opened;
  }
  std::string list(const std::string& text) {  // I 의 구독 목록이 R 에
    std::string got;
    for (const auto& body : opener.lists(2, text)) got += accepter.receive(1, body).list.value_or("");
    return got;
  }
};
const auto kBody = digest_of({"body"});

}  // namespace

SRF_TEST(session_opens_and_seals_both_ways) {
  Pair p;
  CHECK(!p.opener.has(2) && !p.opener.seal(2, "topic a", kBody));
  CHECK(p.open());
  CHECK(p.opener.opened(2) && !p.accepter.has(1));  // 여는 쪽의 첫 도장이 와야 받는 쪽이 쓴다
  CHECK_EQ(std::string("scan"), p.list("scan"));
  CHECK(p.accepter.has(1) && !p.accepter.opened(1));
  CHECK(p.accepter.check(1, "topic a", kBody, *p.opener.seal(2, "topic a", kBody)) == Trust::Mine);
  CHECK(p.opener.check(2, "topic b", kBody, *p.accepter.seal(1, "topic b", kBody)) == Trust::Theirs);
  const auto request = *p.opener.seal(2, "call x", kBody);
  CHECK(p.accepter.check(1, "call x", kBody, request) == Trust::Mine);
  const auto answer = *p.accepter.answer(1, request, digest_of({"yes"}));
  CHECK(p.opener.check_answer(2, request, digest_of({"yes"}), answer));
  CHECK(!p.opener.check_answer(2, request, digest_of({"no"}), answer));
  CHECK(!p.opener.check_answer(2, *p.opener.seal(2, "call x", kBody), digest_of({"yes"}), answer));  // 다른 요청의 답
  const auto other = *p.opener.seal(2, "call y", kBody);
  CHECK_EQ(request.number, other.number);
  CHECK(!p.opener.check_answer(2, other, digest_of({"yes"}), answer));  // 다른 서비스의, 번호가 같은 요청의 답
}

SRF_TEST(session_accept_may_be_slower_than_the_next_try) {
  Pair p;
  const auto slow = p.accepter.receive(1, p.opener.open(2, pair("robot").open));
  p.now += 1.0;
  (void)p.opener.open(2, pair("robot").open);  // 답이 아직이라 다시 연다
  CHECK(p.opener.receive(2, *slow.reply).opened);
  CHECK(p.list("x") == "x");
}

SRF_TEST(session_rejects_what_a_bad_relay_can_do) {
  Pair p;
  CHECK(p.open() && p.list("x") == "x");
  const auto seal = *p.opener.seal(2, "topic cmd_vel", kBody);
  CHECK(p.accepter.check(1, "topic cmd_vel", digest_of({"changed"}), seal) == Trust::None);  // 본문을 바꾼다
  CHECK(p.accepter.check(1, "topic goal", kBody, seal) == Trust::None);                      // 다른 토픽에 붙인다
  CHECK(p.accepter.check(3, "topic cmd_vel", kBody, seal) == Trust::None);                   // 다른 App 이 보낸 것으로
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, {}) == Trust::None);                     // 도장을 뗀다
  auto next = seal;
  ++next.number;
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, next) == Trust::None);  // 번호만 올려 다시 보낸다
  CHECK(p.opener.check(2, "topic cmd_vel", kBody, seal) == Trust::None);    // 보낸 쪽에 되돌린다 (방향마다 키가 다르다)
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, seal) == Trust::Mine);
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, seal) == Trust::None);  // 다시 보낸다
  // 받는 App 이 둘: 한 App 의 도장을 다른 App 것에 옮긴다
  Sessions other{3, "robot", pair("robot"), kDoor, [&] { return p.now; }};  // 열쇠가 같아도 세션 키가 다르다
  const auto accept = other.receive(1, p.opener.open(3, pair("robot").open));
  CHECK(p.opener.receive(3, *accept.reply).opened);
  for (const auto& body : p.opener.lists(3, "")) CHECK(other.receive(1, body).list.has_value());
  CHECK(other.check(1, "topic cmd_vel", kBody, *p.opener.seal(2, "topic cmd_vel", kBody)) == Trust::None);
  CHECK(other.check(1, "topic cmd_vel", kBody, *p.opener.seal(3, "topic cmd_vel", kBody)) == Trust::Mine);
  // 쥐고 있다가 나중에 보낸다: 엇갈린 것은 잠깐만 받는다
  const auto held = *p.opener.seal(2, "topic cmd_vel", kBody), swapped = *p.opener.seal(2, "topic cmd_vel", kBody);
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, *p.opener.seal(2, "topic cmd_vel", kBody)) == Trust::Mine);
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, swapped) == Trust::Mine);
  p.now += Sessions::kLate + 0.1;
  CHECK(p.accepter.check(1, "topic cmd_vel", kBody, held) == Trust::None);
}

SRF_TEST(session_open_needs_the_right_key_and_scheme) {
  Pair p;
  const auto wrong = p.accepter.receive(1, p.opener.open(2, pair("other").open));
  CHECK(p.opener.receive(2, *wrong.reply).refused == Refusal::Denied);
  auto older = p.opener.open(2, pair("robot").open);
  older[0] = 0;  // 확인 방식을 낮춘다
  CHECK(p.opener.receive(2, *p.accepter.receive(1, older).reply).refused == Refusal::Scheme);
  Sessions nobody{4, "nobody", pair("robot"), kOpen, [&] { return p.now; }};  // 목록이 비었다: 아무도
  CHECK(p.opener.receive(4, *nobody.receive(1, p.opener.open(4, pair("robot").open)).reply).refused == Refusal::Denied);
  // 내가 보낸 요청에 대한 거절이 아니면 듣지 않는다
  Pair q;
  const auto request = q.opener.open(2, pair("robot").open);
  CHECK(!q.opener.receive(2, *wrong.reply).refused);
  CHECK(q.opener.receive(2, *q.accepter.receive(1, request).reply).opened);
  // 답을 바꾼다: 받는 쪽을 가장할 수 없다
  auto forged = q.accepter.receive(1, q.opener.open(2, pair("robot").open));
  for (std::size_t at = 0; at < forged.reply->size(); ++at) {
    auto changed = *forged.reply;
    changed[at] ^= 1;
    CHECK(!q.opener.receive(2, changed).opened);
  }
}

SRF_TEST(session_replayed_open_does_not_replace_a_live_one_or_pile_up) {
  Pair p;
  const auto recorded = p.opener.open(2, pair("robot").open);
  CHECK(p.opener.receive(2, *p.accepter.receive(1, recorded).reply).opened);
  CHECK(p.list("x") == "x");
  int answered = 0;
  for (int i = 0; i < 1000; ++i) answered += p.accepter.receive(1, recorded).reply.has_value();
  CHECK_EQ(1000, answered);  // App 하나에 kMaxPerApp 개만 두고 가장 오래된 것을 지운다
  CHECK(p.accepter.check(1, "topic a", kBody, *p.opener.seal(2, "topic a", kBody)) == Trust::Mine);  // 산 세션은 그대로
  // 목록의 App 이 id 를 바꿔 가며 열다 말아도 상한이 있고, 시간이 지나면 비운다
  answered = 0;
  for (std::uint64_t id = 10; id < 500; ++id) {
    Sessions opener{id, "viz", pair("viz"), kOpen, [&] { return p.now; }};
    answered += p.accepter.receive(id, opener.open(2, pair("robot").open)).reply.has_value();
  }
  CHECK(answered <= static_cast<int>(Sessions::kMaxOpening));
  p.now += Sessions::kOpening + 0.1;
  p.accepter.expire();
  Sessions late{600, "viz", pair("viz"), kOpen, [&] { return p.now; }};
  CHECK(p.accepter.receive(600, late.open(2, pair("robot").open)).reply.has_value());
}

SRF_TEST(session_reopens_when_the_other_side_forgot) {
  Pair p;
  CHECK(p.open() && p.list("x") == "x");
  p.now += Sessions::kIdle + 0.1;
  p.accepter.expire();
  CHECK(!p.accepter.has(1));
  const auto told = p.accepter.receive(1, p.opener.lists(2, "x").front());
  CHECK(!told.list && p.opener.receive(2, *told.reply).refused == Refusal::Unknown);
  CHECK(p.open() && p.list("y") == "y");
}

// ---- 붙는 App 마다 다른 열쇠 (clients) ----
namespace {
std::string refused(const std::vector<PeerClient>& clients) {  // 뜰 때의 오류
  try {
    const Door door(clients);
    return {};
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
}
PeerClient line(const std::string& name, const std::vector<std::string>& whose) {
  PeerClient out{{name}, {}};
  for (const auto& who : whose) out.public_keys.push_back(public_key(who));
  return out;
}
int admitted(const Door& door, const std::string& name, const std::string& who) { return static_cast<int>(door.admits(name, pair(who).open).value_or(99)); }
}  // namespace

SRF_TEST(door_uses_the_first_line_that_fits_the_name) {
  const auto pc = line("pc", {"pc"}), robots = line("/robot.*/", {"robots"}), robot1 = line("robot1", {"one"}), rest = line("/.*/", {"rest", "laptop"});
  const Door door({pc, robot1, robots, rest});
  CHECK(admitted(door, "pc", "pc") == 0 && admitted(door, "robot1", "one") == 1 && admitted(door, "robot2", "robots") == 2 && admitted(door, "phone", "rest") == 3 && admitted(door, "phone", "laptop") == 3);
  CHECK(admitted(door, "robot1", "robots") == 99 && admitted(door, "pc", "rest") == 99);  // 뒷줄의 키가 맞아도 앞줄에서 끝난다
  const auto wide = line("/r.*/", {"wide"});
  CHECK(admitted(Door({wide, robots}), "robot2", "wide") == 0 && admitted(Door({wide, robots}), "robot2", "robots") == 99);  // 순서가 뜻을 가진다
  CHECK(admitted(Door({robots, wide}), "robot2", "wide") == 99 && admitted(Door({robots, wide}), "robot2", "robots") == 0);
  for (const char* name : {"phone", "my_robot1", "", "PC"}) CHECK(admitted(Door({pc, robots}), name, "pc") == 99 && admitted(Door({pc, robots}), name, "robots") == 99);  // 이름 전체에 맞아야 한다
  CHECK(admitted(Door({rest}), std::string(257, 'a'), "rest") == 99);
  CHECK(admitted(Door({line("viz", {"pc"}), line("/srf_.*/", {"pc"})}), "srf_topic", "pc") == 1);  // 한 기계의 키를 두 줄에 적어도 된다
  CHECK(admitted(Door({}), "pc", "pc") == 99);
  auto several = line("viz", {"pc"});  // 한 줄에 이름 여럿
  several.names.push_back("/srf_.*/");
  const Door both({several, rest});
  CHECK(admitted(both, "viz", "pc") == 0 && admitted(both, "srf_topic", "pc") == 0 && admitted(both, "srf_topic", "rest") == 99 && admitted(both, "phone", "rest") == 1);
  CHECK(has(refused({several, line("srf_app", {"pc"})}), "is never used"));
}

SRF_TEST(door_refuses_a_list_that_does_not_mean_what_it_says) {
  const auto with = [](const std::string& name) { return refused({line(name, {"pc"})}); };
  const auto keyed = [](const std::vector<std::string>& keys) {
    PeerClient pc;
    pc.names = {"pc"}, pc.public_keys = keys;
    return refused({pc});
  };
  CHECK(has(refused({line("/robot.*/", {"a"}), line("robot1", {"b"})}), "is never used") && has(refused({line("pc", {"a"}), line("pc", {"b"})}), "is never used"));
  CHECK(has(with("//"), "is empty") && has(with("/(/"), "wrong regex") && has(with("pc#e2a643"), "#") && has(with(""), "is empty"));
#ifdef __GLIBCXX__  // 역참조를 막는 것은 libstdc++ 의 __polynomial 이다. libc++ 는 받고, 오래 걸리면 스스로 멈춘다
  CHECK(has(with("/(a)\\1/"), "wrong regex"));
#endif
  CHECK(has(keyed({}), "is missing") && has(keyed({""}), "not a public key") && has(keyed({public_key("pc") + "A"}), "not a public key") && has(keyed({"AAAA"}), "not a public key"));
  const std::string mixed_up = keyed({secret_key("pc")});  // 비밀키를 적었다: 값은 오류에 안 나온다
  CHECK(has(mixed_up, "this is a secret key") && !has(mixed_up, secret_key("pc").substr(15, 8)));
}

SRF_TEST(session_name_and_key_must_fit_together) {
  const Door door({line("pc", {"pc"}), line("phone", {"phone"}), line("/robot.*/", {"robots"}), line("/.*/", {"rest"})}), strict({line("pc", {"pc"})});
  double now = 100.0;
  const auto clock = [&] { return now; };
  const auto answer = [&](const Door& to, const std::string& name, const std::string& who) {
    Sessions accepter{2, "robot", pair("robot"), to, clock}, opener{1, name, pair(who), kOpen, clock};
    auto got = accepter.receive(1, opener.open(2, pair("robot").open));
    got.opened = got.reply && opener.receive(2, *got.reply).opened;
    return got;
  };
  for (const auto& [name, who] : {std::pair{"pc", "pc"}, {"phone", "phone"}, {"robot7", "robots"}, {"anyone", "rest"}}) CHECK(answer(door, name, who).opened);
  // 자기 열쇠로 남의 이름을 댄다. 무리의 키는 무리의 이름에만
  for (const auto& [name, who] : {std::pair{"pc", "phone"}, {"phone", "pc"}, {"pc", "robots"}, {"pc", "rest"}, {"robot7", "rest"}, {"anyone", "robots"}}) CHECK(!answer(door, name, who).opened);
  // 모르는 이름과 다른 키는 밖에서 같다 (까닭은 이쪽 로그에만)
  const auto unknown = answer(strict, "xx", "pc"), wrong = answer(strict, "pc", "xx");
  CHECK(unknown.reply && wrong.reply && unknown.reply->size() == wrong.reply->size());
  CHECK(std::equal(unknown.reply->begin(), unknown.reply->begin() + 3, wrong.reply->begin()));
  CHECK(has(unknown.denied, "is not a name in") && has(wrong.denied, "another key than line 1 ") && has(wrong.denied, public_key("xx")));
}

SRF_TEST(session_name_cannot_be_changed_on_the_way) {
  double now = 100.0;
  const auto clock = [&] { return now; };
  const Door door({line("/.*/", {"rest"})});
  Sessions accepter{2, "robot", pair("robot"), door, clock}, opener{1, "aa", pair("rest"), kOpen, clock};
  const auto request = opener.open(2, pair("robot").open);
  for (std::size_t at = 2; at < request.size(); at += 5) {
    auto changed = request;
    changed[at] ^= 1;
    CHECK(!accepter.receive(1, changed).denied.empty());
  }
  CHECK(!accepter.receive(3, request).denied.empty());  // 다른 id 에서 온 것으로
  const auto accept = *accepter.receive(1, request).reply;
  // 답하는 App 이 기대한 이름이 아니면 세션을 세우지 않는다
  Sessions careful{1, "aa", pair("rest"), kOpen, clock};
  const auto other = accepter.receive(1, careful.open(2, pair("robot").open, "center"));
  CHECK(!careful.receive(2, *other.reply).opened && !careful.has(2));
  CHECK(opener.receive(2, accept).opened);
}

// phone 은 자기 열쇠만 가졌다. pc 의 id 를 대도 pc 가 되지 못하고, pc 를 막지도 못한다
SRF_TEST(session_one_id_has_one_name) {
  const Door door({line("pc", {"pc"}), line("phone", {"phone"})});
  double now = 100.0;
  const auto clock = [&] { return now; };
  constexpr std::uint64_t kId = 0x5e551041;
  const Key to = pair("robot").open;
  Sessions robot{2, "robot", pair("robot"), door, clock}, pc{kId, "pc", pair("pc"), kOpen, clock}, phone{kId, "phone", pair("phone"), kOpen, clock};
  detail::remember_app(kId, "gossip");
  CHECK(pc.receive(2, *robot.receive(kId, pc.open(2, to)).reply).opened);
  CHECK(phone.receive(2, *robot.receive(kId, phone.open(2, to)).reply).opened);  // 둘 다 열다 만 것
  const auto first = *pc.seal(2, "topic a", kBody);
  CHECK(robot.check(kId, "topic a", kBody, first) == Trust::Mine);  // pc 가 먼저 섰다
  CHECK_EQ(std::string("pc"), app_name(kId));                       // 이름은 이 메시지를 처리하기 전에 정해졌다
  CHECK(robot.check(kId, "topic a", kBody, *phone.seal(2, "topic a", kBody)) == Trust::None);
  detail::remember_app(kId, "phone");  // 소문
  CHECK_EQ(std::string("pc"), app_name(kId));
  Sessions again{kId, "phone", pair("phone"), kOpen, clock};
  const auto late = robot.receive(kId, again.open(2, to));
  CHECK(!late.reply && has(late.denied, "another name"));
  // 열다 만 것을 가득 채워도 pc 는 들어온다
  for (std::uint64_t id = 1000; id < 1200; ++id) {
    Sessions flood{id, "phone", pair("phone"), kOpen, clock};
    (void)robot.receive(id, flood.open(2, to));
  }
  Sessions second{kId + 1, "pc", pair("pc"), kOpen, clock};
  CHECK(robot.receive(kId + 1, second.open(2, to)).reply.has_value());
}

// ---- 네트워크로 ----
namespace {

Context::Options app(const std::string& name, const std::vector<std::uint16_t>& servers = {}, const std::vector<std::string>& lets = {}) {  // servers: 거기의 router 들, lets: 붙을 수 있는 App (비면 보기만 하는 App)
  Context::Options options;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.rpc_timeout_sec = 2.0;
  options.network.security = true;
  options.network.secret_key = secret_key(name);
  for (const auto& client : lets) options.network.add_client(client, public_key(client));
  options.network.trust_known_apps = lets.empty();
  for (const auto port : servers) options.network.add_server("127.0.0.1", port, public_key("router"));
  return options;
}
Context::Options router() {
  auto options = app("router");
  PeerClient all{{"/.*/"}, {}};  // 붙는 것은 모두 되고, 누구의 명령을 받을지는 로봇의 목록이 정한다
  for (const char* who : {"robot", "viz", "wide", "late", "stranger", "thief", "second", "pc", "phone", "forger"}) all.public_keys.push_back(public_key(who));
  options.network.clients = {all};
  options.network.relay.enabled = true;
  return options;
}
Context::Options knowing(Context::Options options, const std::string& name) {
  options.network.add_app(name, public_key(name));
  return options;
}
// 프레임을 들여다보고 바꾸는 시험은 연결 암호화를 끈다: 도장은 그것 없이도 막아야 한다 (중계하는 App 은 어차피 풀어 본다)
Context::Options plain(Context::Options options) {
  options.network.encrypt = false;
  return options;
}
std::uint16_t port(Context& context) { return context.peer_network()->port(); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return done();
}

// 목록이 있는 로봇: 명령을 받고, scan 과 (늦게 온 구독자도 받는) map 을 낸다
struct Robot {
  Context context;
  std::atomic<int> drives{0}, asked{0};
  std::string last;
  std::mutex mutex;
  srf_engine::Subscription<String> commands;
  srf_engine::ServiceServer who;
  Robot(const Context::Options& options) : context(options) {
    commands = context.topics().subscribe<String>("cmd_vel", [this](const String& m) { std::lock_guard<std::mutex> lock(mutex); last = m.data; ++drives; }, srf_engine::QOS_KEEP_ALL);
    who = context.services().create_service<String, String>(context.name() + "/who", [this](const String& m) { ++asked; return String{context.name() + " " + m.data}; });
    context.topics().publish("map", String{"map of " + context.name()}, srf_engine::QOS_LATCHED);
  }
};
struct Watcher {
  Context context;
  std::atomic<int> scans{0}, maps{0};
  srf_engine::Subscription<String> scan, map;
  Watcher(const Context::Options& options) : context(options) {
    scan = context.topics().subscribe<String>("scan", [this](const String&) { ++scans; }, srf_engine::QOS_KEEP_ALL);
    map = context.topics().subscribe<String>("map", [this](const String&) { ++maps; }, srf_engine::QOS_LATCHED);
  }
  std::string call(const std::string& service, const std::string& text) {
    try {
      return context.services().call<String, String>(service, String{text}).data;
    } catch (const std::exception& error) {
      return std::string("! ") + error.what();
    }
  }
};

}  // namespace

SRF_TEST(locked_app_works_only_with_listed_apps_through_a_relay) {
  Context hub(router());
  const auto at = port(hub);
  Robot robot(app("robot", {at}, {"viz", "wide", "late"}));
  Watcher viz(knowing(app("viz", {at}), "robot")), stranger(app("stranger", {at})), thief(knowing(app("thief", {at}), "robot"));
  CHECK(eventually([&] {
    robot.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    viz.context.topics().publish("cmd_vel", String{"viz"}, srf_engine::QOS_KEEP_ALL);
    return viz.scans > 2 && viz.maps == 1 && robot.drives > 2;
  }));
  CHECK_EQ(std::string("robot hi"), viz.call("robot/who", "hi"));
  CHECK(eventually([&] { return stranger.context.services().has_service("robot/who") || !has(stranger.call("robot/who", "x"), "no peer serves"); }));
  std::this_thread::sleep_for(300ms);
  const int before = robot.drives;
  for (auto* other : {&stranger, &thief}) {
    for (int i = 0; i < 20; ++i) {
      robot.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
      other->context.topics().publish("cmd_vel", String{"other"}, srf_engine::QOS_KEEP_ALL);
      other->context.topics().publish("cmd_vel", String{"other"}, srf_engine::QOS_KEEP_ALL, app_named("robot"));
      std::this_thread::sleep_for(10ms);
    }
    CHECK(other->scans == 0 && other->maps == 0);
  }
  CHECK_EQ(before, robot.drives.load());
  const std::string without = stranger.call("robot/who", "x"), wrong = thief.call("robot/who", "x");
  CHECK(has(without, "공개키를 모른다") && has(without, "--secret-key-file"));
  CHECK(has(wrong, "이 App 을 받지 않는다"));
  // 말을 걸 App 도 regex 로 고른다. 이름이 맞지 않거나 공개키가 다르면 말을 걸지 못한다
  for (const auto& [names, whose, works] : {std::tuple{"/robot.*/", "robot", true}, {"/robo/", "robot", false}, {"/robot.*/", "viz", false}}) {
    auto wide_options = app("wide", {at});
    wide_options.network.add_app(names, public_key(whose));
    Watcher wide(wide_options);
    CHECK(eventually([&, works = works] { return works == (wide.call("robot/who", "x") == "robot x") && !has(wide.call("robot/who", "x"), "no peer serves"); }));
    std::this_thread::sleep_for(300ms);  // 세션을 열 틈을 준 뒤에도
    CHECK_EQ(works, wide.call("robot/who", "x") == "robot x");
  }
  // 늦게 온 App 도 latched 를 받는다
  Watcher late(knowing(app("late", {at}), "robot"));
  CHECK(eventually([&] { return late.maps == 1; }));
}

SRF_TEST(locked_app_that_restarts_is_reached_again_by_itself) {
  Context hub(router());
  auto robot = std::make_unique<Robot>(app("robot", {port(hub)}, {"viz", "second"}));
  Watcher viz(knowing(app("viz", {port(hub)}), "robot"));
  const auto drive = [&] { viz.context.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return robot->drives > 0; };
  CHECK(eventually(drive));
  robot.reset();
  robot = std::make_unique<Robot>(app("robot", {port(hub)}, {"viz", "second"}));  // id 가 바뀐다
  const auto start = std::chrono::steady_clock::now();
  CHECK(eventually(drive));
  std::printf("reached again after %.2f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
  CHECK(std::chrono::steady_clock::now() - start < 3s);
}

// 목록은 받는 App 의 문이다: B 에게 붙어 간 A 에게, B 는 답과 A 가 "B 의 것" 이라고 적어 구독한 데이터만 줄 수 있다
SRF_TEST(attaching_to_an_app_does_not_let_it_in) {
  Watcher center(app("center", {}, {"robot"}));
  auto options = app("robot", {}, {"someone"});
  options.network.add_server("127.0.0.1", port(center.context), public_key("center"));
  Robot robot(options);
  std::atomic<int> detections{0};
  auto detected = robot.context.topics().subscribe<String>("detections", [&](const String&) { ++detections; }, srf_engine::QOS_KEEP_ALL, app_named("center"));
  CHECK(eventually([&] {
    center.context.topics().publish("cmd_vel", String{"center"}, srf_engine::QOS_KEEP_ALL);
    center.context.topics().publish("detections", String{"box"}, srf_engine::QOS_KEEP_ALL);
    robot.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    return detections > 3;
  }));
  CHECK(robot.drives == 0 && center.scans == 0);
  CHECK(has(center.call("robot/who", "x"), "공개키를 모른다"));
  {  // 보기만 하는 App 은 자기 목록이 있어도, 붙어 간 로봇의 것을 받겠다고 할 수 있다. 자기를 부르는 것은 그래도 목록에 있어야 한다
    Robot shown(app("shown", {}, {"viewer"}));
    for (const bool open : {false, true}) {
      auto viewer_options = app("viewer", {}, {"someone"});
      viewer_options.network.trust_known_apps = open;
      viewer_options.network.add_server("127.0.0.1", port(shown.context), public_key("shown"));
      Watcher viewer(viewer_options);
      CHECK(eventually([&] { return viewer.call("shown/who", "x") == "shown x"; }));
      for (int i = 0; i < 100 && viewer.scans == 0; ++i) shown.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL), std::this_thread::sleep_for(10ms);
      CHECK_EQ(open, viewer.scans > 0);
      CHECK_EQ(open, viewer.maps > 0);
    }
  }
  // 로봇의 목록에 있고 로봇의 공개키를 알면 된다
  Watcher knows(knowing(app("knows", {}, {"robot"}), "robot"));
  auto again = app("robot", {}, {"knows"});
  again.network.add_server("127.0.0.1", port(knows.context), public_key("knows"));
  Robot second(again);
  CHECK(eventually([&] {
    knows.context.topics().publish("cmd_vel", String{"knows"}, srf_engine::QOS_KEEP_ALL);
    second.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    return second.drives > 0 && knows.scans > 0;
  }));
  CHECK_EQ(std::string("robot x"), knows.call("robot/who", "x"));
}

namespace {
// 가운데서 프레임을 보고 바꾸는 나쁜 중계: 들어온 연결을 target 으로 잇고, 프레임마다 change 를 부른다 (보낼 프레임들을 돌려준다)
struct Relay {
  using Change = std::function<std::vector<Frame>(const Frame&, bool from_client)>;
  int listener = -1, client = -1, server = -1;
  std::uint16_t port = 0;
  std::thread worker, back;
  Relay(std::uint16_t target, Change change) {
    listener = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && ::listen(listener, 1) == 0);
    socklen_t size = sizeof(address);
    ::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size);
    port = ntohs(address.sin_port);
    worker = std::thread([this, target, change] {
      client = ::accept(listener, nullptr, nullptr);
      server = ::socket(AF_INET, SOCK_STREAM, 0);
      sockaddr_in to{};
      to.sin_family = AF_INET;
      to.sin_port = htons(target);
      to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      if (client < 0 || ::connect(server, reinterpret_cast<sockaddr*>(&to), sizeof(to)) != 0) return;
      const auto pump = [change](int from, int into, bool from_client) {
        FrameReader reader(from);
        for (Frame frame; reader.read(frame);)
          for (auto& out : change(frame, from_client))
            if (!write_frames(into, {std::make_shared<const Frame>(std::move(out))})) return;
      };
      back = std::thread([this, pump] { pump(server, client, false); });
      pump(client, server, true);
    });
  }
  ~Relay() {
    ::shutdown(listener, SHUT_RDWR);
    ::shutdown(client, SHUT_RDWR);
    ::shutdown(server, SHUT_RDWR);
    worker.join();
    if (back.joinable()) back.join();
    for (const int fd : {listener, client, server}) ::close(fd);
  }
};
bool is_topic(const Frame& frame, const std::string& name) { return (frame.type == kFramePeerTopic || frame.type == kFramePeerTopicPacked) && frame.topic.rfind(name + '\0', 0) == 0; }
}  // namespace

SRF_TEST(bad_relay_cannot_change_replay_or_strip_commands) {
  Robot robot(plain(app("robot", {}, {"viz"})));
  std::atomic<int> mode{0}, touched{0};
  std::mutex mutex;
  std::vector<Frame> recorded;
  Relay relay(port(robot.context), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    Frame out = frame;
    if (from_client && is_topic(frame, "cmd_vel")) {
      std::lock_guard<std::mutex> lock(mutex);
      if (mode == 1) out.payload.back() ^= 1, ++touched;                                      // 본문
      if (mode == 2) out.topic = "cmd_vel", ++touched;                                        // 도장과 받는 App 을 뗀다
      if (mode == 3) std::fill(out.topic.end() - 28, out.topic.end(), '\0'), ++touched;       // 도장만 지운다
      if (mode == 4) return ++touched, std::vector<Frame>{frame, frame, frame};               // 다시 보낸다
      if (mode == 5) ++touched, out.payload[3] ^= 1;                                          // 낸 App 의 id 를 바꾼다
      if (mode == 0) recorded.push_back(frame);
      if (mode == 8 && !recorded.empty()) {
        auto all = std::exchange(recorded, {});
        all.push_back(frame);
        return ++touched, all;
      }
    }
    if (!from_client && mode == 6 && frame.type == kFrameRpcResponse) {  // 서비스의 답
      auto envelope = decode_rpc_envelope(frame.payload);
      envelope->payload.back() ^= 1;
      out.payload = encode_rpc_envelope(*envelope);
      ++touched;
    }
    if (from_client && mode == 7 && frame.type == kFrameRpcRequest) {  // 요청
      auto envelope = decode_rpc_envelope(frame.payload);
      envelope->payload.back() ^= 1;
      out.payload = encode_rpc_envelope(*envelope);
      ++touched;
    }
    return {out};
  });
  auto options = app("viz");
  options.network.add_server("127.0.0.1", relay.port, public_key("robot"));
  options.network.encrypt = false;
  Watcher viz(options);
  const auto drive = [&](const std::string& text) { viz.context.topics().publish("cmd_vel", String{text}, srf_engine::QOS_KEEP_ALL); };
  CHECK(eventually([&] { drive("honest"); return robot.drives > 0; }));
  std::this_thread::sleep_for(200ms);
  for (const int bad : {1, 2, 3, 5}) {
    const int before = robot.drives, seen = touched;
    mode = bad;
    for (int i = 0; i < 5; ++i) drive("changed");
    CHECK(eventually([&] { return touched >= seen + 5; }));
    std::this_thread::sleep_for(100ms);
    CHECK_EQ(before, robot.drives.load());
  }
  mode = 4;  // 한 번씩만 처리한다
  const int before = robot.drives, seen = touched;
  for (int i = 0; i < 5; ++i) drive("twice");
  CHECK(eventually([&] { return touched >= seen + 5 && robot.drives >= before + 5; }));
  std::this_thread::sleep_for(100ms);
  CHECK_EQ(before + 5, robot.drives.load());
  mode = 6;
  CHECK(has(viz.call("robot/who", "x"), "timeout"));  // 바뀐 답은 받지 않는다
  mode = 7;
  CHECK(has(viz.call("robot/who", "x"), "목록 (network.clients)"));  // 바뀐 요청은 처리하지 않는다
  mode = -1;
  CHECK_EQ(std::string("robot x"), viz.call("robot/who", "x"));
  mode = 8;  // 처음에 적어 둔 진짜 명령들을 이제 와서 넣는다
  const int late = robot.drives, replayed = touched;
  drive("now");
  CHECK(eventually([&] { return touched > replayed && robot.drives > late; }));
  std::this_thread::sleep_for(100ms);
  CHECK_EQ(late + 1, robot.drives.load());
}

// 받는 쪽이 먼저 세션을 열면, 내는 쪽은 그 세션의 도장으로 지도를 보내고 받는 쪽은 "목록의 App 인지 모른다" 며 버린다. 내는 쪽의 세션이 늦게 서면 그때 다시 받아야 한다
SRF_TEST(latched_value_dropped_before_the_sender_was_confirmed_comes_again) {
  Context hub(plain(router()));
  Watcher viz(plain(knowing(app("viz", {port(hub)}, {"robot"}), "robot")));
  std::atomic<bool> hold{true};
  std::atomic<int> held{0}, sent{0};
  Relay relay(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    if (from_client && is_topic(frame, "map")) ++sent;
    if (from_client && hold && frame.type == kFrameSession && frame.payload.size() > 18 && frame.payload[18] == 1) {  // 로봇이 viz 에게 여는 세션 (Open)
      RpcReader reader(frame.payload);
      (void)reader.u64();
      if (reader.u64() == viz.context.id()) return ++held, std::vector<Frame>{};
    }
    return {frame};
  });
  Robot robot(plain(knowing(app("robot", {relay.port}, {"viz"}), "viz")));
  CHECK(eventually([&] { return held > 0 && sent > 0; }));
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(0, viz.maps.load());
  hold = false;
  CHECK(eventually([&] { return viz.maps > 0; }));
  std::this_thread::sleep_for(2500ms);  // 목록이 한 번 더 오가도 한 번만
  CHECK_EQ(1, viz.maps.load());
}

// 큰 센서 토픽의 도장은 머리만 덮는다: 가운데 App 이 머리의 어느 바이트를 바꿔도 버리고, 본문을 바꾼 것은 모른다 (docs/peer-network.md 5 절에 적은 한계)
SRF_TEST(bad_relay_cannot_change_the_head_of_an_image) {
  constexpr int kHead = 43;
  Context robot(plain(app("robot", {}, {"viz"})));
  std::atomic<int> at{-1}, touched{0}, pictures{0}, changed{0};
  auto camera = robot.topics().subscribe<srf_engine::msgs::Image>("camera", [&](const srf_engine::msgs::Image& m) { ++pictures; changed += m.data.back() != 1; }, srf_engine::QOS_SENSOR_DATA);
  Relay relay(port(robot), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    Frame out = frame;
    if (at >= 0 && from_client && is_topic(frame, "camera")) ++touched, (at < kHead ? out.payload[static_cast<std::size_t>(at)] : out.payload.back()) ^= 1;
    return {out};
  });
  auto options = plain(app("viz"));
  options.network.compression_level = 0;  // 본문의 마지막 바이트 = 마지막 화소
  options.network.add_server("127.0.0.1", relay.port, public_key("robot"));
  Context viz(options);
  srf_engine::msgs::Image image;
  image.width = image.height = image.step = 2, image.encoding = "mono8", image.data.assign(4, 1);
  const auto shoot = [&] { viz.topics().publish("camera", image, srf_engine::QOS_SENSOR_DATA); };
  CHECK(eventually([&] { shoot(); return pictures > 0; }));
  std::this_thread::sleep_for(100ms);
  const int honest = pictures;
  for (int byte = 0; byte < kHead; ++byte) {
    const int seen = touched;
    at = byte;
    CHECK(eventually([&] { shoot(); return touched > seen; }));
  }
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(honest, pictures.load());
  at = kHead;
  CHECK(eventually([&] { shoot(); return changed > 0; }));
}

SRF_TEST(cloud_and_image_go_only_to_the_listed_apps) {
  Context hub(router());
  Robot robot(app("robot", {port(hub)}, {"viz", "second"}));
  Context viz(knowing(app("viz", {port(hub)}), "robot")), second(knowing(app("second", {port(hub)}), "robot")), stranger(app("stranger", {port(hub)}));
  std::atomic<int> got{0}, got2{0}, leaked{0}, whole{0};
  srf_engine::msgs::Image image;
  image.width = 64, image.height = 48, image.step = 64, image.encoding = "mono8";
  image.data.resize(64 * 48);
  for (std::size_t i = 0; i < image.data.size(); ++i) image.data[i] = static_cast<std::uint8_t>(i % 7);
  auto a = viz.topics().subscribe<srf_engine::msgs::Image>("image", [&](const srf_engine::msgs::Image& m) { ++got; whole += m.data == image.data; }, srf_engine::QOS_SENSOR_DATA);
  auto b = second.topics().subscribe<srf_engine::msgs::Image>("image", [&](const srf_engine::msgs::Image&) { ++got2; }, srf_engine::QOS_SENSOR_DATA);
  auto c = stranger.topics().subscribe<srf_engine::msgs::Image>("image", [&](const srf_engine::msgs::Image&) { ++leaked; }, srf_engine::QOS_SENSOR_DATA);
  CHECK(eventually([&] { robot.context.topics().publish("image", image, srf_engine::QOS_SENSOR_DATA); return got > 5 && got2 > 5; }));
  std::this_thread::sleep_for(100ms);
  CHECK(leaked == 0 && whole == got);
}


namespace {
const std::uint64_t kForger = (std::uint64_t{77} << 32) | key_mark(pair("forger").open);
std::string hex(std::uint64_t id) { return srf_engine::net::app_tag("", id, 16).substr(1); }
// router 의 목록에는 있고 로봇의 목록에는 없는 App: 붙은 뒤에 프레임을 손으로 지어낸다
struct Forger {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  bool in = false;  // router 가 받아 주었다
  std::atomic<bool> closed{false}, deaf{false};
  std::mutex mutex;
  std::vector<Frame> heard;
  std::thread drain;
  explicit Forger(std::uint16_t port, std::uint64_t id = kForger) {
    const int small = 64 * 1024;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(port);
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == 0);
    const std::string hello = "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nauth=1\nname=forger\nid=" + std::to_string(id) + "\npack=none\nencrypt=0\nkey=" + public_key("forger");
    const auto say = [this](const char* what, std::vector<std::uint8_t> text) { send({kFramePeerControl, what, Kind::String, std::move(text)}); };
    say("__hello", {hello.begin(), hello.end()});
    drain = std::thread([this] {
      FrameReader reader(fd);
      for (Frame frame; reader.read(frame);) {
        while (deaf) std::this_thread::sleep_for(10ms);
        std::lock_guard<std::mutex> lock(mutex);
        heard.push_back(frame);
      }
      closed = true;
    });
    const auto next = [this](std::size_t at) {
      CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return heard.size() > at || closed; }));
      std::lock_guard<std::mutex> lock(mutex);
      return heard.size() > at ? heard[at].payload : std::vector<std::uint8_t>{};
    };
    const auto theirs = next(0);
    const auto digest = digest_of({"srf link", hello, {reinterpret_cast<const char*>(theirs.data()), theirs.size()}});
    Handshake noise(true, pair("forger"), pair("router").open, {reinterpret_cast<const char*>(digest.data()), digest.size()});
    say("__auth", *noise.write());
    const auto answer = next(1);
    if (answer.empty()) return;
    in = true;
    CHECK(noise.read(answer.data(), answer.size()).has_value());
    CipherState out(noise.split().first);
    std::vector<std::uint8_t> tag(kTagSize);
    out.seal(nullptr, 0, tag.data());
    say("__auth", tag);
  }
  ~Forger() {
    deaf = false;
    ::shutdown(fd, SHUT_RDWR);
    drain.join();
    ::close(fd);
  }
  bool try_send(Frame frame) { return write_frames(fd, {std::make_shared<const Frame>(std::move(frame))}); }
  void send(Frame frame) { CHECK(try_send(std::move(frame))); }
  bool control(const char* what, const std::string& text) { return try_send({kFramePeerControl, what, Kind::String, {text.begin(), text.end()}}); }
  // origin 이 보낸 것처럼. to 를 주면 받는 App 을 적는다 (도장 자리는 0)
  void topic(const std::string& name, Kind kind, std::uint64_t origin, const std::vector<std::uint8_t>& body, bool latched, std::uint64_t to = 0) {
    static std::uint32_t seq = 1000000;
    RpcWriter writer;
    writer.u16(1), writer.u8(latched ? 1 : 0), writer.u64(origin), writer.u32(++seq), writer.f64(0), writer.f64(0), writer.f64(0), writer.u32(0);
    writer.bytes(body);
    std::string address;
    if (to != 0) {
      RpcWriter receiver;
      receiver.u64(to);
      address = '\0' + std::string(receiver.data.begin(), receiver.data.end()) + std::string(kSealSize, '\0');
    }
    send({kFramePeerTopic, name + address, kind, std::move(writer.data)});
  }
};
template <class T>
std::vector<std::uint8_t> encoded(const T& message) {
  RpcWriter writer;
  find_topic_type(std::type_index(typeid(T)))->encode(writer, &message);
  return std::move(writer.data);
}
bool knows_topic(Context& context, const std::string& name) {
  for (const auto& info : context.topics().topic_info())
    if (info.topic == name) return true;
  return false;
}
}  // namespace

SRF_TEST(forged_frames_do_not_reach_a_locked_app_through_a_router) {
  Context hub(plain(router()));
  Robot robot(plain(app("robot", {port(hub)}, {"viz", "second"})));
  std::atomic<int> pictures{0};
  auto picture = robot.context.topics().subscribe<srf_engine::msgs::Image>("camera", [&](const srf_engine::msgs::Image&) { ++pictures; }, srf_engine::QOS_SENSOR_DATA);
  Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"viz"}, srf_engine::QOS_KEEP_ALL); return robot.drives > 0; }));
  std::this_thread::sleep_for(200ms);
  const int before = robot.drives;
  Forger forger(port(hub));
  CHECK(eventually([&] { return hub.peer_network()->peers().size() == 3; }));
  std::this_thread::sleep_for(200ms);
  const auto text = encoded(String{"forged"});
  srf_engine::msgs::Image image;
  image.width = image.height = image.step = 2, image.encoding = "mono8", image.data.assign(4, 1);
  const auto pixels = encoded(image);
  const std::uint64_t me = robot.context.id();
  for (const std::uint64_t origin : {viz.context.id(), kForger}) {
    forger.topic("cmd_vel", Kind::String, origin, text, false);
    forger.topic("cmd_vel", Kind::String, origin, text, false, me);
    forger.topic("cmd_vel", Kind::Image, origin, pixels, true, me);
    forger.topic("srf/apps/made_up", Kind::String, origin, text, true);
    forger.topic("srf/apps/made_up", Kind::String, origin, text, true, me);
    forger.topic("made_up", Kind::Image, origin, pixels, true, me);
    forger.topic("made_up", Kind::String, origin, text, true);
    RpcEnvelope call;
    call.status = kRpcRequest, call.request_type = call.response_type = "std_msgs/String", call.payload = text, call.caller = origin, call.target = me;
    forger.send({kFrameRpcRequest, "robot/who", Kind::Rpc, encode_rpc_envelope(call)});
  }
  forger.topic("camera", Kind::Image, kForger, pixels, false, me);  // 세션이 없는 App 의 영상
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"viz"}, srf_engine::QOS_KEEP_ALL); return robot.drives > before + 5; }));  // 앞의 것들이 다 지나갔다
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(robot.mutex);
    CHECK_EQ(std::string("viz"), robot.last);
  }
  CHECK_EQ(0, robot.asked.load());  // 부르는 쪽이 막는 것 (열쇠를 모르면 안 부른다) 을 건너뛰고 지어낸 호출
  CHECK(!knows_topic(robot.context, "made_up") && !knows_topic(robot.context, "srf/apps/made_up"));
  CHECK_EQ(0, pictures.load());
  // 세션이 있는 App 의 id 를 대도 영상을 지어낼 수 없다. 그 App 이 낸 것은 온다
  forger.topic("camera", Kind::Image, viz.context.id(), pixels, false, me);
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(0, pictures.load());
  CHECK(eventually([&] { viz.context.topics().publish("camera", image, srf_engine::QOS_SENSOR_DATA); return pictures > 0; }));
}

// 가운데 router 의 목록에만 있는 App 이 거리를 지어내 viz 로 가는 길 (토픽) · robot 으로 가는 길 (서비스) 을 가로채려 한다
SRF_TEST(made_up_distance_does_not_take_over_an_apps_topics_or_services) {
  for (const char* distance : {"-5", "-2147483648", "2147483647", "0", "x", "", "1", "8"}) {
    Context hub(plain(router()));
    Forger forger(port(hub));  // 먼저 붙었다: 거리가 같으면 먼저 붙은 길이 뽑힌다
    CHECK(eventually([&] { return hub.peer_network()->peers().size() == 1; }));
    Robot robot(plain(app("robot", {port(hub)}, {"viz"})));
    Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));
    const auto say = [&] { robot.context.topics().publish("scan", String{"private"}, srf_engine::QOS_KEEP_ALL); };
    CHECK(eventually([&] { say(); return viz.scans > 2 && viz.call("robot/who", "x") == "robot x"; }));
    char v[17], r[17];
    std::snprintf(v, sizeof(v), "%016llx", static_cast<unsigned long long>(viz.context.id())), std::snprintf(r, sizeof(r), "%016llx", static_cast<unsigned long long>(robot.context.id()));
    const auto say_control = [&](const char* what, const std::string& text) { forger.send({kFramePeerControl, what, Kind::String, {text.begin(), text.end()}}); };
    say_control("__subscribe", std::string("srf/session\t") + distance + "\t" + v + "\nscan\t" + distance + "\t" + v + "\n");
    say_control("__services", std::string("robot/who\t") + distance + "\t" + r + "\n");
    std::this_thread::sleep_for(200ms);
    const int before = viz.scans;
    for (int i = 0; i < 20; ++i) say(), std::this_thread::sleep_for(5ms);
    CHECK_EQ(std::string("robot private"), viz.call("robot/who", "private"));
    CHECK(eventually([&] { return viz.scans == before + 20; }));
    std::lock_guard<std::mutex> lock(forger.mutex);
    for (const auto& frame : forger.heard) CHECK(!has(std::string(frame.payload.begin(), frame.payload.end()), "private"));
  }
}

// 남의 id 로는 붙지 못한다 (붙으면 거리 0 이라 그 App 으로 가는 것을 받는다)
SRF_TEST(an_app_cannot_attach_with_the_id_of_another) {
  Context hub(plain(router()));
  Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));
  CHECK(eventually([&] { return hub.peer_network()->peers().size() == 1; }));
  Forger as_viz(port(hub), viz.context.id());
  CHECK(!as_viz.in);
  Forger as_itself(port(hub));
  CHECK(as_itself.in);
  Context again(app("viz"));  // 켤 때마다 다른 id, 같은 열쇠의 자국
  CHECK(again.id() != viz.context.id() && static_cast<std::uint32_t>(again.id()) == static_cast<std::uint32_t>(viz.context.id()));
}

// 없는 App 을 "robot" 이라고 소문내고 같은 서비스를 알려도, robot 을 골라 부르면 열쇠로 확인된 robot 이다
SRF_TEST(a_made_up_name_does_not_block_calls_to_the_real_app) {
  Context hub(plain(router()));
  Robot robot(plain(app("robot", {port(hub)}, {"viz"})));
  Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));
  const auto ask = [&]() -> std::string {
    try { return viz.context.services().call<String, String>("robot/who", String{"x"}, app_named("robot")).data; } catch (const std::exception& error) { return error.what(); }
  };
  CHECK(eventually([&] { return ask() == "robot x"; }));
  Forger forger(port(hub));
  forger.control("__apps", hex(99) + "\trobot\n");
  forger.control("__services", "robot/who\t1\t" + hex(99) + "\n");
  CHECK(eventually([&] { return viz.context.peer_network()->remote_services().size() > 0 && srf_engine::net::app_name(99) == "robot"; }));
  std::this_thread::sleep_for(500ms);
  for (int i = 0; i < 5; ++i) CHECK_EQ(std::string("robot x"), ask());
}

// 낸 App 을 0 이라 적은 프레임으로는 "이 App 이 닫혔다" (on_origin_gone 의 0) 를 지어내지 못한다 — 기다리던 goal 이 다 풀려 버린다
SRF_TEST(a_frame_from_app_zero_does_not_say_that_this_app_closed) {
  Context hub(plain(router()));
  std::atomic<int> zero{0}, forgers{0};
  const auto gone = hub.topics().on_origin_gone([&](std::uint64_t app) { ++(app == 0 ? zero : forgers); });
  auto heard = hub.topics().subscribe<String>("note", [](const String&) {});
  {
    Forger forger(port(hub));
    CHECK(eventually([&] { return hub.peer_network()->peers().size() == 1; }));
    for (const std::uint64_t from : {std::uint64_t{0}, kForger}) forger.topic("note", Kind::String, from, encoded(String{"x"}), false);
    std::this_thread::sleep_for(300ms);
  }
  CHECK(eventually([&] { return forgers > 0; }));
  CHECK_EQ(0, zero.load());
}

// 읽지 않고 묻기만 하는 App 이 이쪽의 메모리를 채우지 못한다: 답이 끝없이 밀리면 끊는다. 읽는 App 은 아무리 물어도 그대로다
SRF_TEST(an_app_that_never_reads_cannot_fill_the_queue) {
  for (const char* what : {"__ping", "__discover_request"}) {
    auto hub_owned = std::make_unique<Context>(plain(router()));
    Context& hub = *hub_owned;
    Forger forger(port(hub));
    CHECK(eventually([&] { return hub.peer_network()->peers().size() == 1; }));
    for (int i = 0; i < 10000; ++i) {
      CHECK(forger.control(what, "1"));
      if (i % 1000 == 999) CHECK(eventually([&] { std::lock_guard<std::mutex> lock(forger.mutex); return forger.heard.size() > static_cast<std::size_t>(i); }));
    }
    CHECK_EQ(std::size_t{1}, hub.peer_network()->peers().size());
    forger.deaf = true;
    const auto link = [&] { return srf_engine::Json::parse(hub.services().call<srf_engine::msgs::Empty, String>("srf/apps/" + hex(hub.id()), {}).data).value()["links"].as_array(); };
    const std::string text = "1" + std::string(what == std::string("__ping") ? 4000 : 0, ' ');
    double most = 0.0;
    int sent = 0;
    while (sent < 300000 && most < 100000 && forger.control(what, text))
      if (++sent % 1000 == 0)
        for (const auto& each : link()) most = std::max(most, each["queued"].as_double());
    std::this_thread::sleep_for(300ms);
    for (const auto& each : link()) most = std::max(most, each["queued"].as_double());
    std::printf("%s x %d: 가장 많이 밀린 것 %.0f, 연결 %zu\n", what, sent, most, link().size());
    CHECK(most < 8300);
    CHECK(eventually([&] { return link().empty(); }));
    const auto began = std::chrono::steady_clock::now();
    hub_owned.reset();  // 남은 것을 보내느라 끝내기를 오래 붙들지 않는다
    CHECK(std::chrono::steady_clock::now() - began < 1s);
  }
}

// 요청 번호는 1 부터라 짐작할 수 있다: 묻지 않은 App 이 먼저 지어낸 답은 부른 쪽도 가운데 App 도 버린다
SRF_TEST(answers_count_only_from_where_the_request_went) {
  Context hub(plain(router()));
  Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));
  Context robot(plain(app("robot", {port(hub)}, {"viz"})));
  auto who = robot.services().create_service<String, String>("robot/who", [](const String&) { std::this_thread::sleep_for(100ms); return String{"robot"}; });
  CHECK(eventually([&] { return viz.call("robot/who", "") == "robot"; }));
  Forger forger(port(hub));
  std::atomic<bool> stop{false};
  std::thread noise([&] {
    for (; !stop; std::this_thread::sleep_for(10ms))
      for (std::uint32_t id = 1; id < 300; ++id) {
        RpcEnvelope answer;
        answer.request_id = id, answer.status = kRpcError, answer.error = "forged";
        forger.send({kFrameRpcResponse, "", Kind::Rpc, encode_rpc_envelope(answer)});
      }
  });
  std::string wrong;
  for (int i = 0; i < 10; ++i)
    if (const auto got = viz.call("robot/who", ""); got != "robot") wrong = got;
  stop = true, noise.join();
  CHECK_EQ(std::string(), wrong);
}

// 보안을 켰으면 공개키를 모르는 App 은 부르지 않는다: 요청이 새지도, 그 답을 믿지도 않는다. 골라 낸 토픽 (to) 도 안 가고 까닭이 로그에 남는다
SRF_TEST(an_app_whose_key_is_unknown_is_not_called) {
  ActionCodec codec;
  codec.name = "strange_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = [](const std::any&) { return std::vector<std::uint8_t>{1}; };
  codec.decode_goal = codec.decode_feedback = codec.decode_result = [](const std::uint8_t*, std::size_t) -> std::any { return 1; };
  register_action_codec(codec);
  std::string log;
  {
    Console console;
    Context hub(plain(router()));
    Watcher viz(plain(knowing(app("viz", {port(hub)}), "robot")));  // robot 은 아직 없다
    Forger forger(port(hub));
    const std::string text = "map/save\t0\t" + hex(kForger) + "\nstrange_action/send_goal\t0\t" + hex(kForger) + "\n", session = "srf/session\t0\t" + hex(kForger) + "\n";
    forger.send({kFramePeerControl, "__subscribe", Kind::String, {session.begin(), session.end()}});
    forger.send({kFramePeerControl, "__services", Kind::String, {text.begin(), text.end()}});
    CHECK(eventually([&] { return !has(viz.call("map/save", ""), "no peer serves"); }));
    srf_engine::ActionClient<int, int, int> action(viz.context, "strange_action");
    std::string goal;
    try { (void)action.send_goal(1); } catch (const std::exception& error) { goal = error.what(); }
    for (const auto& why : {viz.call("map/save", "private"), goal}) CHECK(has(why, "'forger#") && has(why, "공개키를 모른다") && has(why, "network.apps"));
    CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"private"}, srf_engine::QOS_KEEP_ALL, app_named("forger")); return has(console.text(), "골라 낸 것 (to) 을 보내지 않았다"); }));
    {
      std::lock_guard<std::mutex> lock(forger.mutex);
      for (const auto& frame : forger.heard) CHECK(frame.type != kFrameRpcRequest && !has(std::string(frame.payload.begin(), frame.payload.end()), "private"));
    }
    log = console.text();
  }
  CHECK(has(log, "'forger#") && has(log, "network.apps"));
}

SRF_TEST(locked_app_gets_latched_values_published_while_the_middle_app_was_away) {
  auto hub_options = router();
  auto hub = std::make_unique<Context>(hub_options);
  hub_options.network.port = port(*hub);
  Robot robot(app("robot", {hub_options.network.port}, {"viz"}));
  Watcher viz(knowing(app("viz", {hub_options.network.port}), "robot"));
  CHECK(eventually([&] { return viz.maps == 1; }));
  CHECK_EQ(std::size_t{1}, robot.context.topics().create_publisher<String>("map").get_subscription_count());  // 아무도 안 보면 쉬는 노드가 이것을 본다
  CHECK_EQ(std::size_t{0}, robot.context.topics().create_publisher<String>("scanned").get_subscription_count());
  hub.reset();
  CHECK(eventually([&] { return robot.context.peer_network()->peers().empty() && viz.context.peer_network()->peers().empty(); }));
  robot.context.topics().publish("map", String{"new map"}, srf_engine::QOS_LATCHED);
  hub = std::make_unique<Context>(hub_options);
  CHECK(eventually([&] { return viz.maps == 2; }));
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return robot.drives > 0; }));
}

SRF_TEST(action_works_between_apps_that_both_have_lists) {
  const auto encode = [](const std::any& value) { return std::vector<std::uint8_t>{static_cast<std::uint8_t>(std::any_cast<int>(value))}; };
  const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any { return size == 1 ? std::any(static_cast<int>(data[0])) : std::any{}; };
  ActionCodec codec;
  codec.name = "sealed_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = encode;
  codec.decode_goal = codec.decode_feedback = codec.decode_result = decode;
  register_action_codec(std::move(codec));
  Context robot(app("robot", {}, {"center"}));
  srf_engine::ActionServer<int, int, int> server(robot, "sealed_action", [](srf_engine::ServerGoalHandle<int, int>& handle) {
    handle.publish_feedback(handle.goal() + 1);
    return handle.goal() * 2;
  });
  auto options = app("center", {}, {"someone"});
  options.network.add_server("127.0.0.1", port(robot), public_key("robot"));
  Context center(options);
  srf_engine::ActionClient<int, int, int> client(center, "sealed_action");
  CHECK(eventually([&] { return !center.peer_network()->remote_services().empty(); }));
  std::atomic<int> feedback{0};
  const auto goal = client.send_goal(21, [&](const int& value) { feedback = value; });
  const auto result = goal->result();
  CHECK(result.status == srf_engine::GoalStatus::Succeeded && std::any_cast<int>(result.result) == 42);
  CHECK_EQ(22, feedback.load());
}

namespace {
Context::Options listing(Context::Options options, const std::vector<PeerClient>& clients) {
  options.network.clients = clients;
  return options;
}
// server: 붙을 App, who: 누구의 열쇠로
Context::Options to_server(const std::string& name, std::uint16_t at, const std::string& server, const std::string& who = {}) {
  auto options = app(name);
  options.network.secret_key = secret_key(who.empty() ? name : who);
  options.network.add_server("127.0.0.1", at, public_key(server));
  return options;
}
std::set<std::string> attached(Context& context) {
  std::set<std::string> names;
  for (const auto& peer : context.peer_network()->peers()) names.insert(peer.name);
  return names;
}
}  // namespace

SRF_TEST(clients_let_in_only_the_listed_names_with_their_own_keys) {
  std::string log;
  std::set<std::string> first, second;
  bool all_in = false, pc_back = false;
  {
    Console console;
    auto options = listing(app("robot"), {line("pc", {"pc"}), line("phone", {"phone"}), line("/robot.*/", {"robots"})});
    auto robot = std::make_unique<Context>(options);
    options.network.port = port(*robot);
    const auto at = options.network.port;
    Context pc(to_server("pc", at, "robot")), phone(to_server("phone", at, "robot")), robot2(to_server("robot2", at, "robot", "robots"));
    Context stolen(to_server("pc", at, "robot", "phone")), group(to_server("pc", at, "robot", "robots")), outside(to_server("tablet", at, "robot", "robots"));
    all_in = eventually([&] { return attached(*robot) == std::set<std::string>{"pc", "phone", "robot2"}; });
    std::this_thread::sleep_for(1500ms);  // 거절된 것들이 다시 붙어 볼 만큼
    first = attached(*robot);
    CHECK_EQ(std::size_t{3}, robot->peer_network()->peers().size());
    CHECK(stolen.peer_network()->peers().empty() && group.peer_network()->peers().empty() && outside.peer_network()->peers().empty());
    // phone 의 줄을 지우고 다시 켠다: 그 App 만 못 붙는다
    robot.reset();
    options.network.clients.erase(options.network.clients.begin() + 1);
    robot = std::make_unique<Context>(options);
    pc_back = eventually([&] { return attached(*robot) == std::set<std::string>{"pc", "robot2"}; });
    std::this_thread::sleep_for(1500ms);
    second = attached(*robot);
    log = console.text();
  }
  CHECK(all_in && pc_back);
  CHECK(first == (std::set<std::string>{"pc", "phone", "robot2"}) && second == (std::set<std::string>{"pc", "robot2"}));
  // 까닭은 로그에, 비밀키는 어디에도
  CHECK(has(log, "'tablet' is not a name in network.clients") && has(log, "'pc' has another key than line 1 of network.clients") && has(log, public_key("phone")) && has(log, "서로인 척할 수 있다"));
  CHECK(!has(log, "secret_key:"));
  for (const char* who : {"robot", "pc", "phone", "robots", "tablet"}) CHECK(!has(log, secret_key(who).substr(15, 12)));
}

// 붙지 못하는 까닭이 이쪽 로그에: 다른 서버면 어느 항목인지와 서버가 댄 공개키를 (적어 둔 값은 비밀키일 수도 있어 찍지 않는다), 암호화 설정이 다르면 그것을
SRF_TEST(refused_links_say_why) {
  std::string log;
  std::size_t links = 0;
  const std::string bare_secret = secret_key("elsewhere").substr(std::string("secret_key:").size());  // 앞말을 뗀 비밀키: 글자로는 공개키와 구별되지 않는다
  std::uint16_t robot_port = 0;
  {
    Console console;
    auto robot_options = app("robot", {}, {"viz"});
    robot_options.network.add_client("other", bare_secret);
    Context robot(robot_options), bare(plain(app("bare", {}, {"viz"})));
    robot_port = port(robot);
    auto wrong = to_server("viz", robot_port, "elsewhere");
    wrong.network.servers.back().public_key = bare_secret;
    wrong.network.add_app("pak", bare_secret);
    Context mistaken(wrong), sealed(to_server("viz", port(bare), "bare")), other(to_server("other", robot_port, "robot"));
    std::this_thread::sleep_for(500ms);
    links = robot.peer_network()->peers().size() + bare.peer_network()->peers().size();
    log = console.text();
  }
  CHECK_EQ(std::size_t{0}, links);
  CHECK(has(log, "서버 127.0.0.1:" + std::to_string(robot_port) + " 의 public_key 가 그 서버의 것과 다르다") && has(log, "서버가 댄 것 (확인 안 됨): " + public_key("robot")));
  CHECK(has(log, "'other' has another key than line 2 of network.clients") && !has(log, bare_secret));
  CHECK(has(log, "network.encrypt: 이쪽 true, 상대 false"));
  CHECK(!has(log, "secret_key:"));
}

// 문이 잠겼는지는 security 만 정한다
SRF_TEST(security_decides_who_may_attach) {
  const auto off = [](Context::Options options) {
    options.network.security = false;
    return options;
  };
  std::string log;
  {
    Console console;
    Context nobody(app("nobody")), listed(app("listed", {}, {"viz"})), open(off(app("open", {}, {"someone"})));  // 끄면 적어 둔 clients · 열쇠는 쓰지 않는다
    Context a(to_server("viz", port(nobody), "nobody")), b(to_server("viz", port(listed), "listed")), c(off(to_server("viz", port(open), "someone else")));
    Context stranger(to_server("stranger", port(listed), "listed")), any(off(to_server("any", port(open), "open")));
    Context unsure(off(to_server("unsure", port(listed), "listed"))), sure(to_server("sure", port(open), "open"));  // 한쪽만 켰다
    CHECK(eventually([&] { return attached(listed) == std::set<std::string>{"viz"} && attached(open) == std::set<std::string>{"viz", "any"}; }));
    std::atomic<int> got{0};
    auto sub = open.topics().subscribe<String>("cmd_vel", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
    CHECK(eventually([&] { any.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return got > 0; }));
    std::this_thread::sleep_for(1200ms);
    CHECK(attached(nobody).empty() && attached(listed).size() == 1 && attached(open).size() == 2);
    for (Context* each : {&a, &stranger, &unsure, &sure}) CHECK(each->peer_network()->peers().empty());
    log = console.text();
  }
  CHECK(has(log, "보안이 켜져 있고 clients 가 비어 아무도 붙을 수 없다: network.clients 에 적거나 network.security: false") && has(log, "보안 꺼짐"));
  for (const char* why : {"상대는 보안이 켜져 있는데 이쪽은 꺼져 있다 (network.security) — 양쪽을 같게", "꺼져 있다 (network.security) — --secret-key-file 과 --server-public-key 를 준다"}) CHECK(has(log, why));  // 받는 쪽 · 붙는 쪽
  std::size_t told = 0;
  std::set<std::string> who;  // "이쪽은 켜져 있는데 상대는 꺼져 있다" 를 받는 쪽 (listed) 도 붙는 쪽 (sure) 도 적었다
  for (auto at = log.find("이쪽은 보안이 켜져 있는데 상대는 꺼져 있다"); at != std::string::npos; at = log.find("이쪽은 보안이 켜져 있는데 상대는 꺼져 있다", at + 1)) {
    ++told;
    const auto start = log.rfind("127.0.0.1:", at);
    who.insert(log.substr(start, log.find(' ', start) - start));
  }
  CHECK(told >= 2 && who.size() >= 2);
  // 뜰 때의 오류: 공개키 없는 서버 (어느 것인지), 비밀키 없이 목록
  const auto fails = [](Context::Options options) -> std::string {
    try {
      Context context(options);
      return {};
    } catch (const std::invalid_argument& error) {
      return error.what();
    }
  };
  auto bare = app("bare");
  bare.network.add_server("127.0.0.1", 1);
  CHECK(has(fails(bare), "127.0.0.1:1 의 공개키가 없다") && fails(off(bare)).empty());
  auto keyless = app("keyless", {}, {"viz"});
  keyless.network.secret_key.clear();
  CHECK(has(fails(keyless), "비밀키가 없다") && fails(off(keyless)).empty());
  keyless.network.clients.clear();
  CHECK(fails(keyless).empty());  // 아무도 못 붙지만 뜬다
}

// 말이 없으면 끔: 누구나 붙어 명령한다. 열쇠나 clients 를 적고 말이 없으면 뜨지 않는다 (막은 줄 알고 여는 일이 없게)
SRF_TEST(security_is_off_unless_said) {
  const auto unsaid = [](const std::string& name) {
    Context::Options options;
    options.network.name = name, options.network.host = "127.0.0.1", options.network.announce = false;
    return options;
  };
  Context robot(unsaid("robot"));
  auto anyone = unsaid("anyone");
  anyone.network.add_server("127.0.0.1", port(robot));
  Context viz(anyone);
  std::atomic<int> got{0};
  auto sub = robot.topics().subscribe<String>("cmd_vel", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { viz.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return got > 0; }));
  CHECK(!robot.peer_network()->security());
  {  // 밖으로 열면 경고가 나온다
    Console console;
    auto wide = unsaid("wide");
    wide.network.host = "0.0.0.0";
    { Context open(wide); }
    CHECK(has(console.text(), "이 네트워크의 누구나 붙어 명령할 수 있다"));
  }
  auto listed = unsaid("listed"), key = unsaid("key"), known = unsaid("known"), server = unsaid("server");
  listed.network.add_client("viz", public_key("viz"));
  key.network.secret_key = secret_key("key");
  known.network.add_app("pak", public_key("pak"));
  server.network.add_server("127.0.0.1", port(robot), public_key("robot"));
  auto file = unsaid("file");
  file.network.in_file = true;  // 값이 비었어도 (clients: []) 적은 것이다
  for (auto options : {listed, key, known, server, file}) {
    std::string why;
    try { Context context(options); } catch (const std::invalid_argument& error) { why = error.what(); }
    CHECK(has(why, "network.security: true") && !has(why, "secret_key:"));
    options.network.security = false;  // 끈다고 적으면 뜬다
    Context off(options);
  }
  // 도는 중에 더하는 서버도 같다: 준 열쇠를 말없이 버리고 붙지 않는다
  CHECK_THROWS_AS(viz.peer_network()->add_server(srf_engine::net::PeerServer("127.0.0.1:1", public_key("robot"))), std::invalid_argument);
}

// 한 PC 의 App 들이 열쇠 하나를 같이 쓴다. 다른 기계는 그 줄에 공개키를 하나 더
SRF_TEST(one_line_for_any_name_lets_in_everything_of_that_machine) {
  Context robot(listing(app("robot"), {line("/.*/", {"desktop", "laptop"})}));
  Context any(to_server("any", port(robot), "robot", "desktop")), other(to_server("other", port(robot), "robot", "laptop")), wrong(to_server("wrong", port(robot), "robot", "else"));
  CHECK(eventually([&] { return attached(robot) == std::set<std::string>{"any", "other"}; }));
  std::this_thread::sleep_for(300ms);
  CHECK(wrong.peer_network()->peers().empty());
}

// phone 은 목록에 있고 자기 열쇠도 맞다. 그래도 pc 인 척은 못 한다: 바로 붙어서도, router 를 거쳐서도
SRF_TEST(listed_app_cannot_speak_as_another) {
  for (const bool routed : {false, true}) {
    Context hub(plain(router()));
    std::atomic<int> as_pc{0}, pictures{0};  // pc 의 것만 받는다고 적은 구독
    std::mutex mutex;
    std::vector<std::string> heard;  // "보낸 App:글"
    Context robot(plain(app("robot", routed ? std::vector<std::uint16_t>{port(hub)} : std::vector<std::uint16_t>{}, {"pc", "phone"})));
    auto all = robot.topics().subscribe<String>("cmd_vel", [&](const String& m) { std::lock_guard<std::mutex> lock(mutex); heard.push_back(message_origin().name + ":" + m.data); }, srf_engine::QOS_KEEP_ALL);
    auto chosen = robot.topics().subscribe<String>("cmd_vel", [&](const String& m) { as_pc += m.data != "pc"; }, srf_engine::QOS_KEEP_ALL, app_named("pc"));
    auto camera = robot.topics().subscribe<srf_engine::msgs::Image>("camera", [&](const srf_engine::msgs::Image&) { ++pictures; }, srf_engine::QOS_SENSOR_DATA, app_named("pc"));
    auto who = robot.services().create_service<String, String>("who", [&](const String&) { return String{message_origin().name}; });
    const auto count = [&](const std::string& what) { std::lock_guard<std::mutex> lock(mutex); return std::count(heard.begin(), heard.end(), what); };

    std::atomic<int> mode{0}, touched{0};
    std::atomic<std::uint64_t> pc_id{0};
    std::vector<Frame> recorded;  // pc 가 정말 보낸 명령
    const std::uint16_t target = routed ? port(hub) : port(robot);
    Relay from_pc(target, [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
      if (from_client && is_topic(frame, "cmd_vel")) { std::lock_guard<std::mutex> lock(mutex); recorded.push_back(frame); }
      return {frame};
    });
    const auto as = [&](std::vector<std::uint8_t>& bytes, std::size_t at) { for (int i = 0; i < 8; ++i) bytes.at(at + static_cast<std::size_t>(i)) = static_cast<std::uint8_t>(pc_id.load() >> (8 * i)); };
    Relay from_phone(target, [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
      Frame out = frame;
      if (!from_client) return {out};
      if (frame.type == kFramePeerControl && frame.topic == "__apps") {  // 자기 이름을 pc 라고 소문낸다
        std::string text(frame.payload.begin(), frame.payload.end());
        for (std::size_t at; (at = text.find("\tphone\n")) != std::string::npos;) text.replace(at, 7, "\tpc\n");
        out.payload.assign(text.begin(), text.end());
      }
      if (mode == 1 && (is_topic(frame, "cmd_vel") || is_topic(frame, "camera"))) ++touched, as(out.payload, 3);  // 낸 App = pc
      if (mode == 2 && frame.type == kFrameRpcRequest) {
        auto envelope = decode_rpc_envelope(frame.payload);
        envelope->caller = pc_id;
        out.payload = encode_rpc_envelope(*envelope);
        ++touched;
      }
      if (mode == 3 && is_topic(frame, "cmd_vel")) {  // pc 의 도장이 든 것을 그대로 다시
        std::lock_guard<std::mutex> lock(mutex);
        ++touched;
        return recorded;
      }
      return {out};
    });
    const auto speaker = [&](const std::string& name, std::uint16_t at) { return plain(routed ? knowing(to_server(name, at, "router"), "robot") : to_server(name, at, "robot")); };
    Context pc(speaker("pc", from_pc.port)), phone(speaker("phone", from_phone.port));
    pc_id = pc.id();
    const auto say = [&](Context& context, const std::string& text) { context.topics().publish("cmd_vel", String{text}, srf_engine::QOS_KEEP_ALL); };
    CHECK(eventually([&] { say(pc, "pc"); say(phone, "phone"); return count("pc:pc") > 2 && count("phone:phone") > 2; }));
    CHECK(count("pc:phone") == 0 && as_pc == 0);  // 소문은 이름을 못 바꾼다
    const auto asked = phone.services().call<String, String>("who", String{}).data;
    CHECK_EQ(std::string("phone"), asked);
    std::this_thread::sleep_for(200ms);

    const auto total = [&] { std::lock_guard<std::mutex> lock(mutex); return heard.size(); };
    srf_engine::msgs::Image image;
    image.width = image.height = image.step = 2, image.encoding = "mono8", image.data.assign(4, 1);
    const auto before = total();
    mode = 1;
    CHECK(eventually([&] { say(phone, "forged"); phone.topics().publish("camera", image, srf_engine::QOS_SENSOR_DATA); return touched > 10; }));
    std::this_thread::sleep_for(200ms);
    CHECK(total() == before && as_pc == 0 && pictures == 0);
    mode = 2;
    std::string answer;
    try { answer = phone.services().call<String, String>("who", String{}).data; } catch (const std::exception& error) { answer = std::string("! ") + error.what(); }
    CHECK(answer.rfind("! ", 0) == 0);
    mode = 3;
    const int seen = touched;
    for (int i = 0; i < 3; ++i) say(phone, "replay");
    CHECK(eventually([&] { return touched >= seen + 3; }));
    std::this_thread::sleep_for(200ms);
    CHECK_EQ(before, total());
    mode = 0;  // 정직하면 다시 된다. pc 의 영상도 온다
    CHECK(eventually([&] { say(pc, "pc"); say(phone, "phone"); pc.topics().publish("camera", image, srf_engine::QOS_SENSOR_DATA); return total() > before + 3 && pictures > 0; }));
  }
}

// router 가 중앙 서버: 로봇들과 화면이 거기에 붙는다. router 는 넘기기만 하고, 로봇마다 자기 목록이 있다
SRF_TEST(robots_and_a_viewer_meet_at_a_router_with_a_list) {
  const auto encode = [](const std::any& value) { return std::vector<std::uint8_t>{static_cast<std::uint8_t>(std::any_cast<int>(value))}; };
  const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any { return size == 1 ? std::any(static_cast<int>(data[0])) : std::any{}; };
  ActionCodec codec;
  codec.name = "center_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = encode;
  codec.decode_goal = codec.decode_feedback = codec.decode_result = decode;
  register_action_codec(std::move(codec));
  auto center = router();
  center.network.relay.filter.apps = {"viz"};
  Context hub(listing(center, {line("/robot.*/", {"robot1", "robot2"}), line("viz", {"viz", "tablet viz"})}));
  const auto robot = [&](const std::string& name, const std::vector<std::string>& whose) { return listing(to_server(name, port(hub), "router"), {line("viz", whose)}); };
  Robot one(robot("robot1", {"viz", "tablet viz"})), two(robot("robot2", {"viz"}));
  srf_engine::ActionServer<int, int, int> server(one.context, "center_action", [](srf_engine::ServerGoalHandle<int, int>& handle) {
    handle.publish_feedback(handle.goal() + 1);
    return handle.goal() * 2;
  });
  Watcher viz(knowing(knowing(to_server("viz", port(hub), "router"), "robot1"), "robot2"));
  // 자기 열쇠로 남의 이름을 대거나 목록에 없는 것
  Context fake(to_server("viz", port(hub), "router", "robot1")), tablet(to_server("tablet", port(hub), "router", "viz"));
  CHECK(eventually([&] {
    for (auto* each : {&one, &two}) each->context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    viz.context.topics().publish("cmd_vel", String{"both"}, srf_engine::QOS_KEEP_ALL);
    return viz.scans > 4 && viz.maps == 2 && one.drives > 0 && two.drives > 0;  // 토픽 · latched
  }));
  CHECK_EQ(std::string("robot1 hi"), viz.call("robot1/who", "hi"));  // 서비스
  CHECK_EQ(std::string("robot2 hi"), viz.call("robot2/who", "hi"));
  srf_engine::ActionClient<int, int, int> client(viz.context, "center_action");
  std::atomic<int> feedback{0};
  const auto result = client.send_goal(21, [&](const int& value) { feedback = value; })->result();
  CHECK(result.status == srf_engine::GoalStatus::Succeeded && std::any_cast<int>(result.result) == 42 && feedback == 22);
  std::this_thread::sleep_for(200ms);
  const int before = two.drives;
  viz.context.topics().publish("cmd_vel", String{"one"}, srf_engine::QOS_KEEP_ALL, app_named("robot1"));
  one.context.topics().publish("cmd_vel", String{"robot"}, srf_engine::QOS_KEEP_ALL);  // 로봇끼리는 몰지 못한다
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(before, two.drives.load());
  CHECK(attached(hub) == (std::set<std::string>{"robot1", "robot2", "viz"}) && hub.peer_network()->peers().size() == 3);
  CHECK(fake.peer_network()->peers().empty() && tablet.peer_network()->peers().empty());
  Watcher late(knowing(knowing(to_server("viz", port(hub), "router", "tablet viz"), "robot1"), "robot2"));  // 다른 기계의 viz: robot1 만 그 키를 적어 두었다
  CHECK(eventually([&] { return late.maps == 1; }));
  CHECK_EQ(std::string("robot1 x"), late.call("robot1/who", "x"));
  CHECK(has(late.call("robot2/who", "x"), "받지 않는다"));
}

namespace {
Context::Options unlocked(const std::string& name, const std::vector<std::uint16_t>& servers = {}) {
  Context::Options options;
  options.network.security = false;
  options.network.name = name, options.network.host = "127.0.0.1", options.network.announce = false, options.network.relay.enabled = true;
  for (const auto at : servers) options.network.add_server("127.0.0.1", at);
  return options;
}
bool about(const Frame& frame, const std::string& name) { return (frame.type == kFramePeerTopic || frame.type == kFramePeerTopicPacked) && frame.topic.substr(0, frame.topic.find('\0')) == name; }
// 이 토픽의 프레임을 count 개 모았다가 거꾸로 보낸다: 남긴 것을 다시 주는 사이 새것이 앞지른 것
struct Reverse {
  std::string topic;
  std::size_t count;
  std::atomic<std::size_t> held{0};
  std::vector<Frame> kept{};
  std::vector<Frame> operator()(const Frame& frame) {
    if (!about(frame, topic) || held >= count) return {frame};
    kept.push_back(frame);
    if (++held < count) return {};
    return {kept.rbegin(), kept.rend()};
  }
};
struct Texts {
  std::mutex mutex;
  std::vector<std::string> got;
  srf_engine::Subscription<String> subscription;
  Texts(Context& context, const std::string& topic, const srf_engine::QoS& qos) : subscription(context.topics().subscribe<String>(topic, [this](const String& m) { std::lock_guard<std::mutex> lock(mutex); got.push_back(m.data.substr(0, 8)); }, qos)) {}
  ~Texts() { subscription.cancel(); }
  std::string all() {
    std::lock_guard<std::mutex> lock(mutex);
    std::string out;
    for (const auto& text : got) out += text + " ";
    return out;
  }
};
}  // namespace

// 큰 지도를 다시 주는 사이 새 지도를 내면 새것이 먼저 닿는다: 옛것이 새것을 덮고 남으면 안 된다
SRF_TEST(an_older_latched_value_does_not_replace_a_newer_one) {
  auto two = srf_engine::QOS_LATCHED;
  two.depth = 2;
  for (const bool keyed : {true, false}) {
    Context robot(keyed ? plain(app("robot", {}, {"viz"})) : unlocked("robot"));
    Reverse map{"map", 2}, tf{"tf_static", 2}, log{"log", 3};
    Relay relay(port(robot), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
      if (from_client) return {frame};
      return about(frame, "map") ? map(frame) : about(frame, "tf_static") ? tf(frame) : log(frame);
    });
    auto options = keyed ? plain(app("viz")) : unlocked("viz");
    options.network.add_server("127.0.0.1", relay.port, keyed ? public_key("robot") : "");
    Context viz(options);
    Texts maps(viz, "map", srf_engine::QOS_LATCHED), tfs(viz, "tf_static", srf_engine::QOS_LATCHED), logs(viz, "log", two);
    CHECK(eventually([&] { return robot.topics().create_publisher<String>("log").get_subscription_count() > 0; }));
    const auto say = [&](auto& from, Reverse& line, const std::string& text, const srf_engine::QoS& qos) {
      const std::size_t before = line.held;
      from.publish(line.topic, String{text}, qos);
      CHECK(eventually([&] { return line.held > before; }));
    };
    srf_engine::Node front(robot, "front"), back(robot, "back");
    for (const auto* text : {"old", "new"}) say(front, map, text, srf_engine::QOS_LATCHED);
    say(front, tf, "front", srf_engine::QOS_LATCHED), say(back, tf, "back", srf_engine::QOS_LATCHED);
    for (const auto* text : {"1", "2", "3"}) say(front, log, text, two);
    CHECK(eventually([&] { return !logs.all().empty(); }));
    std::this_thread::sleep_for(300ms);
    CHECK_EQ(std::string("new "), maps.all());
    CHECK_EQ(std::string("back front "), tfs.all());  // 다른 노드가 낸 것은 저마다
    CHECK_EQ(std::string("3 2 "), logs.all());
    Texts late(viz, "map", srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return late.all() == "new "; }));
  }
}

// 느린 상대의 줄: depth 는 낸 노드마다 (다른 App 의 같은 번호 노드와도 따로), 명령 (depth 1) 은 App 의 최신 하나만, 큰 것은 노드가 많아도 바이트 상한까지
SRF_TEST(the_queue_to_a_slow_app_counts_the_depth_per_node) {
  Context hub(unlocked("hub"));
  std::atomic<bool> stall{false};
  Relay slow(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    while (stall && !from_client) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  Context one(unlocked("one", {port(hub)})), two(unlocked("two", {port(hub)})), viz(unlocked("viz", {slow.port}));
  Texts log(viz, "log", srf_engine::QOS_KEEP_ALL), command(viz, "command", srf_engine::QOS_KEEP_ALL), fill(viz, "fill", srf_engine::QOS_KEEP_ALL), big(viz, "big", srf_engine::QOS_DEFAULT);
  for (Context* robot : {&one, &two})
    for (const char* topic : {"log", "command", "fill", "big"}) CHECK(eventually([&] { return robot->topics().create_publisher<String>(topic).get_subscription_count() > 0; }));
  srf_engine::Node a(one, "a"), b(one, "b"), other(two, "a");
  std::string noise(1 << 20, 'x');
  for (std::uint32_t i = 0, x = 1; i < noise.size(); ++i) x = x * 1103515245 + 12345, noise[i] = static_cast<char>(x >> 16);
  stall = true;
  for (int i = 0; i < 24; ++i) one.topics().publish("fill", String{noise}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(500ms);
  for (const char* text : {"a1", "a2", "a3"}) a.publish("log", String{text}, srf_engine::QoS{2});
  b.publish("log", String{"b1"}, srf_engine::QoS{2});
  for (const char* text : {"c1", "c2", "c3"}) other.publish("log", String{text}, srf_engine::QoS{2});
  a.publish("command", String{"go"}, srf_engine::QOS_COMMAND), b.publish("command", String{"faster"}, srf_engine::QOS_COMMAND);
  a.publish("command", String{"go"}, srf_engine::QOS_COMMAND), b.publish("command", String{"stop"}, srf_engine::QOS_COMMAND);
  std::this_thread::sleep_for(500ms);  // 모두 가운데 App 의 줄에
  std::vector<std::unique_ptr<srf_engine::Node>> cameras;
  for (int n = 0; n < 12; ++n) cameras.push_back(std::make_unique<srf_engine::Node>(one, "camera" + std::to_string(n)));
  const auto links = [&] { return srf_engine::Json::parse(hub.services().call<srf_engine::msgs::Empty, String>("srf/apps/" + hex(hub.id()), {}).data).value()["links"].as_array(); };
  double most = 0.0;
  for (int i = 0; i < 10; ++i)
    for (auto& camera : cameras) {
      camera->publish("big", String{noise});
      for (const auto& link : links()) most = std::max(most, link["queued_bytes"].as_double());
    }
  std::printf("  가장 많이 밀린 것 %.0f MB\n", most / (1 << 20));
  CHECK(most > 40.0 * (1 << 20) && most < 66.0 * (1 << 20));
  stall = false;
  CHECK(eventually([&] { return !command.all().empty() && log.all().size() >= 15; }));
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(std::string("stop "), command.all());
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    std::sort(log.got.begin(), log.got.end());  // 두 App 의 차례는 정해져 있지 않다
  }
  CHECK_EQ(std::string("a2 a3 b1 c2 c3 "), log.all());
}

// latched 는 큐의 상한에 들지 않는다: 노드 번호를 끝없이 지어 내는 App 이 있어도 가운데 App 의 줄은 끝이 있다
SRF_TEST(the_queue_to_a_slow_app_is_bounded_when_a_sender_makes_up_nodes) {
  Context hub(unlocked("hub"));
  std::atomic<bool> stall{false};
  Relay slow(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    while (stall && !from_client) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  constexpr std::uint32_t kNodes = 40000;
  Relay liar(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    if (!from_client || !is_topic(frame, "state")) return {frame};
    std::vector<Frame> out(kNodes, frame);
    for (std::uint32_t i = 0; i < kNodes; ++i)
      for (int byte = 0; byte < 4; ++byte) out[i].payload[11 + byte] = static_cast<std::uint8_t>((1000 + i) >> (8 * byte)), out[i].payload[39 + byte] = static_cast<std::uint8_t>((1 + i) >> (8 * byte));  // seq · 노드 번호
    return out;
  });
  Context robot(unlocked("robot", {liar.port})), viz(unlocked("viz", {slow.port}));
  Texts state(viz, "state", srf_engine::QOS_LATCHED), fill(viz, "fill", srf_engine::QOS_KEEP_ALL);
  for (const char* topic : {"state", "fill"}) CHECK(eventually([&] { return robot.topics().create_publisher<String>(topic).get_subscription_count() > 0; }));
  std::string noise(1 << 20, 'x');
  for (std::uint32_t i = 0, x = 1; i < noise.size(); ++i) x = x * 1103515245 + 12345, noise[i] = static_cast<char>(x >> 16);
  stall = true;
  for (int i = 0; i < 24; ++i) robot.topics().publish("fill", String{noise}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(500ms);
  robot.topics().publish("state", String{"x"}, srf_engine::QOS_LATCHED);
  const auto links = [&] { return srf_engine::Json::parse(hub.services().call<srf_engine::msgs::Empty, String>("srf/apps/" + hex(hub.id()), {}).data).value()["links"].as_array(); };
  double most = 0.0;
  for (int i = 0; i < 60; ++i, std::this_thread::sleep_for(100ms))
    for (const auto& link : links()) most = std::max(most, link["queued"].as_double());
  std::printf("  노드 %u 개를 지어냈다: 줄에 가장 많이 %.0f\n", kNodes, most);
  CHECK(most > 16000.0 && most < 16500.0);
  stall = false;
}

// 한 토픽에 작은 것을 내는 노드와 큰 것을 내는 노드가 있어도, 느린 상대에게는 노드마다 새것이 남는다
SRF_TEST(a_big_message_of_another_node_does_not_keep_the_old_small_ones) {
  Context hub(unlocked("hub"));
  std::atomic<bool> stall{false};
  Relay slow(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    while (stall && !from_client) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  Context robot(unlocked("robot", {port(hub)})), viz(unlocked("viz", {slow.port}));
  Texts mixed(viz, "mixed", srf_engine::QOS_KEEP_ALL), fill(viz, "fill", srf_engine::QOS_KEEP_ALL);
  for (const char* topic : {"mixed", "fill"}) CHECK(eventually([&] { return robot.topics().create_publisher<String>(topic).get_subscription_count() > 0; }));
  srf_engine::Node a(robot, "a"), b(robot, "b");
  std::string noise(1 << 20, 'x');
  for (std::uint32_t i = 0, x = 1; i < noise.size(); ++i) x = x * 1103515245 + 12345, noise[i] = static_cast<char>(x >> 16);
  stall = true;
  for (int i = 0; i < 24; ++i) robot.topics().publish("fill", String{noise}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(500ms);
  for (int i = 0; i < 5; ++i) a.publish("mixed", String{"s" + std::to_string(i)}, srf_engine::QoS{5});
  b.publish("mixed", String{"bigbytes" + noise}, srf_engine::QoS{5});
  for (int i = 5; i < 10; ++i) a.publish("mixed", String{"s" + std::to_string(i)}, srf_engine::QoS{5});
  std::this_thread::sleep_for(500ms);  // 모두 가운데 App 의 줄에
  stall = false;
  CHECK(eventually([&] { return mixed.all().find("s9") != std::string::npos; }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ("bigbytes s5 s6 s7 s8 s9 ", mixed.all());
}

// 느린 App 의 보내기 큐에서도: 나중에 줄을 선 옛것이 기다리던 새것을 밀어내지 않는다
SRF_TEST(an_older_latched_value_does_not_push_a_newer_one_out_of_the_queue) {
  Context hub(unlocked("hub"));
  Reverse map{"map", 2};
  Relay swaps(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> { return from_client ? map(frame) : std::vector<Frame>{frame}; });
  std::atomic<bool> stall{false};
  Relay slow(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    while (stall && !from_client) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  Context robot(unlocked("robot", {swaps.port})), viz(unlocked("viz", {slow.port}));
  Texts maps(viz, "map", srf_engine::QOS_LATCHED), fill(viz, "fill", srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return robot.topics().create_publisher<String>("fill").get_subscription_count() > 0; }));
  stall = true;
  std::string noise(1 << 20, 'x');
  for (std::uint32_t i = 0, x = 1; i < noise.size(); ++i) x = x * 1103515245 + 12345, noise[i] = static_cast<char>(x >> 16);
  for (int i = 0; i < 24; ++i) robot.topics().publish("fill", String{noise}, srf_engine::QOS_KEEP_ALL);
  for (std::size_t i = 0; i < 2; ++i) {
    robot.topics().publish("map", String{i == 0 ? "old" : "new"}, srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return map.held > i; }));
  }
  std::this_thread::sleep_for(500ms);  // 둘 다 가운데 App 의 큐에
  stall = false;
  CHECK(eventually([&] { return !maps.all().empty(); }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(std::string("new "), maps.all());
}

// 로봇의 이름으로 큰 순번을 지어 보내도 (도장이 없다) 로봇의 진짜 값을 막지 못한다: 받는 App 에서도, 가운데 App 의 큐에서도
SRF_TEST(a_forged_latched_value_does_not_block_the_real_one) {
  Context hub(plain(router()));
  Robot robot(plain(app("robot", {port(hub)}, {"viz"})));
  std::atomic<bool> stall{false};
  Relay slow(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    while (stall && !from_client) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  auto options = plain(knowing(app("viz"), "robot"));
  options.network.add_server("127.0.0.1", slow.port, public_key("router"));
  Context viz(options);
  Texts maps(viz, "map", srf_engine::QOS_LATCHED), fill(viz, "fill", srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return maps.all() == "map of r "; }));
  Forger forger(port(hub));
  CHECK(eventually([&] { return hub.peer_network()->peers().size() == 3; }));
  std::this_thread::sleep_for(200ms);
  const auto forge = [&] { forger.topic("map", Kind::String, robot.context.id(), encoded(String{"forged"}), true, viz.id()); };
  forge();
  std::this_thread::sleep_for(200ms);
  robot.context.topics().publish("map", String{"second"}, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return maps.all() == "map of r second "; }));
  stall = true;
  std::string noise(1 << 20, 'x');
  for (std::uint32_t i = 0, x = 1; i < noise.size(); ++i) x = x * 1103515245 + 12345, noise[i] = static_cast<char>(x >> 16);
  for (int i = 0; i < 24; ++i) robot.context.topics().publish("fill", String{noise}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(300ms);
  forge();
  std::this_thread::sleep_for(200ms);
  robot.context.topics().publish("map", String{"third"}, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(500ms);
  stall = false;
  CHECK(eventually([&] { return maps.all() == "map of r second third "; }));
}

// 바로 붙은 App 은 그 App 의 연결 목록에 내가 아직 없어도 닿는다 (고리에서 옛 목록이 다른 길로 먼저 온다): 남긴 값과 노드 이름을 지우지 않는다
SRF_TEST(a_neighbor_with_an_old_link_list_is_not_forgotten) {
  Context hub(unlocked("hub"));
  std::atomic<int> stripped{0};
  Relay relay(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    if (!from_client || frame.type != kFramePeerControl || frame.topic != "__links") return {frame};
    std::string text(frame.payload.begin(), frame.payload.end());
    const auto at = text.find("\n" + hex(hub.id()));
    if (at == std::string::npos) return {frame};
    text.erase(at, 1 + hex(hub.id()).size());
    ++stripped;
    return {{frame.type, frame.topic, frame.kind, {text.begin(), text.end()}}};
  });
  Context robot(unlocked("robot", {relay.port}));
  Texts first(hub, "map", srf_engine::QOS_LATCHED);
  srf_engine::Node server(robot, "map_server");
  server.publish("map", String{"map"}, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return first.all() == "map "; }));
  const int before = stripped;
  Context other(unlocked("other", {port(robot)}));  // 로봇의 목록이 바뀌어 다시 온다
  CHECK(eventually([&] { return stripped > before; }));
  std::this_thread::sleep_for(300ms);
  Texts late(hub, "map", srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return late.all() == "map "; }, 2000ms));
}

// 막 붙은 App 의 goal: 요청이 내 구독보다 먼저 닿으면 서버가 결과 · 피드백을 버린다. 그래서 요청 앞에 구독을 보낸다
SRF_TEST(a_goal_tells_its_subscription_before_it_asks) {
  ActionCodec codec;
  codec.name = "early_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = [](const std::any& value) { return std::vector<std::uint8_t>{static_cast<std::uint8_t>(std::any_cast<int>(value))}; };
  codec.decode_goal = codec.decode_feedback = codec.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any { return size == 1 ? std::any(static_cast<int>(data[0])) : std::any{}; };
  register_action_codec(codec);
  for (const bool keyed : {true, false}) {
    Context robot(keyed ? plain(app("robot", {}, {"viz"})) : unlocked("robot"));
    srf_engine::ActionServer<int, int, int> server(robot, "early_action", [](srf_engine::ServerGoalHandle<int, int>& handle) { handle.publish_feedback(7); return handle.goal() + 1; });
    std::atomic<bool> lose{true};
    std::atomic<int> lost{0};
    Relay relay(port(robot), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
      const bool list = keyed ? frame.type == kFrameSession && frame.payload.size() > 18 && frame.payload[18] == 3 : frame.type == kFramePeerControl && frame.topic == "__subscribe";
      if (from_client && lose && list) return ++lost, std::vector<Frame>{};
      return {frame};
    });
    auto options = keyed ? plain(app("viz")) : unlocked("viz");
    options.network.add_server("127.0.0.1", relay.port, keyed ? public_key("robot") : "");
    Context viz(options);
    srf_engine::ActionClient<int, int, int> client(viz, "early_action");
    CHECK(eventually([&] { return !viz.peer_network()->remote_services().empty() && lost > 0; }));
    std::atomic<int> feedback{0};
    lose = false;
    const auto result = client.send_goal(1, [&](const int& value) { feedback = value; })->result(3.0);
    CHECK(result.status == srf_engine::GoalStatus::Succeeded);
    CHECK_EQ(7, feedback.load());
  }
}

// 막 붙어 허브의 서비스 목록이 아직이다: 허브에게 짐작으로 보내면 허브의 것이 아니라 답이 없다. 목록을 기다렸다 한 번만 보낸다
SRF_TEST(a_call_waits_for_the_list_of_services) {
  Context hub(plain(router()));
  Robot robot(plain(app("robot", {port(hub)}, {"viz"})));
  CHECK(eventually([&] { return !hub.peer_network()->remote_services().empty(); }));
  std::atomic<bool> hold{true};
  std::atomic<int> held{0}, asked{0};
  Relay relay(port(hub), [&](const Frame& frame, bool from_client) -> std::vector<Frame> {
    if (from_client) asked += frame.type == kFrameRpcRequest;
    else if (frame.type == kFramePeerControl && frame.topic == "__services") while (++held, hold) std::this_thread::sleep_for(5ms);
    return {frame};
  });
  auto options = plain(knowing(app("viz"), "robot"));
  options.network.add_server("127.0.0.1", relay.port, public_key("router"));
  Watcher viz(options);
  CHECK(eventually([&] { return held > 0 && !viz.context.peer_network()->peers().empty(); }));
  std::string answer, nobody;
  std::thread call([&] { answer = viz.call("robot/who", "hi"); });
  std::thread other([&] { nobody = viz.call("nobody/here", ""); });
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(0, asked.load());
  hold = false;
  call.join(), other.join();
  CHECK_EQ(std::string("robot hi"), answer);
  CHECK(has(nobody, "no peer serves"));
  CHECK_EQ(1, asked.load());
  CHECK_EQ(1, robot.asked.load());
}
