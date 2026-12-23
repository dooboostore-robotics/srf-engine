// 토큰 있는 App 과 끝에서 끝까지 (src/net/session.hpp): 세션 기계만 따로, 그리고 가운데 App (중계) 이 나쁜 짓을 할 때
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../src/net/session.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::Context;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;

namespace {

std::string secret(std::string text) {
  text.resize(kMinTokenLength, '.');
  return text;
}

struct Pair {  // I (id 1) 가 R (id 2) 의 토큰으로 세션을 연다
  double now = 100.0;
  Sessions opener{1, "", [this] { return now; }}, accepter{2, secret("robot"), [this] { return now; }};
  bool open(const std::string& token = secret("robot")) {
    const auto accept = accepter.receive(1, opener.open(2, token));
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
  const auto slow = p.accepter.receive(1, p.opener.open(2, secret("robot")));
  p.now += 1.0;
  (void)p.opener.open(2, secret("robot"));  // 답이 아직이라 다시 연다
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
  Sessions other{3, secret("robot"), [&] { return p.now; }};  // 토큰이 같아도 키가 다르다
  const auto accept = other.receive(1, p.opener.open(3, secret("robot")));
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

SRF_TEST(session_open_needs_the_right_token_and_scheme) {
  Pair p;
  const auto wrong = p.accepter.receive(1, p.opener.open(2, secret("other")));
  CHECK(p.opener.receive(2, *wrong.reply).refused == Refusal::WrongToken);
  auto older = p.opener.open(2, secret("robot"));
  older[0] = 0;  // 확인 방식을 낮춘다
  CHECK(p.opener.receive(2, *p.accepter.receive(1, older).reply).refused == Refusal::Scheme);
  Sessions plain{4, "", [&] { return p.now; }};
  const auto none = plain.receive(1, p.opener.open(4, secret("robot")));
  CHECK(p.opener.receive(4, *none.reply).refused == Refusal::NoToken);
  // 내가 보낸 요청에 대한 거절이 아니면 듣지 않는다
  Pair q;
  const auto request = q.opener.open(2, secret("robot"));
  CHECK(!q.opener.receive(2, *wrong.reply).refused);
  CHECK(q.opener.receive(2, *q.accepter.receive(1, request).reply).opened);
  // 답을 바꾼다: 받는 쪽을 가장할 수 없다
  auto forged = q.accepter.receive(1, q.opener.open(2, secret("robot")));
  forged.reply->back() ^= 1;
  CHECK(!q.opener.receive(2, *forged.reply).opened);
}

SRF_TEST(session_replayed_open_does_not_replace_a_live_one_or_pile_up) {
  Pair p;
  const auto recorded = p.opener.open(2, secret("robot"));
  CHECK(p.opener.receive(2, *p.accepter.receive(1, recorded).reply).opened);
  CHECK(p.list("x") == "x");
  int answered = 0;
  for (int i = 0; i < 1000; ++i) answered += p.accepter.receive(1, recorded).reply.has_value();
  CHECK_EQ(1000, answered);  // App 하나에 kMaxPerApp 개만 두고 가장 오래된 것을 지운다
  CHECK(p.accepter.check(1, "topic a", kBody, *p.opener.seal(2, "topic a", kBody)) == Trust::Mine);  // 산 세션은 그대로
  // 토큰을 아는 App 이 id 를 바꿔 가며 열다 말아도 상한이 있고, 시간이 지나면 비운다
  answered = 0;
  for (std::uint64_t id = 10; id < 500; ++id) {
    Sessions opener{id, "", [&] { return p.now; }};
    answered += p.accepter.receive(id, opener.open(2, secret("robot"))).reply.has_value();
  }
  CHECK(answered <= static_cast<int>(Sessions::kMaxOpening));
  p.now += Sessions::kOpening + 0.1;
  p.accepter.expire();
  Sessions late{600, "", [&] { return p.now; }};
  CHECK(p.accepter.receive(600, late.open(2, secret("robot"))).reply.has_value());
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

// ---- 네트워크로 ----
namespace {

Context::Options app(const std::string& name, const std::vector<std::uint16_t>& servers = {}, const std::string& own = {}) {
  Context::Options options;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.rpc_timeout_sec = 2.0;
  options.network.token = own;
  for (const auto port : servers) options.network.add_server("127.0.0.1", port);
  return options;
}
Context::Options router() {
  auto options = app("router");
  options.network.relay = true;
  return options;
}
Context::Options knowing(Context::Options options, const std::string& name, const std::string& token) {
  options.network.add_app(name, token);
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

// 토큰 있는 로봇: 명령을 받고, scan 과 (늦게 온 구독자도 받는) map 을 낸다
struct Robot {
  Context context;
  std::atomic<int> drives{0};
  std::string last;
  std::mutex mutex;
  srf_engine::Subscription<String> commands;
  srf_engine::ServiceServer who;
  Robot(const Context::Options& options) : context(options) {
    commands = context.topics().subscribe<String>("cmd_vel", [this](const String& m) { std::lock_guard<std::mutex> lock(mutex); last = m.data; ++drives; }, srf_engine::QOS_KEEP_ALL);
    who = context.services().create_service<String, String>(context.name() + "/who", [this](const String& m) { return String{context.name() + " " + m.data}; });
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
bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

}  // namespace

SRF_TEST(token_app_works_only_with_apps_that_know_its_token_through_a_relay) {
  Context hub(router());
  const auto at = port(hub);
  Robot robot(app("robot", {at}, secret("robot")));
  Watcher viz(knowing(app("viz", {at}), "robot", secret("robot"))), stranger(app("stranger", {at})), thief(knowing(app("thief", {at}), "robot", secret("guess")));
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
  CHECK(has(without, "토큰이 있는 App") && has(without, "--token-file"));
  CHECK(has(wrong, "토큰이 맞지 않는다"));
  // 토큰을 줄 App 은 regex 로 고를 수 없다: 맞는 토큰이어도 그 이름의 App 이 아니면 쓰지 않는다
  Watcher wide(knowing(app("wide", {at}), "/robot.*/", secret("robot")));
  CHECK(eventually([&] { return has(wide.call("robot/who", "x"), "토큰이 있는 App"); }));
  std::this_thread::sleep_for(500ms);  // 세션을 열 틈을 준 뒤에도
  CHECK(has(wide.call("robot/who", "x"), "토큰이 있는 App"));
  // 늦게 온 App 도 latched 를 받는다
  Watcher late(knowing(app("late", {at}), "robot", secret("robot")));
  CHECK(eventually([&] { return late.maps == 1; }));
}

SRF_TEST(token_app_that_restarts_is_reached_again_by_itself) {
  Context hub(router());
  auto robot = std::make_unique<Robot>(app("robot", {port(hub)}, secret("robot")));
  Watcher viz(knowing(app("viz", {port(hub)}), "robot", secret("robot")));
  const auto drive = [&] { viz.context.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return robot->drives > 0; };
  CHECK(eventually(drive));
  robot.reset();
  robot = std::make_unique<Robot>(app("robot", {port(hub)}, secret("robot")));  // id 가 바뀐다
  const auto start = std::chrono::steady_clock::now();
  CHECK(eventually(drive));
  std::printf("reached again after %.2f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
  CHECK(std::chrono::steady_clock::now() - start < 3s);
}

// 토큰은 받는 App 의 문이다: B 의 토큰으로 붙어 간 A 에게, B 는 답과 A 가 "B 의 것" 이라고 적어 구독한 데이터만 줄 수 있다
SRF_TEST(token_opens_only_the_door_it_belongs_to) {
  Watcher center(app("center", {}, secret("center")));
  auto options = app("robot", {}, secret("robot"));
  options.network.add_server("127.0.0.1", port(center.context), secret("center"));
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
  CHECK(has(center.call("robot/who", "x"), "토큰이 있는 App"));
  {  // 보기만 하는 App 은 토큰이 있어도, 붙어 간 로봇의 것을 받겠다고 할 수 있다. 부르는 것은 그래도 자기 토큰이 있어야 한다
    Robot shown(app("shown", {}, secret("shown")));
    for (const bool open : {false, true}) {
      auto viewer_options = app("viewer", {}, secret("viewer"));
      viewer_options.network.receive_from_known_apps = open;
      viewer_options.network.add_server("127.0.0.1", port(shown.context), secret("shown"));
      Watcher viewer(viewer_options);
      CHECK(eventually([&] { return viewer.call("shown/who", "x") == "shown x"; }));
      for (int i = 0; i < 100 && viewer.scans == 0; ++i) shown.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL), std::this_thread::sleep_for(10ms);
      CHECK_EQ(open, viewer.scans > 0);
      CHECK_EQ(open, viewer.maps > 0);
    }
  }
  // 로봇의 토큰을 알면 된다
  Watcher knows(knowing(app("knows", {}, secret("center")), "robot", secret("robot")));
  auto again = app("robot", {}, secret("robot"));
  again.network.add_server("127.0.0.1", port(knows.context), secret("center"));
  Robot second(again);
  CHECK(eventually([&] {
    knows.context.topics().publish("cmd_vel", String{"knows"}, srf_engine::QOS_KEEP_ALL);
    second.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
    return second.drives > 0 && knows.scans > 0;
  }));
  CHECK_EQ(std::string("robot x"), knows.call("robot/who", "x"));
}

SRF_TEST(token_given_for_an_app_without_one_does_not_quietly_weaken) {
  Context hub(router());
  Robot robot(app("robot", {port(hub)}));  // 토큰이 없다
  Watcher viz(knowing(app("viz", {port(hub)}), "robot", secret("robot")));
  CHECK(eventually([&] { return has(viz.call("robot/who", "x"), "그 App 에는 토큰이 없다"); }));
  robot.context.topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL);
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(0, viz.scans.load());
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
  Robot robot(app("robot", {}, secret("robot")));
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
  options.network.add_server("127.0.0.1", relay.port, secret("robot"));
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
  CHECK(has(viz.call("robot/who", "x"), "토큰이 있는 App"));  // 바뀐 요청은 처리하지 않는다
  mode = -1;
  CHECK_EQ(std::string("robot x"), viz.call("robot/who", "x"));
  mode = 8;  // 처음에 적어 둔 진짜 명령들을 이제 와서 넣는다
  const int late = robot.drives, replayed = touched;
  drive("now");
  CHECK(eventually([&] { return touched > replayed && robot.drives > late; }));
  std::this_thread::sleep_for(100ms);
  CHECK_EQ(late + 1, robot.drives.load());
}

SRF_TEST(cloud_and_image_go_only_to_the_apps_that_know_the_token) {
  Context hub(router());
  Robot robot(app("robot", {port(hub)}, secret("robot")));
  Context viz(knowing(app("viz", {port(hub)}), "robot", secret("robot"))), second(knowing(app("second", {port(hub)}), "robot", secret("robot"))), stranger(app("stranger", {port(hub)}));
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
// 토큰 없이 router 에 붙어, 프레임을 손으로 지어내는 App
struct Forger {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  std::thread drain;
  Forger(std::uint16_t port, std::uint64_t id) {
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(port);
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == 0);
    const std::string hello = "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nnonce=00\nauth=0\nname=forger\nid=" + std::to_string(id) + "\npack=none";
    send({kFramePeerControl, "__hello", Kind::String, {hello.begin(), hello.end()}});
    drain = std::thread([this] {
      FrameReader reader(fd);
      for (Frame frame; reader.read(frame);) {}
    });
  }
  ~Forger() {
    ::shutdown(fd, SHUT_RDWR);
    drain.join();
    ::close(fd);
  }
  void send(Frame frame) { CHECK(write_frames(fd, {std::make_shared<const Frame>(std::move(frame))})); }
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

SRF_TEST(forged_frames_do_not_reach_a_token_app_through_a_router) {
  Context hub(router());
  Robot robot(app("robot", {port(hub)}, secret("robot")));
  std::atomic<int> pictures{0};
  auto picture = robot.context.topics().subscribe<srf_engine::msgs::Image>("camera", [&](const srf_engine::msgs::Image&) { ++pictures; }, srf_engine::QOS_SENSOR_DATA);
  Watcher viz(knowing(app("viz", {port(hub)}), "robot", secret("robot")));
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"viz"}, srf_engine::QOS_KEEP_ALL); return robot.drives > 0; }));
  std::this_thread::sleep_for(200ms);
  const int before = robot.drives;
  Forger forger(port(hub), 77);
  std::this_thread::sleep_for(200ms);
  const auto text = encoded(String{"forged"});
  srf_engine::msgs::Image image;
  image.width = image.height = image.step = 2, image.encoding = "mono8", image.data.assign(4, 1);
  const auto pixels = encoded(image);
  const std::uint64_t me = robot.context.id();
  for (const std::uint64_t origin : {viz.context.id(), std::uint64_t{77}}) {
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
  forger.topic("camera", Kind::Image, 77, pixels, false, me);  // 세션이 없는 App 의 영상
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"viz"}, srf_engine::QOS_KEEP_ALL); return robot.drives > before + 5; }));  // 앞의 것들이 다 지나갔다
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(robot.mutex);
    CHECK_EQ(std::string("viz"), robot.last);
  }
  CHECK(!knows_topic(robot.context, "made_up") && !knows_topic(robot.context, "srf/apps/made_up"));
  CHECK_EQ(0, pictures.load());
  // 아직 막지 못한다 (3 단계): 세션이 있는 App 의 id 를 대면 구독한 영상은 지어낼 수 있다. 막게 되면 이 줄을 뒤집는다
  forger.topic("camera", Kind::Image, viz.context.id(), pixels, false, me);
  CHECK(eventually([&] { return pictures == 1; }));
}

SRF_TEST(token_app_gets_latched_values_published_while_the_middle_app_was_away) {
  auto hub_options = router();
  auto hub = std::make_unique<Context>(hub_options);
  hub_options.network.port = port(*hub);
  Robot robot(app("robot", {hub_options.network.port}, secret("robot")));
  Watcher viz(knowing(app("viz", {hub_options.network.port}), "robot", secret("robot")));
  CHECK(eventually([&] { return viz.maps == 1; }));
  hub.reset();
  CHECK(eventually([&] { return robot.context.peer_network()->peers().empty() && viz.context.peer_network()->peers().empty(); }));
  robot.context.topics().publish("map", String{"new map"}, srf_engine::QOS_LATCHED);
  hub = std::make_unique<Context>(hub_options);
  CHECK(eventually([&] { return viz.maps == 2; }));
  CHECK(eventually([&] { viz.context.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return robot.drives > 0; }));
}

SRF_TEST(action_works_between_apps_that_both_have_tokens) {
  const auto encode = [](const std::any& value) { return std::vector<std::uint8_t>{static_cast<std::uint8_t>(std::any_cast<int>(value))}; };
  const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any { return size == 1 ? std::any(static_cast<int>(data[0])) : std::any{}; };
  ActionCodec codec;
  codec.name = "sealed_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = encode;
  codec.decode_goal = codec.decode_feedback = codec.decode_result = decode;
  register_action_codec(std::move(codec));
  Context robot(app("robot", {}, secret("robot")));
  srf_engine::ActionServer<int, int, int> server(robot, "sealed_action", [](srf_engine::ServerGoalHandle<int, int>& handle) {
    handle.publish_feedback(handle.goal() + 1);
    return handle.goal() * 2;
  });
  auto options = app("center", {}, secret("center"));  // robot 은 center 의 토큰을 모른다
  options.network.add_server("127.0.0.1", port(robot), secret("robot"));
  Context center(options);
  srf_engine::ActionClient<int, int, int> client(center, "sealed_action");
  CHECK(eventually([&] { return !center.peer_network()->remote_services().empty(); }));
  std::atomic<int> feedback{0};
  const auto goal = client.send_goal(21, [&](const int& value) { feedback = value; });
  const auto result = goal->result();
  CHECK(result.status == srf_engine::GoalStatus::Succeeded && std::any_cast<int>(result.result) == 42);
  CHECK_EQ(22, feedback.load());
}
