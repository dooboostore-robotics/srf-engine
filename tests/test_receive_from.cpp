// Node::receive_from · subscribe 의 from: 고르지 않은 App 은 보내지도 않는다 (구독 광고에 실린다)
#include <any>
#include <atomic>
#include <chrono>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::Node;
using srf_engine::msgs::String;
namespace net = srf_engine::net;

namespace {
Context::Options app(const std::string& name, bool security) {
  Context::Options options;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.relay.enabled = true;
  options.network.security = security;
  if (security) options.network.secret_key = secret_key(name);
  return options;
}
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}
// 로봇: scan 을 계속 내고, map 은 남긴다
struct Robot {
  Context context;
  explicit Robot(Context::Options options) : context(std::move(options)) {}
  std::uint16_t port() { return context.peer_network()->port(); }
  void scan() { context.topics().publish("scan", String{"scan"}); }
  void map(const std::string& text) { context.topics().publish("map", String{text}, srf_engine::QOS_LATCHED); }
  std::size_t wanted(const std::string& topic = "scan") { return context.topics().subscription_count(topic); }  // 이 App 의 것을 받는 구독
};
// 토픽마다 "App=마지막 글"
struct Screen {
  Context context;
  Node node;
  std::mutex mutex;
  std::map<std::string, std::string> last;
  std::map<std::string, int> count;
  explicit Screen(Context::Options options) : context(std::move(options)), node(context, "viz") {
    listen("scan", srf_engine::QOS_DEFAULT);
    listen("map", srf_engine::QOS_LATCHED);
  }
  void listen(const std::string& topic, srf_engine::QoS qos) {
    node.subscribe<String>(topic, [this, topic](const String& message) {
      std::lock_guard<std::mutex> lock(mutex);
      const auto key = topic + " " + net::message_origin().name;
      last[key] = message.data;
      ++count[key];
    }, qos);
  }
  ~Screen() { node.shutdown(); }
  std::string of(const std::string& key) {
    std::lock_guard<std::mutex> lock(mutex);
    return last[key];
  }
  int times(const std::string& key) {
    std::lock_guard<std::mutex> lock(mutex);
    return count[key];
  }
};
// 고르고 · 바꾸고 · 하나도 받지 않고 · 다시 모두. 그때마다 로봇 쪽에서 본 구독 수가 바뀐다
void choose_and_change(Screen& screen, Robot& pak, Robot& pa23) {
  pak.map("pak 1"), pa23.map("pa23 1");
  CHECK(eventually([&] { return pak.wanted() == 1 && pa23.wanted() == 1 && screen.of("map pak") == "pak 1" && screen.of("map pa23") == "pa23 1"; }));

  screen.node.receive_from({"pak"});
  CHECK(eventually([&] { return pak.wanted() == 1 && pa23.wanted() == 0 && pa23.wanted("map") == 0; }));
  pak.map("pak 2"), pa23.map("pa23 2");
  CHECK(eventually([&] { return pak.scan(), screen.of("map pak") == "pak 2" && screen.of("scan pak") == "scan"; }));
  for (int i = 0; i < 20; ++i) pa23.scan(), std::this_thread::sleep_for(5ms);
  CHECK(screen.of("map pa23") == "pa23 1" && screen.times("scan pa23") == 0);

  screen.node.receive_from({"pa23"}, {{"scan", net::AppFilter{}}});  // scan 은 모두에게서
  CHECK(eventually([&] { return screen.of("map pa23") == "pa23 2" && pak.wanted("map") == 0 && pak.wanted() == 1 && pa23.wanted() == 1; }));  // 고르지 않은 사이의 마지막 값이 온다

  screen.node.receive_from({"pa23"}, {{"scan", net::no_app()}});
  CHECK(eventually([&] { return pak.wanted() == 0 && pa23.wanted() == 0 && pa23.wanted("map") == 1; }));

  screen.node.receive_from({});
  CHECK(eventually([&] { return pak.wanted() == 1 && pa23.wanted() == 1 && pak.wanted("map") == 1; }));
  CHECK(eventually([&] { return pa23.scan(), screen.times("scan pa23") > 0; }));
}
}  // namespace

SRF_TEST(receive_from_stops_what_was_not_chosen_at_its_app) {
  Robot pak(app("pak", false)), pa23(app("pa23", false));
  auto options = app("screen", false);
  options.network.add_server("127.0.0.1", pak.port());
  options.network.add_server("127.0.0.1", pa23.port());
  Screen screen(options);
  choose_and_change(screen, pak, pa23);
}

SRF_TEST(receive_from_goes_through_a_relay) {
  Robot hub(app("hub", false));
  const auto behind = [&](const std::string& name) {
    auto options = app(name, false);
    options.network.add_server("127.0.0.1", hub.port());
    return options;
  };
  Robot pak(behind("pak")), pa23(behind("pa23"));
  Screen screen(behind("screen"));
  choose_and_change(screen, pak, pa23);
}

SRF_TEST(receive_from_goes_inside_a_session) {
  const auto door = [](const std::string& name) {
    auto options = app(name, true);
    options.network.clients = {{{"screen"}, {public_key("screen")}}};
    return options;
  };
  Robot pak(door("pak")), pa23(door("pa23"));
  auto options = app("screen", true);
  options.network.trust_known_apps = true;
  options.network.add_server("127.0.0.1", pak.port(), public_key("pak"));
  options.network.add_server("127.0.0.1", pa23.port(), public_key("pa23"));
  Screen screen(options);
  choose_and_change(screen, pak, pa23);
}

// 같은 App 안의 다른 구독이 모두를 받으면 그 App 은 계속 보낸다. 고른 노드의 구독만 거른다. 다시 고르면 이 App 에 남아 있던 값을 준다
SRF_TEST(receive_from_is_of_one_node) {
  Robot pak(app("pak", false)), pa23(app("pa23", false));
  auto options = app("screen", false);
  options.network.add_server("127.0.0.1", pak.port());
  options.network.add_server("127.0.0.1", pa23.port());
  Screen screen(options);
  screen.node.receive_from({"pak"});
  std::mutex mutex;
  std::string other;
  const auto all = screen.context.topics().subscribe<String>("map", [&](const String& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (net::message_origin().name == "pa23") other = message.data;
  }, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return pak.wanted("map") == 1 && pa23.wanted("map") == 1 && pa23.wanted() == 0; }));
  pa23.map("pa23");
  CHECK(eventually([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return other == "pa23";
  }));
  CHECK(screen.times("map pa23") == 0);
  screen.context.topics().publish("map", String{"mine"}, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return screen.of("map ") == "mine"; }));  // 이 App 안에서 낸 것은 늘 받는다
  screen.node.receive_from({"pa23"});
  CHECK(eventually([&] { return screen.of("map pa23") == "pa23"; }));
  CHECK_EQ(1, screen.times("map "));
  screen.listen("late", srf_engine::QOS_DEFAULT);  // 고른 뒤에 만든 구독도
  CHECK(eventually([&] { return pa23.wanted("late") == 1 && pak.wanted("late") == 0; }));
}

// 보낸 goal 의 결과는 지금 고른 App 이 아니어도 온다: 가던 중에 고름이 바뀌어도
SRF_TEST(receive_from_keeps_the_results_of_goals) {
  net::ActionCodec codec;
  codec.name = "work";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = [](const std::any& value) { const auto text = std::any_cast<String>(value).data; return std::vector<std::uint8_t>(text.begin(), text.end()); };
  codec.decode_goal = codec.decode_feedback = codec.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any { return String{std::string(data, data + size)}; };
  net::register_action_codec(std::move(codec));
  Robot pak(app("pak", false)), pa23(app("pa23", false));
  using Server = srf_engine::ActionServer<String, String, String>;
  std::atomic<bool> go{false};
  Server server(pa23.context, "work", [&](srf_engine::ServerGoalHandle<String, String>& goal) {
    while (!go.load()) std::this_thread::sleep_for(5ms);
    return goal.goal();
  });
  auto options = app("screen", false);
  options.network.add_server("127.0.0.1", pak.port());
  options.network.add_server("127.0.0.1", pa23.port());
  Screen screen(options);
  srf_engine::ActionClient<String, String, String> client(screen.node, "work");
  CHECK(eventually([&] { return screen.context.services().owners("work/send_goal").size() == 1; }));
  const auto before = client.send_goal(String{"1"});
  screen.node.receive_from({"pak"});
  CHECK(eventually([&] { return pa23.wanted() == 0; }));
  const auto after = client.send_goal(String{"2"});
  go = true;
  CHECK(before->result(5.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(after->result(5.0).status == srf_engine::GoalStatus::Succeeded);
}

// 내 목록 (clients) 에 없는 App 의 latched 는 남겨 두지 않는다: 뺐다가 다시 골라도 마지막 값이 와야 한다
SRF_TEST(receive_from_gets_a_value_again_that_was_not_kept) {
  const auto door = [](const std::string& name) {
    auto options = app(name, true);
    options.network.add_client("screen", public_key("screen"));
    return options;
  };
  Robot pak(door("pak")), pa23(door("pa23"));
  auto options = app("screen", true);  // trust_known_apps 는 끈 채
  options.network.add_server("127.0.0.1", pak.port(), public_key("pak"));
  options.network.add_server("127.0.0.1", pa23.port(), public_key("pa23"));
  Context context(options);
  Node node(context, "viz");
  std::atomic<int> got{0};
  node.subscribe<String>("map", [&](const String&) { ++got; }, srf_engine::QOS_LATCHED, net::AppFilter{"pak", "pa23"});
  pa23.map("pa23");
  CHECK(eventually([&] { return got == 1; }));
  node.receive_from({"pak"});
  CHECK(eventually([&] { return pa23.wanted("map") == 0; }));
  node.receive_from({"pa23"});
  CHECK(eventually([&] { return got == 2; }));
  node.shutdown();
}

// 구독할 때 적은 from 도 보내는 쪽에서 거른다
SRF_TEST(subscribe_from_stops_the_others_at_their_app) {
  Robot pak(app("pak", false)), pa23(app("pa23", false));
  auto options = app("screen", false);
  options.network.add_server("127.0.0.1", pak.port());
  options.network.add_server("127.0.0.1", pa23.port());
  Context screen(options);
  auto one = screen.topics().subscribe<String>("scan", [](const String&) {}, srf_engine::QOS_DEFAULT, net::AppFilter{"/pa.*k/"});
  CHECK(eventually([&] { return pak.wanted() == 1; }));
  CHECK_EQ(std::size_t{0}, pa23.wanted());
  auto two = screen.topics().subscribe<String>("scan", [](const String&) {}, srf_engine::QOS_DEFAULT, net::AppFilter{"pa23:lidar"});
  CHECK(eventually([&] { return pa23.wanted() == 1 && pak.wanted() == 1; }));
  one.cancel();
  CHECK(eventually([&] { return pa23.wanted() == 1 && pak.wanted() == 0; }));
}
