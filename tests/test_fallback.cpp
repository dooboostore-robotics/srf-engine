// 붙어 가는 서버의 자리: 서버가 안 되면 예비로, 붙은 App 에게 예비를 알려 주기, 중계를 켜고 끄기 (PeerFallback, PeerRelay)
#include <atomic>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>

#include "srf_engine/app.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"
#include "test_link.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::App;
using srf_engine::Json;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;

namespace {

PeerNetworkOptions options(const std::string& name, bool keyed = true) {
  PeerNetworkOptions out;
  out.name = name, out.host = "127.0.0.1", out.announce = false, out.security = keyed;
  if (!keyed) return out;
  out.secret_key = secret_key(name);
  for (const char* who : {"r1", "r2", "viz", "l1", "l2", "l3"}) {
    if (who == name) continue;
    out.add_client(who, public_key(who));
    out.add_app(who, public_key(who));
  }
  return out;
}
PeerNetworkOptions leader(const std::string& name, bool keyed = true) {
  auto out = options(name, keyed);
  out.relay.enabled = true;
  return out;
}
PeerServer known(const std::string& name, std::uint16_t port, bool connect = false, bool keyed = true) {
  PeerServer out("127.0.0.1:" + std::to_string(port), keyed ? public_key(name) : "");
  out.name = name, out.connect = connect;
  return out;
}
PeerFallback to(std::vector<std::string> servers, double silent = 1.0) {
  PeerFallback out;
  out.servers = std::move(servers), out.when.leave.silent = silent;
  return out;
}
std::uint16_t port(App& app) { return app.context().peer_network()->port(); }
std::multiset<std::string> attached(App& app) {
  std::multiset<std::string> out;
  for (const auto& peer : app.context().peer_network()->peers()) out.insert(peer.name);
  return out;
}
Json about(App& app) { return *Json::parse(app.context().services().call<Empty, String>("srf/apps/" + app_tag("", app.context().id(), 16).substr(1), {}).data); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 10000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return done();
}
using Names = std::multiset<std::string>;

// "said" 를 내고 받는다
struct Talker {
  App app;
  std::atomic<int> got{0};
  srf_engine::Subscription<String> heard;
  explicit Talker(const PeerNetworkOptions& given) : app(nullptr, given), heard(app.context().topics().subscribe<String>("said", [this](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL)) {}
  void say() { app.context().topics().publish("said", String{"x"}, srf_engine::QOS_KEEP_ALL); }
};
bool reaches(Talker& from, Talker& to, std::chrono::milliseconds limit = 10000ms) {
  const int before = to.got;
  return eventually([&] { from.say(); return to.got > before; }, limit);
}
template <class F>
bool throws(F what) {
  try { what(); } catch (const std::exception&) { return true; }
  return false;
}

}  // namespace

// 서버가 꺼지거나 (끊긴다) 전원이 나가면 (끊긴 줄도 모른다) 둘 다 예비에서 다시 만난다. 처음 서버가 돌아와도 그대로 있다
SRF_TEST(fallback_takes_the_place_of_a_dead_server_and_stays) {
  for (const bool keyed : {false, true})
    for (const bool frozen : {false, true}) {
      auto l1 = std::make_unique<App>(nullptr, leader("l1", keyed));
      App l2(nullptr, leader("l2", keyed));
      SlowLink link(port(*l1), 1'000'000'000);
      const auto given = [&](const std::string& name) {
        auto out = options(name, keyed);
        out.servers = {known("l1", link.port, true, keyed), known("l2", port(l2), false, keyed)};
        out.servers[0].fallback = to({"l2"});
        return out;
      };
      Talker r1(given("r1")), viz(given("viz"));
      CHECK(reaches(r1, viz) && attached(l2).empty());
      if (frozen) link.hold = true;
      else l1.reset(), link.refuse = true, link.cut();
      CHECK(eventually([&] { return attached(l2) == Names{"r1", "viz"}; }));
      CHECK(reaches(r1, viz));
      const auto place = about(r1.app)["servers"].as_array().front();
      CHECK(place["name"].as_string() == "l1" && place["at"].as_string() == "127.0.0.1:" + std::to_string(port(l2)));
      if (frozen) link.hold = false;
      else l1 = std::make_unique<App>(nullptr, leader("l1", keyed)), link.refuse = false;
      std::this_thread::sleep_for(2500ms);
      CHECK(attached(l2) == (Names{"r1", "viz"}) && attached(r1.app) == Names{"l2"});
    }
}

// 제자리로: 원래 서버가 after 초 내내 살아 있으면. 살아 있는 척만 하면 (문은 열리는데 답이 없다) 그대로. 시키면 바로
SRF_TEST(fallback_returns_when_the_first_server_is_back) {
  auto l1 = std::make_unique<App>(nullptr, leader("l1"));
  auto again = leader("l1");
  again.port = port(*l1);
  App l2(nullptr, leader("l2"));
  auto lead = to({"l2"});
  lead.when.return_after = 3.0;
  const auto given = [&](const std::string& name, const PeerFallback& fallback) {
    auto out = options(name);
    out.servers = {known("l1", again.port, true), known("l2", port(l2))};
    out.servers[0].fallback = fallback;
    return out;
  };
  Talker r1(given("r1", lead)), viz(given("viz", to({"l2"})));
  auto& stays = *viz.app.context().peer_network();
  CHECK(reaches(r1, viz) && throws([&] { stays.return_server("l1"); }));  // 이미 제자리
  l1.reset();
  CHECK(eventually([&] { return attached(l2) == Names{"r1", "viz"}; }));
  CHECK(throws([&] { stays.return_server("l1"); }) && attached(viz.app) == Names{"l2"});  // 아직 없다
  {
    auto other = leader("l3");  // 그 자리에 다른 App 이 있다: 문은 열리지만 열쇠가 다르다
    other.port = again.port;
    App wrong(nullptr, other);
    std::this_thread::sleep_for(6s);
    CHECK(attached(l2) == (Names{"r1", "viz"}));
  }
  const auto up = std::chrono::steady_clock::now();  // 켜기 앞에서 잰다: 문은 App 이 다 만들어지기 전에 열린다
  l1 = std::make_unique<App>(nullptr, again);
  CHECK(eventually([&] { return attached(*l1) == Names{"r1"}; }));
  CHECK(std::chrono::steady_clock::now() - up > 2500ms);  // 살아나자마자 가지 않는다
  CHECK(eventually([&] { return attached(l2) == Names{"viz"}; }));
  std::this_thread::sleep_for(2s);
  CHECK(attached(l2) == Names{"viz"});  // return 을 안 적은 것은 머문다
  stays.return_server("l1");
  CHECK(attached(*l1) == (Names{"r1", "viz"}) && reaches(r1, viz) && eventually([&] { return attached(l2).empty(); }));
}

// 처음부터 꺼져 있어도 예비로. 예비도 죽으면 한 바퀴 돌아 처음 서버로
SRF_TEST(fallback_goes_round_the_list) {
  std::uint16_t dead = 0;
  { App gone(nullptr, leader("l1")); dead = port(gone); }
  auto l3 = std::make_unique<App>(nullptr, leader("l3"));
  auto given = options("r1");
  given.servers = {known("l1", dead, true), known("l2", dead), known("l3", port(*l3))};
  given.servers[1].address = "localhost:" + std::to_string(dead);
  given.servers[0].fallback = to({"l2", "l3"});
  App r1(nullptr, given);
  CHECK(eventually([&] { return attached(*l3) == Names{"r1"}; }));
  auto back = leader("l1");
  back.port = dead;
  App l1(nullptr, back);
  l3.reset();
  CHECK(eventually([&] { return attached(l1) == Names{"r1"}; }));
}

// 한 예비에 when.next 만큼 붙어 보고 다음으로: 늦게 뜨는 l2 를 길게 기다리면 l2, 짧으면 l3
SRF_TEST(fallback_tries_one_server_for_a_while_before_the_next) {
  for (const double patience : {1.0, 8.0}) {
    std::uint16_t dead = 0, late = 0;
    { App one(nullptr, leader("l1")), two(nullptr, leader("l2")); dead = port(one), late = port(two); }
    App l3(nullptr, leader("l3"));
    auto given = options("r1");
    given.servers = {known("l1", dead, true), known("l2", late), known("l3", port(l3))};
    given.servers[0].fallback = to({"l2", "l3"});
    given.servers[0].fallback->when.next = patience;
    App r1(nullptr, given);
    std::this_thread::sleep_for(6s);  // 1 (silent) + 1 까지 + 1 까지 (흩는 시간) + next
    auto slow = leader("l2");
    slow.port = late;
    App l2(nullptr, slow);
    CHECK(eventually([&] { return attached(r1) == Names{patience > 5.0 ? "l2" : "l3"}; }));
    std::this_thread::sleep_for(1s);
    CHECK_EQ(patience > 5.0, attached(l3).empty());
  }
}

// 다른 자리의 연결은 건드리지 않고, 이미 붙은 서버로 두 번 붙지 않는다
SRF_TEST(fallback_moves_one_place_only) {
  auto l1 = std::make_unique<App>(nullptr, leader("l1"));
  App l2(nullptr, leader("l2")), l3(nullptr, leader("l3"));
  auto given = options("r1");
  given.servers = {known("l1", port(*l1), true), known("l2", port(l2), true), known("l3", port(l3))};
  given.servers[0].fallback = to({"l2", "l3"});
  App r1(nullptr, given);
  CHECK(eventually([&] { return attached(r1) == Names{"l1", "l2"}; }));
  l1.reset();
  CHECK(eventually([&] { return attached(r1) == Names{"l2", "l3"}; }));
  CHECK(attached(l2) == Names{"r1"});
}

// 느리면: 예비가 정말 빠를 때만 옮긴다. 잠깐 느린 것은 견딘다. 옮길 때 잃지도 두 번 오지도 않는다
SRF_TEST(fallback_leaves_a_slow_server_only_for_a_faster_one) {
  App l1(nullptr, leader("l1")), l2(nullptr, leader("l2"));
  SlowLink first(port(l1), 1'000'000'000), second(port(l2), 1'000'000'000);
  auto given = options("r1");
  given.servers = {known("l1", first.port, true), known("l2", second.port)};
  given.servers[0].fallback = to({"l2"}, 5.0);
  given.servers[0].fallback->when.leave.slow = PeerFallback::When::Leave::Slow{0.05, 2.0};
  Talker r1(given);
  auto also = options("viz");
  also.servers = {known("l1", port(l1), true), known("l2", port(l2), true)};
  Talker viz(also);
  CHECK(reaches(r1, viz));
  second.delay_ms = 100, first.delay_ms = 100;  // 둘 다 느리다
  std::this_thread::sleep_for(8s);
  CHECK(attached(r1.app) == Names{"l1"});
  first.delay_ms = 0;  // 잠깐이었다
  std::this_thread::sleep_for(3s);
  second.delay_ms = 0;
  CHECK(attached(r1.app) == Names{"l1"});
  first.delay_ms = 100;
  const int before = viz.got;
  int said = 0;
  CHECK(eventually([&] { r1.say(), ++said; return attached(r1.app) == Names{"l2"}; }, 20s));
  CHECK(eventually([&] { return viz.got == before + said; }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(before + said, viz.got.load());
}

// 조장이 자기 자리의 예비를 붙은 App 들에게: 주소와 열쇠까지 (로봇은 l2 를 몰랐다). 로봇의 것보다 먼저. 켜진 채로 바꾼 것도 간다
SRF_TEST(a_leader_hands_its_fallback_to_the_attached_apps) {
  App l2(nullptr, leader("l2")), l3(nullptr, leader("l3"));
  auto given = leader("l1");
  given.servers = {known("l2", port(l2)), known("l3", port(l3))};
  given.fallback = to({"l2"});
  given.fallback->when.return_after = 5.0;
  auto l1 = std::make_unique<App>(nullptr, given);
  auto robot = options("r1"), own = options("r2");
  robot.servers = {known("l1", port(*l1), true)};
  own.servers = {known("l1", port(*l1), true), known("l2", port(l2))};
  own.servers[0].fallback = to({"l2"});
  App r1(nullptr, robot), r2(nullptr, own);
  const auto told = [&](App& app, App& where) {
    const auto fallback = about(app)["servers"].as_array().front()["fallback"];
    return fallback["handed"].as_bool() && fallback["servers"].as_array().size() == 1 && fallback["servers"].as_array()[0].as_string() == "127.0.0.1:" + std::to_string(port(where));
  };
  CHECK(eventually([&] { return told(r1, l2) && told(r2, l2); }));
  CHECK(about(r1)["servers"].as_array().front()["fallback"]["when"]["return"].as_double() == 5.0);
  l1->context().peer_network()->set_fallback("", to({"l3"}));
  CHECK(eventually([&] { return told(r1, l3) && told(r2, l3); }));
  l1.reset();
  CHECK(eventually([&] { return attached(l3) == Names{"r1", "r2"}; }));
  CHECK(attached(l2).empty());
}

// 조장 둘이 서로를 예비로 알린다: l1 은 l2 에게서 저 자신을 받는다. 저에게 붙으려 하지 않는다
SRF_TEST(a_leader_does_not_take_itself_as_a_fallback) {
  auto first = std::make_unique<App>(nullptr, leader("l1"));
  auto l1 = leader("l1"), l2 = leader("l2");
  l1.port = port(*first);
  first.reset();
  l2.servers = {known("l1", l1.port)}, l2.fallback = to({"l1"});
  App second(nullptr, l2);
  l1.servers = {known("l2", port(second), true)};
  App again(nullptr, l1);
  const auto fallback = [&] { return about(again)["servers"].as_array().front()["fallback"]; };
  CHECK(eventually([&] { return attached(second) == Names{"l1"}; }));
  std::this_thread::sleep_for(500ms);
  CHECK(fallback()["servers"].as_array().empty());
}

SRF_TEST(a_fallback_is_not_handed_out_without_security) {
  App l2(nullptr, leader("l2", false));
  auto given = leader("l1", false);
  given.servers = {known("l2", port(l2), false, false)};
  given.fallback = to({"l2"});
  auto l1 = std::make_unique<App>(nullptr, given);
  auto robot = options("r1", false);
  robot.servers = {known("l1", port(*l1), true, false)};
  App r1(nullptr, robot);
  CHECK(eventually([&] { return attached(*l1) == Names{"r1"}; }));
  CHECK(throws([&] { l1->context().peer_network()->set_fallback("", to({"l2"})); }));
  l1.reset();
  std::this_thread::sleep_for(3s);
  CHECK(attached(l2).empty());
}

// 켜진 채로: 중계를 켜고 끄고 거른다. 서버 자리로 거른 것은 예비로 옮겨도 이어진다
SRF_TEST(relay_is_switched_and_filtered_while_running) {
  App l2(nullptr, leader("l2"));
  auto l1 = std::make_unique<App>(nullptr, leader("l1"));
  auto middle_options = options("l3");  // 로봇들의 조장이면서 l1 에 붙었다
  middle_options.servers = {known("l1", port(*l1), true), known("l2", port(l2))};
  middle_options.servers[0].fallback = to({"l2"});
  App middle(nullptr, middle_options);
  auto& network = *middle.context().peer_network();
  const auto under = [&](const std::string& name) {
    auto out = options(name);
    out.servers = {known("l3", port(middle), true)};
    return out;
  };
  Talker r1(under("r1")), r2(under("r2"));
  auto far = options("viz");
  far.servers = {known("l1", port(*l1), true), known("l2", port(l2), true)};
  Talker viz(far);
  CHECK(eventually([&] { return attached(middle) == Names{"l1", "r1", "r2"} && attached(viz.app).size() == 2; }));
  CHECK(!reaches(r1, r2, 1s) && !reaches(r1, viz, 1s));
  PeerRelay relay;
  relay.enabled = true;
  network.set_relay(relay);
  CHECK(reaches(r1, r2) && reaches(r1, viz));
  relay.filter.apps = {"viz"};
  network.set_relay(relay);
  CHECK(reaches(r1, viz));
  std::this_thread::sleep_for(300ms);
  CHECK(!reaches(r1, r2, 1s));
  CHECK(throws([&] { auto wrong = relay; wrong.filter.servers = {"nobody"}; network.set_relay(wrong); }));
  relay.enabled = false;
  network.set_relay(relay);
  std::this_thread::sleep_for(300ms);
  CHECK(!reaches(r1, viz, 1s));
  CHECK(!about(middle)["relay"]["enabled"].as_bool(true));
}

SRF_TEST(relay_filter_servers_follows_the_place) {
  for (const bool all : {false, true}) {
    Talker l2(leader("l2"));
    auto l1 = std::make_unique<Talker>(leader("l1"));
    auto middle_options = leader("l3");
    middle_options.servers = {known("l1", port(l1->app), true), known("l2", port(l2.app))};
    middle_options.servers[0].fallback = to({"l2"});
    middle_options.relay.filter.all_servers = all;
    if (!all) middle_options.relay.filter.servers = {"l1"};
    App middle(nullptr, middle_options);
    const auto under = [&](const std::string& name) {
      auto out = options(name);
      out.servers = {known("l3", port(middle), true)};
      return out;
    };
    Talker r1(under("r1")), r2(under("r2"));
    CHECK(reaches(r1, *l1) && !reaches(r1, r2, 1s));
    l1.reset();
    CHECK(eventually([&] { return attached(l2.app) == Names{"l3"}; }));
    CHECK(reaches(r1, l2));
    CHECK(reaches(l2, r1));
    std::this_thread::sleep_for(300ms);  // l2 가 낸 것은 r2 에게도 간다: 다 온 뒤에
    CHECK(!reaches(r1, r2, 1s));
  }
}

// 이름으로: 아는 서버에 붙고 떨어지고, 잘못된 것은 거절한다
SRF_TEST(servers_are_called_by_name) {
  App l1(nullptr, leader("l1")), l2(nullptr, leader("l2"));
  auto given = options("r1");
  given.servers = {known("l1", port(l1)), known("l2", port(l2))};
  Talker r1(given);
  auto pc_options = options("viz");
  pc_options.servers = {known("r1", port(r1.app), true)};
  App pc(nullptr, pc_options);
  auto& network = *r1.app.context().peer_network();
  std::this_thread::sleep_for(500ms);
  CHECK(attached(l1).empty() && attached(l2).empty());  // connect 가 없으면 붙지 않는다
  network.connect_server("l1");
  CHECK(attached(l1) == Names{"r1"} && throws([&] { network.connect_server("l1"); }) && throws([&] { network.connect_server("nobody"); }));
  using namespace srf_engine::msgs;
  const auto fallback = [&](FallbackRequest request) { return pc.context().services().call<FallbackRequest, TriggerResponse>("app/set_fallback", request, app_named("r1")); };
  CHECK(eventually([&] { try { return fallback({"l1", {"l2"}, 2.0, 0.2, 10.0}).success; } catch (const std::exception&) { return false; } }));
  const auto now = about(r1.app)["servers"].as_array().front()["fallback"];
  CHECK(now["servers"].as_array().size() == 1 && now["when"]["leave"]["silent"].as_double() == 2.0 && now["when"]["leave"]["slow"]["over"].as_double() == 0.2 && now["when"]["leave"]["slow"]["for"].as_double() == 10.0);
  CHECK(!fallback({"l1", {"nobody"}}).success && !fallback({"l1", {"l1"}}).success && !fallback({"l1", {"l2"}, 0.1}).success && !fallback({"l1", {"l2"}, 3.0, 0.2, 0.0}).success);
  CHECK(throws([&] { network.remove_server("l2"); }));  // 예비로 쓰는 중
  CHECK(fallback({"l1", {}}).success && about(r1.app)["servers"].as_array().front()["fallback"].is_null());
  network.remove_server("l2");
  const auto relay = pc.context().services().call<RelayRequest, TriggerResponse>("app/set_relay", {true, {"viz"}, {"l1"}, false}, app_named("r1"));
  CHECK(relay.success && about(r1.app)["relay"]["enabled"].as_bool() && about(r1.app)["relay"]["filter"]["servers"].as_array().size() == 1);
  network.disconnect_server("l1");
  CHECK(eventually([&] { return attached(l1).empty(); }) && about(r1.app)["servers"].as_array().size() == 1);
  network.connect_server("l1");
  CHECK(attached(l1) == Names{"r1"});
}

SRF_TEST(wrong_fallbacks_stop_the_app) {
  for (const auto& wrong : {to({}), to({"nobody"}), to({"l1"}), to({"l2"}, 0.0)}) {
    auto given = options("r1");
    given.servers = {known("l1", 9, true), known("l2", 9)};
    given.servers[0].fallback = wrong;
    CHECK(throws([&] { App app(nullptr, given); }));
  }
}
