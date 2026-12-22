// App 을 고르는 글 (이름 · 이름#id · #id) 과 relay · relay_filter: 누구 사이에 무엇을 넘기나
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;
namespace net = srf_engine::net;

namespace {
Context::Options node(const std::string& name, const std::vector<std::uint16_t>& servers = {}) {
  Context::Options options;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.rpc_timeout_sec = 2.0;
  for (const auto port : servers) options.network.add_server("127.0.0.1", port);
  return options;
}
Context::Options router(std::vector<std::string> filter, const std::vector<std::uint16_t>& servers = {}, bool relay = true) {
  auto options = node("router", servers);
  options.network.relay = relay;
  options.network.relay_filter = std::move(filter);
  return options;
}
std::uint16_t port(Context& context) { return context.peer_network()->port(); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return done();
}
template <class F>
bool throws(F call) {
  try {
    call();
  } catch (const std::exception&) {
    return true;
  }
  return false;
}
bool serves(Context& context, const std::string& name) {
  const auto names = context.peer_network()->remote_services();
  return std::find(names.begin(), names.end(), name) != names.end();
}
std::string info_service(const Context& context) { return "srf/apps/" + net::app_tag("", context.id(), 16).substr(1); }
// 로봇 흉내: cmd_vel 을 내고 받고, cmd_vel_teleop 을 받고, 서비스와 지도 (latched)
struct Robot {
  Context context;
  std::string name;
  std::atomic<int> teleop{0}, other_cmd_vel{0}, other_map{0};
  std::vector<srf_engine::Subscription<String>> subscriptions;
  srf_engine::ServiceServer who;
  Robot(const std::string& robot, const std::vector<std::uint16_t>& servers)
      : context(node(robot, servers)), name(robot), who(context.services().create_service<String, String>(robot + "/who", [robot](const String&) { return String{robot}; })) {
    subscriptions.push_back(context.topics().subscribe<String>("cmd_vel_teleop", [this](const String&) { ++teleop; }, srf_engine::QOS_KEEP_ALL));
    subscriptions.push_back(context.topics().subscribe<String>("cmd_vel", [this](const String& message) { other_cmd_vel += message.data != name; }, srf_engine::QOS_KEEP_ALL));
    subscriptions.push_back(context.topics().subscribe<String>("map", [this](const String& message) { other_map += message.data != name; }, srf_engine::QOS_LATCHED));
    context.topics().publish("map", String{name}, srf_engine::QOS_LATCHED);
  }
  void drive() { context.topics().publish("cmd_vel", String{name}, srf_engine::QOS_KEEP_ALL); }
};
// viz 흉내: 모든 cmd_vel · 지도를 받는다
struct Viz {
  Context context;
  std::atomic<int> pak{0}, pa23{0}, maps{0};
  std::vector<srf_engine::Subscription<String>> subscriptions;
  explicit Viz(const std::vector<std::uint16_t>& servers) : context(node("viz", servers)) {
    subscriptions.push_back(context.topics().subscribe<String>("cmd_vel", [this](const String& message) { ++(message.data == "pak" ? pak : pa23); }, srf_engine::QOS_KEEP_ALL));
    subscriptions.push_back(context.topics().subscribe<String>("map", [this](const String&) { ++maps; }, srf_engine::QOS_LATCHED));
  }
  void teleop(const net::AppFilter& to) {
    const net::detail::PublishTargetScope scope(to);
    context.topics().publish("cmd_vel_teleop", String{"go"}, srf_engine::QOS_KEEP_ALL);
  }
  std::string call(const std::string& service) { return context.services().call<String, String>(service, {}).data; }
};
}  // namespace

SRF_TEST(app_select_reads_and_writes_one_form) {
  const std::uint64_t id = 0xe2a6431122334455ULL;
  CHECK(net::parse_app("pak").name == "pak" && net::parse_app("pak").id_digits == 0);
  const auto both = net::parse_app("pak#e2a643");
  CHECK(both.name == "pak" && both.id_digits == 6);
  net::detail::remember_app(id, "pak");
  CHECK(both.matches(id) && !both.matches(id ^ (1ULL << 40)));
  CHECK(net::parse_app("#e2a643").matches(id));
  CHECK(!net::parse_app("pa23#e2a643").matches(id));  // 이름 · id 둘 다 맞아야 한다
  CHECK_EQ(std::string("pak#e2a643"), net::to_string(both));
  CHECK_EQ(std::string("pak#e2a643"), net::app_tag("pak", id));
  CHECK_EQ(std::string("pak#e2a6431122334455"), net::app_tag("pak", id, 16));
  CHECK_EQ(std::string("pak"), net::app_tag("pak", 0));
  CHECK(net::parse_app(net::app_tag("pak", id, 16)).id == id);
  for (const char* bad : {"", "#", "pak#", "pak#e2a64", "#xyzxyz", "pak#e2a643#1", "#e2a64311223344556"}) CHECK(throws([&] { (void)net::parse_app(bad); }));
  // 아는 App 과 앞자리가 겹치면 겹치지 않을 만큼 길게 · 명령은 후보를 알리고 거절한다
  const std::uint64_t twin = 0xe2a6432000000000ULL;
  net::detail::remember_app(twin, "pak");
  CHECK_EQ(std::string("pak#e2a6431"), net::app_tag("pak", id));
  CHECK_EQ(std::string("pak#e2a6432"), net::app_tag("pak", twin));
  std::string reason;
  try {
    net::detail::refuse_ambiguous(both, {id, twin});
  } catch (const std::invalid_argument& error) {
    reason = error.what();
  }
  CHECK(reason.find("pak#e2a6431") != std::string::npos && reason.find("pak#e2a6432") != std::string::npos);
  net::detail::refuse_ambiguous(net::parse_app("pak"), {id, twin});  // 이름만 = 그 이름 모두
  CHECK(throws([] { Context context(node("pa#k")); }));
  CHECK(throws([] { Context context(router({"viz", "#12"})); }));  // 잘못 적은 relay_filter 는 뜰 때 알린다
  CHECK(!net::parse_app("/pa.*/").matches(id) && net::parse_app("/pa.*/").name == "/pa.*/");  // regex 는 relay_filter 에만: 토큰 · to · from 에서는 그냥 이름이다
}

SRF_TEST(relay_filter_says_which_regex_is_wrong) {
  for (const std::string bad : {"//", "/[/", "/(viz/", "/*/", "/(a)\\1/"}) {
    std::string reason;
    try {
      Context context(router({"viz", bad}));
    } catch (const std::invalid_argument& error) {
      reason = error.what();
    }
    CHECK(reason.find("'" + bad + "'") != std::string::npos);
  }
  Context context(router({"/", "/robot1", "robot/", "/a{1,3}/"}));  // 앞뒤가 모두 / 일 때만 regex 다
}

SRF_TEST(relay_filter_regex_fits_the_whole_name) {
  Context hub(router({"ctl", "/robot.*/"}));
  const auto at = port(hub);
  Robot robot("robot1", {at}), ctl("ctl", {at}), other("my-robot1", {at});  // 일부만 맞는 이름은 막힌다
  Viz viz({at});
  CHECK(eventually([&] { return serves(viz.context, "robot1/who") && serves(viz.context, "ctl/who") && serves(viz.context, info_service(other.context)) && viz.maps == 2; }));
  CHECK_EQ(std::string("robot1"), viz.call("robot1/who"));
  CHECK(eventually([&] { viz.teleop({}); std::this_thread::sleep_for(20ms); return robot.teleop > 0 && ctl.teleop > 0; }));
  Robot late("robot2", {at});  // 나중에 붙은 App 도
  CHECK(eventually([&] { return viz.maps == 3 && serves(viz.context, "robot2/who"); }));
  std::this_thread::sleep_for(300ms);
  CHECK(other.teleop == 0 && viz.maps == 3 && !serves(viz.context, "my-robot1/who"));
  CHECK(throws([&] { (void)viz.call("my-robot1/who"); }));
  const auto info = srf_engine::Json::parse(viz.context.services().call<Empty, String>(info_service(hub), {}).data);
  CHECK(info && (*info)["relay_filter"].as_array().size() == 2 && (*info)["relay_filter"].as_array()[1].as_string() == "/robot.*/");
}

SRF_TEST(relay_filter_regex_does_not_hang_on_a_long_name) {
  Context hub(router({"/(a+)+b/", "/c+/"}));
  const auto at = port(hub);
  Robot slow(std::string(200, 'a'), {at}), longer(std::string(300, 'c'), {at}), fits("ccc", {at});
  Viz viz({at});
  CHECK(eventually([&] { return viz.maps == 1 && serves(viz.context, "ccc/who") && serves(viz.context, info_service(slow.context)) && serves(viz.context, info_service(longer.context)); }));
  std::this_thread::sleep_for(200ms);
  CHECK(viz.maps == 1 && !serves(viz.context, slow.name + "/who") && !serves(viz.context, longer.name + "/who"));
}

SRF_TEST(app_select_name_means_all_and_id_means_one) {
  Context hub(router({}));
  auto first = std::make_unique<Robot>("twin", std::vector{port(hub)});
  Robot second("twin", {port(hub)});
  Viz viz({port(hub)});
  // hub 너머의 App 도 이름 · id 로 고른다. 둘에게 한꺼번에 보내도 (같은 중계 App 을 거친다) 하나가 중복으로 버려지지 않는다
  CHECK(eventually([&] { viz.teleop(net::parse_app("twin")); std::this_thread::sleep_for(20ms); return first->teleop > 0 && second.teleop > 0; }));
  std::this_thread::sleep_for(200ms);
  first->teleop = second.teleop = 0;
  for (int i = 0; i < 5; ++i) viz.teleop(net::parse_app("twin"));
  CHECK(eventually([&] { return first->teleop == 5 && second.teleop == 5; }));
  const std::string tag = net::app_tag("twin", first->context.id());
  for (int i = 0; i < 5; ++i) viz.teleop(net::parse_app(tag));
  CHECK(eventually([&] { return first->teleop == 10; }));
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(5, second.teleop.load());
  CHECK_EQ(std::string("twin"), (viz.context.services().call<String, String>("twin/who", {}, net::parse_app(tag)).data));
  // 다시 켜면 id 가 바뀌어 적어 둔 것은 맞지 않는다 (다른 App 에게 가지 않는다)
  first.reset();
  first = std::make_unique<Robot>("twin", std::vector{port(hub)});
  CHECK(eventually([&] { return serves(viz.context, info_service(first->context)); }));
  viz.teleop(net::parse_app(tag));
  CHECK(throws([&] { (void)viz.context.services().call<String, String>("twin/who", {}, net::parse_app(tag)); }));
  std::this_thread::sleep_for(200ms);
  CHECK(first->teleop == 0 && second.teleop == 5);
}

SRF_TEST(relay_filter_joins_robots_only_with_the_listed_app) {
  auto hub = std::make_unique<Context>(router({"viz"}));
  const auto at = port(*hub);
  Robot pak("pak", {at}), pa23("pa23", {at});
  Viz viz({at}), second({at});  // 이름이 같은 viz 둘
  const auto both_seen = [&] { return viz.pak > 0 && viz.pa23 > 0 && second.pak > 0 && second.pa23 > 0; };
  CHECK(eventually([&] { pak.drive(); pa23.drive(); std::this_thread::sleep_for(20ms); return both_seen(); }));
  CHECK(eventually([&] { return viz.maps >= 2 && second.maps >= 2; }));  // latched 도
  // viz 가 고른 로봇에게만
  CHECK(eventually([&] { viz.teleop(net::parse_app("pak")); std::this_thread::sleep_for(20ms); return pak.teleop > 0; }));
  CHECK_EQ(0, pa23.teleop.load());
  // 서비스: viz → 로봇은 되고, 로봇 → 로봇은 없는 것과 같다
  CHECK(eventually([&] { return serves(viz.context, "pak/who") && serves(second.context, "pa23/who"); }));
  CHECK_EQ(std::string("pak"), viz.call("pak/who"));
  CHECK_EQ(std::string("pa23"), second.call("pa23/who"));
  CHECK(!serves(pak.context, "pa23/who"));
  CHECK(throws([&] { (void)pak.context.services().call<String, String>("pa23/who", {}); }));
  // App 을 알아보는 정보는 로봇끼리도 보인다
  CHECK(eventually([&] { return serves(pak.context, info_service(pa23.context)); }));
  // 나중에 붙은 로봇도 저절로 막힌다
  Robot third("third", {at});
  CHECK(eventually([&] { third.drive(); std::this_thread::sleep_for(20ms); return serves(viz.context, "third/who"); }));
  std::this_thread::sleep_for(300ms);
  for (const Robot* robot : {&pak, &pa23, &third}) CHECK(robot->other_cmd_vel == 0 && robot->other_map == 0);
  // 중계 App 이 꺼졌다 켜져도 다시 붙어 같은 규칙으로 돈다
  hub.reset();
  CHECK(eventually([&] { return !serves(viz.context, "pak/who"); }));
  auto again = router({"viz"});
  again.network.port = at;
  hub = std::make_unique<Context>(again);
  viz.pak = viz.pa23 = 0;
  const int before = pak.teleop;
  CHECK(eventually([&] { pak.drive(); pa23.drive(); viz.teleop(net::parse_app("pak")); std::this_thread::sleep_for(20ms); return viz.pak > 0 && viz.pa23 > 0 && pak.teleop > before; }, 15000ms));
  std::this_thread::sleep_for(300ms);
  CHECK(pak.other_cmd_vel == 0 && pa23.other_cmd_vel == 0 && pa23.teleop == 0);
  // 소개에 규칙이 나온다
  const auto info = srf_engine::Json::parse(viz.context.services().call<Empty, String>(info_service(*hub), {}).data);
  CHECK(info && (*info)["relay"].as_bool() && (*info)["relay_filter"].as_array().size() == 1);
}

SRF_TEST(relay_filter_looks_at_the_far_ends_through_two_routers) {
  Context near(router({"viz"}));
  Context far(router({"viz"}, {port(near)}));
  Robot pak("pak", {port(far)}), pa23("pa23", {port(near)});
  Viz viz({port(near)});
  CHECK(eventually([&] { pak.drive(); pa23.drive(); viz.teleop(net::parse_app("pak")); std::this_thread::sleep_for(20ms); return viz.pak > 0 && viz.pa23 > 0 && pak.teleop > 0; }));
  CHECK(eventually([&] { return serves(viz.context, "pak/who"); }));
  CHECK_EQ(std::string("pak"), viz.call("pak/who"));
  std::this_thread::sleep_for(300ms);
  CHECK(pak.other_cmd_vel == 0 && pa23.other_cmd_vel == 0 && pa23.teleop == 0 && !serves(pak.context, "pa23/who"));
}

SRF_TEST(relay_off_passes_only_what_tells_apps_apart) {
  Context hub(router({}, {}, false));
  Robot pak("pak", {port(hub)}), pa23("pa23", {port(hub)});
  std::atomic<bool> heard{false};
  auto apps = pak.context.topics().subscribe<String>("srf/apps", [&](const String& message) { heard = heard || message.data.find("\"pa23\"") != std::string::npos; });
  CHECK(eventually([&] { return serves(pak.context, info_service(pa23.context)) && heard; }));
  const auto info = srf_engine::Json::parse(pak.context.services().call<Empty, String>(info_service(pa23.context), {}).data);
  CHECK(info && (*info)["app"].as_string() == "pa23");
  for (int i = 0; i < 20; ++i) pa23.drive(), std::this_thread::sleep_for(20ms);
  CHECK(pak.other_cmd_vel == 0 && pak.other_map == 0 && !serves(pak.context, "pa23/who"));
  // 가운데 App 자신과는 된다
  std::atomic<int> got{0};
  auto own = hub.topics().subscribe<String>("cmd_vel", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { pa23.drive(); std::this_thread::sleep_for(20ms); return got > 0; }));
}

SRF_TEST(topics_made_after_attaching_are_known_beyond_a_relay) {
  Context hub(router({"viz"}));
  Context far(node("far", {port(hub)})), viz(node("viz", {port(hub)}));
  CHECK(eventually([&] { return serves(viz, info_service(far)); }));
  std::this_thread::sleep_for(200ms);
  far.topics().publish("made_later", String{"x"});
  CHECK(eventually([&] { return viz.peer_network()->remote_topics().count("made_later") == 1; }));
}

SRF_TEST(service_handler_sees_the_app_that_called_through_a_relay) {
  Context hub(router({}));
  Context server(node("server", {port(hub)})), client(node("client", {port(hub)}));
  std::atomic<std::uint64_t> caller{0};
  auto service = server.services().create_service<String, String>("whoami", [&](const String&) { caller = net::message_origin().id; return String{}; });
  CHECK(eventually([&] { return serves(client, "whoami"); }));
  (void)client.services().call<String, String>("whoami", {});
  CHECK_EQ(client.id(), caller.load());
}
