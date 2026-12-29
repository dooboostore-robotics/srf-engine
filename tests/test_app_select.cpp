// App 을 고르는 글 (이름 · 이름#id · #id) 과 relay: 누구 사이에 무엇을 넘기나
#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/rpc.hpp"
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
  options.network.security = false;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.rpc_timeout_sec = 2.0;
  for (const auto port : servers) options.network.add_server("127.0.0.1", port);
  return options;
}
Context::Options router(std::vector<std::string> filter, const std::vector<std::uint16_t>& servers = {}, bool relay = true) {
  auto options = node("router", servers);
  options.network.relay.enabled = relay;
  options.network.relay.filter.apps = std::move(filter);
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
  const auto both = net::parse_app("pak#e2a643");
  net::detail::remember_app(id, "pak");
  CHECK(both.matches(id) && !both.matches(id ^ (1ULL << 40)));
  CHECK(net::parse_app("#e2a643").matches(id));
  CHECK(!net::parse_app("pa23#e2a643").matches(id));  // 이름 · id 둘 다 맞아야 한다
  CHECK_EQ(std::string("pak#e2a643"), net::to_string(both));
  CHECK_EQ(std::string("pak#e2a643"), net::app_tag("pak", id));
  CHECK_EQ(std::string("pak#e2a6431122334455"), net::app_tag("pak", id, 16));
  CHECK_EQ(std::string("pak"), net::app_tag("pak", 0));
  CHECK_EQ(id, net::parse_app(net::app_tag("", id, 16)).exact());
  for (const char* bad : {"", "#", "pak#", "pak#e2a64", "#xyzxyz", "pak#e2a643#1", "#e2a64311223344556", "/", "//", "/pak", "/pa.*/#e2a643", "/[/", "/(a/"}) CHECK(throws([&] { (void)net::parse_app(bad); }));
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
  CHECK(throws([] { Context context(router({"viz", "#12"})); }));  // 잘못 적은 relay.filter 는 뜰 때 알린다
  // 항목의 목록: 하나라도 맞으면 맞고, 빈 목록은 모두다
  net::detail::remember_app(7, "pa23");
  const std::vector<std::string> none, several{"viz", "/pa[0-9]+/", "#e2a6432"};
  for (const auto& [filter, pak, second_pak, pa23] : {std::tuple{net::AppFilter(none), true, true, true}, {net::AppFilter{}, true, true, true}, {net::AppFilter{"pak"}, true, true, false}, {net::AppFilter{"pak#e2a6431"}, true, false, false},
                                                {net::AppFilter{"/pa.*/"}, true, true, true}, {net::AppFilter{"/a.*/"}, false, false, false}, {net::AppFilter{"pa23", "/pa.*/", "#e2a6431"}, true, true, true}, {net::AppFilter(several), false, true, true},
                                                {net::app_named("/pa.*/"), false, false, false}})
    CHECK(filter.matches(id) == pak && filter.matches(twin) == second_pak && filter.matches(7) == pa23);
  CHECK(!net::AppFilter{"/.*/"}.matches(0) && net::AppFilter{}.matches(0));  // 0 = 이 App 안에서 낸 것
  CHECK(net::apps_named({}).any() && net::apps_named({"viz", "pak"}).matches(id) && !net::apps_named({"viz", "/pa.*/"}).matches(id));  // 화면이 고른 이름들: 글로 읽지 않는다
  CHECK_EQ(std::string("viz · /pa[0-9]+/ · #e2a6432"), net::to_string(net::AppFilter(several)));
  CHECK(throws([] { (void)net::AppFilter{"pak", ""}; }) && throws([] { Context context(node("/pak")); }));
  // 이름이 바뀌면 regex 를 다시 맞춘다
  const net::AppFilter digits{"/pa[0-9]+/"};
  CHECK(digits.matches(7));
  net::detail::remember_app(7, "viz");
  CHECK(!digits.matches(7));
}

SRF_TEST(relay_filter_says_which_regex_is_wrong) {
  for (const std::string bad : {"//", "/[/", "/(viz/", "/*/", "/", "/robot1"}) {
    std::string reason;
    try {
      Context context(router({"viz", bad}));
    } catch (const std::invalid_argument& error) {
      reason = error.what();
    }
    CHECK(reason.find("'" + bad + "'") != std::string::npos);
  }
  Context context(router({"robot/", "/a{1,3}/"}));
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
  CHECK(info && (*info)["relay"]["filter"]["apps"].as_array().size() == 2 && (*info)["relay"]["filter"]["apps"].as_array()[1].as_string() == "/robot.*/");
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
  CHECK(info && (*info)["relay"]["enabled"].as_bool() && (*info)["relay"]["filter"]["apps"].as_array().size() == 1);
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

// to · from · 서비스 · 취소에 여럿을 적는다 (이름 · id · regex 를 섞어서). 둘에 맞아도 한 번
SRF_TEST(app_filter_lists_choose_topics_services_and_cancels) {
  Context hub(router({}));
  Robot pak("pak", {port(hub)}), pa23("pa23", {port(hub)}), other("cam", {port(hub)});
  Viz viz({port(hub)});
  std::atomic<int> chosen{0};
  auto from = viz.context.topics().subscribe<String>("cmd_vel", [&](const String&) { ++chosen; }, srf_engine::QOS_KEEP_ALL, net::AppFilter{"pak", "/pa.*/"});
  CHECK(eventually([&] { return serves(viz.context, "pak/who") && serves(viz.context, "pa23/who") && serves(viz.context, "cam/who"); }));
  CHECK(eventually([&] { pak.drive(), pa23.drive(), other.drive(), viz.teleop({}); std::this_thread::sleep_for(20ms); return viz.pak > 0 && viz.pa23 > 1 && pak.teleop > 0 && pa23.teleop > 0 && other.teleop > 0; }));
  std::this_thread::sleep_for(300ms);
  const auto teleop = [&](const net::AppFilter& to) {
    pak.teleop = pa23.teleop = other.teleop = 0;
    for (int i = 0; i < 3; ++i) viz.teleop(to);
    std::this_thread::sleep_for(300ms);
    return std::to_string(pak.teleop) + std::to_string(pa23.teleop) + std::to_string(other.teleop);
  };
  CHECK_EQ(std::string("330"), teleop({"pa23", "/pa.*/"}));
  CHECK_EQ(std::string("303"), teleop({"pak", "cam"}));
  CHECK_EQ(std::string("033"), teleop({net::app_tag("", pa23.context.id()), "/c.m/", "nobody"}));
  CHECK_EQ(std::string("333"), teleop({}));
  chosen = 0;
  pak.drive(), pa23.drive(), other.drive();
  CHECK(eventually([&] { return chosen == 2; }));
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(2, chosen.load());

  // 답이 하나여야 하는 것: 둘에 맞으면 부르지 않고 후보를 말한다
  std::atomic<int> calls{0};
  std::vector<srf_engine::ServiceServer> services;
  for (Robot* robot : {&pak, &pa23}) services.push_back(robot->context.services().create_service<String, String>("where", [&calls, robot](const String&) { ++calls; return String{robot->name}; }));
  const auto where = [&](const net::AppFilter& to) {
    try {
      return viz.context.services().call<String, String>("where", {}, to).data;
    } catch (const std::invalid_argument& error) {
      return std::string("? ") + error.what();
    }
  };
  CHECK(eventually([&] { return serves(viz.context, "where"); }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(std::string("pak"), where({"pak", "nobody"}));
  CHECK_EQ(std::string("pa23"), where({"/.*3/", "cam"}));  // cam 에게는 그 서비스가 없다
  calls = 0;
  for (const auto& many : {net::AppFilter{"/pa.*/"}, net::AppFilter{"pak", "pa23"}}) {
    const auto said = where(many);
    CHECK(said.front() == '?' && said.find(net::app_tag("pak", pak.context.id())) != std::string::npos && said.find(net::app_tag("pa23", pa23.context.id())) != std::string::npos);
  }
  CHECK_EQ(0, calls.load());
  // 이름이 같은 App 둘도 같다: id 로 고른다
  Robot twin("pak", {port(hub)});
  auto twin_service = twin.context.services().create_service<String, String>("where", [](const String&) { return String{"twin"}; });
  CHECK(eventually([&] { return where({"pak"}).front() == '?'; }));
  CHECK_EQ(std::string("twin"), where(net::app_id(twin.context.id())));
}

SRF_TEST(cancel_all_goals_reaches_every_app_that_fits) {
  srf_engine::net::ActionCodec codec;
  codec.name = "stop_action";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = [](const std::any& value) { return std::vector<std::uint8_t>{static_cast<std::uint8_t>(std::any_cast<int>(value))}; };
  codec.decode_goal = codec.decode_feedback = codec.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any { return size == 1 ? std::any(static_cast<int>(data[0])) : std::any{}; };
  srf_engine::net::register_action_codec(std::move(codec));
  Context hub(router({}));
  Context pak(node("pak", {port(hub)})), pa23(node("pa23", {port(hub)})), cam(node("cam", {port(hub)})), viz(node("viz", {port(hub)}));
  using Server = srf_engine::ActionServer<int, int, int>;
  const auto work = [](srf_engine::ServerGoalHandle<int, int>& handle) {
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(5ms);
    return handle.goal();
  };
  Server first(pak, "stop_action", work), second(pa23, "stop_action", work), third(cam, "stop_action", work);
  srf_engine::ActionClient<int, int, int> client(viz, "stop_action");
  const auto told = [&](const net::AppFilter& to) {
    try {
      (void)client.send_goal(1, {}, to);
    } catch (const std::invalid_argument& error) {
      return std::string(error.what());
    } catch (const std::exception&) {  // 아직 다 닿지 않았다
    }
    return std::string();
  };
  CHECK(eventually([&] { return viz.services().owners("stop_action/cancel_goal", {}).size() == 3; }));
  const auto said = told({"/pa.*/"});
  CHECK(said.find("pak#") != std::string::npos && said.find("pa23#") != std::string::npos);
  CHECK(!client.cancel_all_goals({"/pa.*/", "pak"}));  // 도는 goal 이 없다
  const auto a = client.send_goal(1, {}, {"pak"}), b = client.send_goal(2, {}, {"pa23"}), c = client.send_goal(3, {}, {"cam"});
  CHECK(client.cancel_all_goals({"/pa.*/", "pak"}));
  CHECK(a->result(3.0).status == srf_engine::GoalStatus::Canceled && b->result(3.0).status == srf_engine::GoalStatus::Canceled);
  std::this_thread::sleep_for(200ms);
  CHECK(c->status() == srf_engine::GoalStatus::Accepted);  // 고르지 않은 App 의 일은 그대로
  CHECK(c->cancel());  // 하나의 취소는 그 goal 을 받은 App 에게
  CHECK(c->result(3.0).status == srf_engine::GoalStatus::Canceled);
}

// 고른 App 에게 남긴 (latched) 값: 나중에 구독해도 고른 App 만, 한 번 받는다. 가운데 App 너머도
SRF_TEST(latched_value_for_chosen_apps_waits_for_them) {
  for (const std::string newest : {"both", "pak only"}) {
    Context hub(router({}));
    Context robot(node("robot", {port(hub)}));
    CHECK(eventually([&] { return !robot.peer_network()->peers().empty(); }));
    const auto keep = [&](const std::string& text, const net::AppFilter& to) {
      const net::detail::PublishTargetScope scope(to);
      robot.topics().publish("plan", String{text}, srf_engine::QOS_LATCHED);
    };
    keep("old", {"pak"});
    if (newest == "both") keep("pak only", {"pak"}), keep("both", {"pak", "/pa2.*/"});
    else keep("both", {"pak", "/pa2.*/"}), keep("pak only", {"pak"});
    struct Late {
      Context context;
      std::mutex mutex;
      std::multiset<std::string> got;
      srf_engine::Subscription<String> subscription;
      Late(const std::string& name, std::uint16_t at)
          : context(node(name, {at})), subscription(context.topics().subscribe<String>("plan", [this](const String& message) {
              std::lock_guard<std::mutex> lock(mutex);
              got.insert(message.data);
            }, srf_engine::QOS_LATCHED)) {}
      std::multiset<std::string> all() {
        std::lock_guard<std::mutex> lock(mutex);
        return got;
      }
    };
    Late pak("pak", port(hub)), pa23("pa23", port(hub)), cam("cam", port(hub));
    using Texts = std::multiset<std::string>;
    CHECK(eventually([&] { return pak.all().count(newest) == 1 && pa23.all() == Texts{"both"}; }));
    std::this_thread::sleep_for(500ms);
    const auto got = pak.all();  // 가장 새 것은 꼭. 그 앞의 것은 가는 길에 새 것에 밀릴 수 있다 (KEEP_LAST 1)
    if (got.size() != 2) std::cout << "newest=" << newest << ": pak 이 받은 것 " << got.size() << " 개" << (got.empty() ? "" : " (" + *got.begin() + ")") << "\n";
    CHECK(got == Texts{newest} || got == (Texts{"both", "pak only"}));
    CHECK(pa23.all() == Texts{"both"} && cam.all().empty());
  }
}
