// 노드 고르기 ("App:노드") 와 그 바탕: 노드 이름이 어디까지 건너오는지, 같은 토픽을 두 노드가 낼 때, 서비스 · 액션의 노드
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/yaml.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::Node;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;
namespace net = srf_engine::net;

namespace {
Context::Options peer(const std::string& name, std::vector<std::uint16_t> servers = {}) {
  Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.relay.enabled = true;
  for (const auto port : servers) options.network.add_server("127.0.0.1", port);
  return options;
}
std::uint16_t port(Context& context) { return context.peer_network()->port(); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}
// 받은 차례대로 "App/노드=글 "
struct Heard {
  Heard(Context& context, const std::string& topic, srf_engine::QoS qos, const net::AppFilter& from = {})
      : subscription(context.topics().subscribe<String>(topic, [this](const String& message) {
          const auto origin = net::message_origin();
          std::lock_guard<std::mutex> lock(mutex);
          got += origin.name + "/" + origin.node + "=" + message.data + " ";
        }, qos, from)) {}
  ~Heard() { subscription.cancel(); }
  std::string all() {
    std::lock_guard<std::mutex> lock(mutex);
    return got;
  }
  // 바라는 것이 오고, 그 뒤 조금 더 기다려도 그대로인가
  bool is(const std::string& want) {
    if (!eventually([&] { return all() == want; }, 4000ms)) return std::printf("  받은 것: '%s', 바라는 것: '%s'\n", all().c_str(), want.c_str()), false;
    std::this_thread::sleep_for(200ms);
    return all() == want;
  }
  std::mutex mutex;
  std::string got;
  srf_engine::Subscription<String> subscription;
};
template <class F>
std::string reason(F call) {
  try {
    call();
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return "";
}
bool heard_by(Context& from, const std::string& topic) {
  return eventually([&] { return from.topics().create_publisher<String>(topic).get_subscription_count() > 0; });
}
}  // namespace

// 글 → 무엇에 맞나. 다른 App 의 것 (이름, 노드) 과 이 App (pak) 의 노드가 낸 것
SRF_TEST(node_select_reads_every_form) {
  const std::uint64_t pak = 0xe2a6431122334455ULL, pa23 = 0x1111111122334455ULL;
  struct Row {
    const char* text;
    bool pak_front, pak_rear, pak_unknown, pa23_front, own_front, own_unknown;
  };
  for (const Row& row : std::initializer_list<Row>{
           {"pak", true, true, true, false, false, false},  // App 전체. 이 App 의 것은 고르지 않는다 (전과 같다)
           {"/(?:pak|pa23)/", true, true, true, true, false, false},  // regex 안의 ":" 은 가름표가 아니다
           {"/pa.*/", true, true, true, true, false, false},
           {"pak:lidar_front", true, false, false, false, true, false},
           {"pak:/lidar_.*/", true, true, false, false, true, false},
           {":lidar_front", true, false, false, true, true, false},
           {":/lidar_(?:front|x)/", true, false, false, true, true, false},
           {"/pa.*/:lidar_front", true, false, false, true, true, false},
           {"/(?:pak|x)/:lidar_front", true, false, false, false, true, false},
           {"/pa.*/:/lidar.*/", true, true, false, true, true, false},  // "/" 로 시작해 "/" 로 끝나지만 regex 하나가 아니다
           {"pak#e2a643:lidar_front", true, false, false, false, true, false},
           {"#e2a643:lidar_front", true, false, false, false, true, false},
           {"#111111:lidar_front", false, false, false, true, false, false},
           {"pa23:lidar_front", false, false, false, true, false, false},
       }) {
    const auto one = net::parse_app(row.text);
    CHECK_EQ(std::string(row.text), net::to_string(one));
    const bool ok = one.matches(pak, "pak", "lidar_front") == row.pak_front && one.matches(pak, "pak", "lidar_rear") == row.pak_rear && one.matches(pak, "pak", "") == row.pak_unknown &&
                    one.matches(pa23, "pa23", "lidar_front") == row.pa23_front && one.matches_own(pak, "pak", "lidar_front") == row.own_front && one.matches_own(pak, "pak", "") == row.own_unknown;
    if (!ok) std::printf("  '%s'\n", row.text);
    CHECK(ok);
  }
  for (const char* bad : {":", "pak:", "/pa.*/:", "pak:/", "pak://", "pak:/lidar", "pak:/[/", "pak:a:b", "pak:front#3f2a1c", "pak#e2a64:front", "pak#:front", "/pa.*/#e2a643:front", "/pa.*:front", "pak:/a/:/b/"})
    if (reason([&] { (void)net::parse_app(bad); }).empty()) std::printf("  '%s' 을 받았다\n", bad), CHECK(false);
  // 목록이면 하나라도 맞으면 맞는다
  const net::AppFilter several{"pa23", "pak:lidar_front"};
  CHECK(several.matches(pa23, "pa23", "x") && several.matches(pak, "pak", "lidar_front") && !several.matches(pak, "pak", "x") && several.names_node() && several.names_apps());
  CHECK(!net::AppFilter{"pak"}.names_node() && !(net::AppFilter{"pak", ":x"}.names_apps()) && !net::AppFilter{}.names_apps() && !net::AppFilter{}.names_node());
}

SRF_TEST(node_select_forms_in_yaml) {
  const auto config = srf_engine::yaml::parse("list: [pak:lidar_front, 'pak:/lidar_.*/', \":lidar_front\", \"/pa.*/:/lidar.*/\", \"#e2a643:front\"]\nblock:\n  - pak:lidar_front\n  - :lidar_front\n  - /pa.*/:/lidar.*/\none: pak:lidar_front\nmap:\n  \"pak:lidar_front\": 1\n");
  std::string got;
  for (const char* key : {"list", "block"}) for (const auto& text : config[key].as_array()) got += net::to_string(net::parse_app(text.as_string())) + " ";
  CHECK_EQ(std::string("pak:lidar_front pak:/lidar_.*/ :lidar_front /pa.*/:/lidar.*/ #e2a643:front pak:lidar_front :lidar_front /pa.*/:/lidar.*/ "), got);
  CHECK_EQ(std::string("pak:lidar_front"), config["one"].as_string());
  CHECK_EQ(1.0, config["map"]["pak:lidar_front"].as_double());
}

SRF_TEST(node_select_keeps_its_signs_out_of_names) {
  for (const char* bad : {"pak:1", "pa#k", "/pak"}) CHECK(!reason([&] { Context context(peer(bad)); }).empty());
  Context context{Context::Options{}};
  for (const char* bad : {"lidar:front", "lidar#1", "/lidar"}) CHECK(!reason([&] { Node node(context, bad); }).empty());
  Node fine(context, "lidar/front");  // 가운데의 "/" 는 된다
}

// App 만 고르는 자리에 노드를 적으면 까닭을 말하고 멈춘다. 조용히 App 전체로 읽지 않는다
SRF_TEST(node_select_is_refused_where_only_apps_are_chosen) {
  const std::string key = srf_engine::net::public_key_of(srf_engine::net::new_secret_key());
  const auto starts = [](const std::function<void(srf_engine::net::PeerNetworkOptions&)>& change) {
    auto options = peer("pak");
    change(options.network);
    return reason([&] { Context context(options); });
  };
  CHECK(starts([](auto&) {}).empty());
  for (const char* node : {"viz:button", ":button", "/v.*/:/b.*/"}) {
    CHECK(starts([&](auto& network) { network.relay.filter.apps = {"viz", node}; }).find("relay.filter.apps") != std::string::npos);
    CHECK(starts([&](auto& network) { network.apps.push_back({node, key}); }).find("network.apps") != std::string::npos);
    CHECK(starts([&](auto& network) { network.security = true, network.clients.push_back({{node}, {key}}); }).find(node) != std::string::npos);
  }
  Context context(peer("pak"));
  Node node(context, "arm");
  auto server = node.create_service<Empty, String>("who", [](const Empty&) { return String{"arm"}; });
  const net::AppFilter one{"pak:arm"};
  CHECK(!reason([&] { node.publish("scan", String{"x"}, srf_engine::QOS_DEFAULT, one); }).empty());
  CHECK(!reason([&] { net::detail::PublishTargetScope scope(one); }).empty());
  CHECK(net::detail::publish_target().any());  // 거절한 뒤에 남지 않는다
  CHECK(!reason([&] { (void)context.services().call<Empty, String>("who", {}, one); }).empty());
  CHECK(!reason([&] { (void)context.services().owners("who", one); }).empty());
  auto action = std::make_unique<srf_engine::ActionServer<String, String, String>>(node, "wave", [](srf_engine::ServerGoalHandle<String, String>&) { return String{"done"}; });
  srf_engine::ActionClient<String, String, String> client(node, "wave");
  CHECK(!reason([&] { (void)client.send_goal(String{"x"}, {}, one); }).empty());
  CHECK(!reason([&] { (void)client.cancel_all_goals(one); }).empty());
  net::PeerRelay relay;
  relay.filter.apps = {"viz:button"};
  CHECK(!reason([&] { context.peer_network()->set_relay(relay); }).empty());
}

// 로봇 둘에 이름이 같은 노드가 있다. viewer 는 중계 너머에서, pak 은 자기 안에서 고른다
SRF_TEST(node_select_chooses_whose_messages_a_subscription_gets) {
  Context router(peer("router"));
  Context pak(peer("pak", {port(router)})), pa23(peer("pa23", {port(router)})), viewer(peer("viewer", {port(router)}));
  Node front(pak, "lidar_front"), rear(pak, "lidar_rear"), other(pa23, "lidar_front");
  const auto qos = srf_engine::QOS_KEEP_ALL;
  Heard node(viewer, "scan", qos, {"pak:lidar_front"}), nodes(viewer, "scan", qos, {"pak:/lidar_.*/"}), any(viewer, "scan", qos, {":lidar_front"}), list(viewer, "scan", qos, {"pa23", "pak:lidar_rear"}), nobody(viewer, "scan", qos, {"pak:lidar"});
  Heard own(pak, "scan", qos, {":lidar_front"}), own_named(pak, "scan", qos, {"pak:lidar_rear"}), others(pak, "scan", qos, {"/.*/"}), own_all(pak, "scan", qos);
  CHECK(heard_by(pak, "scan") && heard_by(pa23, "scan"));
  front.publish("scan", String{"1"}, qos), rear.publish("scan", String{"2"}, qos), pak.topics().publish("scan", String{"3"}, qos);
  CHECK(node.is("pak/lidar_front=1 ") && nodes.is("pak/lidar_front=1 pak/lidar_rear=2 "));
  CHECK(eventually([&] { return own_all.all() == "/lidar_front=1 /lidar_rear=2 /=3 "; }));
  other.publish("scan", String{"4"}, qos);
  CHECK(any.is("pak/lidar_front=1 pa23/lidar_front=4 ") && list.is("pak/lidar_rear=2 pa23/lidar_front=4 ") && nobody.is(""));
  CHECK(own.is("/lidar_front=1 pa23/lidar_front=4 ") && own_named.is("/lidar_rear=2 ") && others.is("pa23/lidar_front=4 "));
  // 노드만 적은 구독은 App 을 고른 것이 아니다: 목록에 없는 App 의 토픽을 받는 문이 되지 않는다
  Heard gate(viewer, "gate", qos, {":lidar_front"}), gate_app(viewer, "gate_app", qos, {"pak:lidar_front"});
  CHECK(!viewer.topics().only_from_chosen_apps("gate") && viewer.topics().only_from_chosen_apps("gate_app"));
}

// 두 노드가 같은 latched 토픽에 낸다 (depth 1). 늦은 쪽은 어디서나 노드마다 하나씩, 낸 차례로 받는다
SRF_TEST(node_latched_values_of_two_nodes_both_stay) {
  Context router(peer("router")), viewer(peer("viewer", {port(router)}));
  const auto qos = srf_engine::QOS_LATCHED;
  Heard early(viewer, "state", qos);
  auto pak = std::make_unique<Context>(peer("pak", {port(router)}));
  auto front = std::make_unique<Node>(*pak, "front");
  Node back(*pak, "back");
  CHECK(heard_by(*pak, "state"));
  front->publish("state", String{"f1"}, qos), back.publish("state", String{"b1"}, qos), front->publish("state", String{"f2"}, qos);
  pak->topics().publish("state", String{"x1"}, qos), pak->topics().publish("state", String{"x2"}, qos);  // 노드 없이 낸 것들은 하나로 센다
  CHECK(eventually([&] { const auto got = early.all(); return got.find("pak/back=b1 ") != std::string::npos && got.find("pak/front=f2 ") != std::string::npos && got.ends_with("pak/=x2 "); }));  // 곧 바뀐 것 (f1 · x1) 은 보내기 줄에서 새것에 밀릴 수도, 올 수도 있다
  const std::string kept = "pak/back=b1 pak/front=f2 pak/=x2 ";
  Heard own(*pak, "state", qos), late(viewer, "state", qos), one(viewer, "state", qos, {"pak:front"});
  CHECK(own.is("/back=b1 /front=f2 /=x2 ") && late.is(kept) && one.is("pak/front=f2 "));
  Context joined(peer("joined", {port(router)}));
  Heard at_joined(joined, "state", qos);
  CHECK(at_joined.is(kept));
  // 노드가 없어져도 낸 것은 남는다 (App 이 떠날 때까지). 그 이름은 그 App 안에서 다시 쓸 수 없다
  front.reset();
  Heard after(viewer, "state", qos);
  CHECK(after.is(kept));
  bool again = false;
  try {
    Node twice(*pak, "front");
  } catch (const std::exception&) {
    again = true;
  }
  CHECK(again);
}

// App 이 껐다 켜지면 (id 가 바뀐다) 앞의 것은 노드가 몇이든 모두 사라지고 새것만 남는다
SRF_TEST(node_latched_values_go_with_their_app) {
  Context router(peer("router")), viewer(peer("viewer", {port(router)}));
  const auto qos = srf_engine::QOS_LATCHED;
  Heard first(viewer, "state", qos);
  {
    Context pak(peer("pak", {port(router)}));
    Node front(pak, "front"), back(pak, "back");
    CHECK(heard_by(pak, "state"));
    front.publish("state", String{"f1"}, qos), back.publish("state", String{"b1"}, qos);
    CHECK(first.is("pak/front=f1 pak/back=b1 "));
  }
  CHECK(eventually([&] { Heard now(viewer, "state", qos); std::this_thread::sleep_for(50ms); return now.all().empty(); }));
  Context pak(peer("pak", {port(router)}));
  Node front(pak, "front");
  front.publish("state", String{"f2"}, qos);
  CHECK(first.is("pak/front=f1 pak/back=b1 pak/front=f2 "));
  Heard late(viewer, "state", qos);
  CHECK(late.is("pak/front=f2 "));
}

// 생성자에서 낸 것은 바탕 클래스의 이름으로 나간다 (번호가 다르다). 그래도 같은 노드의 것이라 새것이 대신한다
namespace {
struct Early : Node {
  explicit Early(Context& context) : Node(context, "slam") { publish("state", String{"starting"}, srf_engine::QOS_LATCHED); }
};
struct Slam final : Early {
  using Early::Early;
};
}  // namespace
SRF_TEST(node_latched_value_from_the_constructor_is_replaced) {
  Context router(peer("router")), viewer(peer("viewer", {port(router)})), pak(peer("pak", {port(router)}));
  Heard early(viewer, "state", srf_engine::QOS_LATCHED);
  CHECK(heard_by(pak, "state"));
  Slam slam(pak);
  slam.create_publisher<String>("other");
  pak.topics().set_node_class("slam", "Slam");
  slam.publish("state", String{"mapping"}, srf_engine::QOS_LATCHED);
  CHECK(early.is("pak/slam=starting pak/slam=mapping "));
  Heard late(viewer, "state", srf_engine::QOS_LATCHED), own(pak, "state", srf_engine::QOS_LATCHED);
  Context joined(peer("joined", {port(router)}));
  Heard at_joined(joined, "state", srf_engine::QOS_LATCHED);
  CHECK(late.is("pak/slam=mapping ") && own.is("/slam=mapping ") && at_joined.is("pak/slam=mapping "));
}

// 바쁜 구독의 줄: depth 는 노드마다, 명령 (depth 1) 은 App 마다 최신 하나
SRF_TEST(node_depth_of_a_busy_subscription_is_per_node) {
  Context::Options options;
  options.executor_threads = 2;
  Context context(options);
  Node a(context, "a"), b(context, "b");
  for (const auto& [qos, want] : {std::pair{srf_engine::QoS{2}, std::string("block a2 a3 b1 ")}, {srf_engine::QOS_COMMAND, std::string("block b1 ")}, {srf_engine::QOS_LATCHED, std::string("block a3 b1 ")}}) {
    std::atomic<bool> hold{true}, inside{false};
    std::mutex mutex;
    std::string got;
    auto subscription = context.topics().subscribe<String>("busy", [&](const String& message) {
      inside = true;
      while (hold) std::this_thread::sleep_for(1ms);
      std::lock_guard<std::mutex> lock(mutex);
      got += message.data + " ";
    }, qos);
    context.topics().publish("busy", String{"block"});
    CHECK(eventually([&] { return inside.load(); }));
    for (const char* text : {"a1", "a2", "a3"}) a.publish("busy", String{text});
    b.publish("busy", String{"b1"});
    hold = false;
    CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return got == want; }, 2000ms));
    if (got != want) std::printf("  '%s', 바라는 것 '%s'\n", got.c_str(), want.c_str());
    subscription.cancel();
  }
}

// 서비스 처리기에서 부른 노드가 보인다: 같은 App 안에서도, 중계 너머에서도
SRF_TEST(node_of_a_service_caller_is_known) {
  Context router(peer("router")), pak(peer("pak", {port(router)})), viewer(peer("viewer", {port(router)}));
  Node owner(pak, "arm"), local(pak, "panel"), button(viewer, "button");
  const auto who = [] { const auto from = net::message_origin(); return from.name + "/" + from.node; };
  auto server = owner.create_service<Empty, String>("who", [&](const Empty&) { return String{who()}; });
  auto outer = owner.create_service<Empty, String>("outer", [&](const Empty&) { return String{who() + " " + pak.services().call<Empty, String>("who", {}).data + " " + who()}; });
  CHECK(eventually([&] { return !viewer.services().owners("who").empty() && !viewer.services().owners("outer").empty(); }));
  CHECK_EQ(std::string("viewer/button"), (button.call_service<Empty, String>("who", {}).data));
  CHECK_EQ(std::string("viewer/"), (viewer.services().call<Empty, String>("who", {}).data));
  CHECK_EQ(std::string("/panel"), (local.call_service<Empty, String>("who", {}).data));
  CHECK_EQ(std::string("/"), (pak.services().call<Empty, String>("who", {}).data));
  CHECK_EQ(std::string("/panel / /panel"), (local.call_service<Empty, String>("outer", {}).data));  // 안에서 다시 부른 것은 부른 노드의 것이 아니다
}
