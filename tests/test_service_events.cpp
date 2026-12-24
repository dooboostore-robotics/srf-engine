// 서비스가 불린 것을 <서비스>/_service_event 로 알린다
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"

namespace {

using srf_engine::Context;
using srf_engine::ServiceIntrospection;
using srf_engine::msgs::ServiceEvent;
using srf_engine::msgs::String;

struct Caller : srf_engine::Node {
  explicit Caller(Context& context) : Node(context, "caller") {}
  std::string call(const std::string& service, const std::string& text) { return call_service<String, String>(service, String{text}).data; }
};

template <class Done>
bool eventually(Done done) {
  for (int i = 0; i < 1000 && !done(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  return done();
}

// 받은 이벤트를 글로: "받음 부른노드 타입 내용" …
struct Listener {
  Listener(Context& context, const std::string& service) {
    subscription = context.topics().subscribe<ServiceEvent>(service + srf_engine::SERVICE_EVENT_SUFFIX, [this](const ServiceEvent& event) {
      const std::lock_guard<std::mutex> lock(mutex);
      events.push_back(event);
    }, srf_engine::QOS_KEEP_ALL);
  }
  ~Listener() { subscription.cancel(); }
  std::vector<ServiceEvent> all() {
    const std::lock_guard<std::mutex> lock(mutex);
    return events;
  }
  std::vector<ServiceEvent> wait(std::size_t count) {
    CHECK(eventually([&] { return all().size() >= count; }));
    auto result = all();
    result.resize(std::max(count, result.size()));
    return result;
  }
  std::mutex mutex;
  std::vector<ServiceEvent> events;
  srf_engine::Subscription<ServiceEvent> subscription;
};

std::string text_of(const ServiceEvent& event) {
  const auto* codec = srf_engine::net::find_topic_type(std::string_view("std_msgs/String"));
  const auto value = codec->decode(event.data.data(), event.data.size());
  return value ? static_cast<const String*>(value.get())->data : "?";
}

Context::Options network(const std::string& name, std::uint16_t server = 0) {
  Context::Options options;
  options.name = name;
  options.network.security = false;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.rpc_timeout_sec = 0.4;
  if (server != 0) options.network.servers = {"127.0.0.1:" + std::to_string(server)};
  return options;
}

}  // namespace

SRF_TEST(service_event_tells_request_answer_and_failure) {
  Context::Options options;
  options.name = "robot";
  Context context(options);
  Caller caller(context);
  Listener heard(context, "echo");
  auto server = context.services().create_service<String, String>("echo", [&](const String& request) {
    if (request.data == "bad") throw std::runtime_error("no such thing");
    return String{request.data + "!"};
  });
  CHECK_EQ(std::string("hi!"), caller.call("echo", "hi"));
  auto events = heard.wait(2);
  CHECK_EQ(ServiceEvent::REQUEST_RECEIVED, events[0].event_type);
  CHECK_EQ(std::string("std_msgs/String"), events[0].type);
  CHECK_EQ(std::string("hi"), text_of(events[0]));
  CHECK_EQ(std::string("robot"), events[0].client_app_name);
  CHECK_EQ(std::string("caller"), events[0].client_node);
  CHECK(events[0].stamp > 0.0);
  CHECK_EQ(ServiceEvent::RESPONSE_SENT, events[1].event_type);
  CHECK_EQ(std::string("hi!"), text_of(events[1]));
  CHECK_EQ(events[0].sequence_number, events[1].sequence_number);

  bool failed = false;
  try { (void)context.services().call<String, String>("echo", String{"bad"}); } catch (const std::runtime_error& error) { failed = std::string(error.what()) == "no such thing"; }
  CHECK(failed);  // 부른 쪽은 예전처럼 예외를 받는다
  events = heard.wait(4);
  CHECK(!events[3].ok);
  CHECK_EQ(std::string("no such thing"), events[3].error);
  CHECK_EQ(ServiceEvent::NONE, events[3].contents);
  CHECK_EQ(std::string(), events[3].client_node);  // 노드 없이 불렀다
  CHECK(events[2].sequence_number != events[0].sequence_number);
}

// 핸들러 안에서 노드 없이 다시 부른 것은 처음 부른 노드의 것이 아니다
SRF_TEST(service_event_caller_is_the_one_that_called) {
  Context context;
  Caller caller(context);
  Listener heard(context, "inner");
  auto inner = context.services().create_service<String, String>("inner", [](const String& r) { return r; });
  auto outer = context.services().create_service<String, String>("outer", [&](const String& r) { return context.services().call<String, String>("inner", r); });
  (void)caller.call("outer", "x");
  CHECK_EQ(std::string(), heard.wait(2)[0].client_node);
  (void)caller.call("inner", "x");
  CHECK_EQ(std::string("caller"), heard.wait(4)[2].client_node);
}

// 내용을 빼라고 한 서비스: 불렸다는 것만. 요청 · 답 · 오류 어디에도 그 글이 없다
SRF_TEST(service_event_without_contents_never_carries_the_secret) {
  Context context;
  Listener heard(context, "login");
  auto server = context.services().create_service<String, String>("login", [](const String& r) -> String {
    if (r.data == "hunter2-wrong") throw std::runtime_error("bad password " + r.data);
    return String{"token for " + r.data};
  }, ServiceIntrospection::Metadata);
  (void)context.services().call<String, String>("login", String{"hunter2"});
  try { (void)context.services().call<String, String>("login", String{"hunter2-wrong"}); } catch (const std::runtime_error&) {}
  const auto* codec = srf_engine::net::find_topic_type(std::string_view("srf_msgs/ServiceEvent"));
  CHECK(codec != nullptr);
  const auto events = heard.wait(4);
  for (const auto& event : events) {
    srf_engine::net::RpcWriter bytes;
    codec->encode(bytes, &event);
    std::string json;
    codec->to_json(json, &event);
    CHECK(std::string(bytes.data.begin(), bytes.data.end()).find("hunter2") == std::string::npos);
    CHECK(json.find("hunter2") == std::string::npos);
  }
  CHECK_EQ(ServiceEvent::WITHHELD, events[0].contents);
  CHECK_EQ(ServiceEvent::WITHHELD, events[1].contents);
  CHECK(events[1].ok && !events[3].ok && events[3].error.empty());
}

// 액션의 goal 과 취소도 서비스다: 누가 무엇을 보냈는지 남는다
SRF_TEST(service_event_tells_who_sent_a_goal) {
  srf_engine::net::ActionCodec codec;
  codec.name = "count";
  codec.encode_goal = [](const std::any& goal) { const auto& s = std::any_cast<const String&>(goal).data; return std::vector<std::uint8_t>(s.begin(), s.end()); };
  codec.decode_goal = [](const std::uint8_t* data, std::size_t size) { return std::any(String{std::string(data, data + size)}); };
  srf_engine::net::register_action_codec(codec);
  Context context;
  Caller node(context);
  srf_engine::ActionServer<String, String, String> server(context, "count", [](srf_engine::ServerGoalHandle<String, String>& handle) {
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return String{"done"};
  });
  srf_engine::ActionClient<String, String, String> client(node, "count");
  Listener sent(context, "count/send_goal"), canceled(context, "count/cancel_goal");
  const auto goal = client.send_goal(String{"to ten"});
  CHECK(client.cancel(goal->goal_id()));
  const auto events = sent.wait(2);
  CHECK_EQ(std::string("caller"), events[0].client_node);
  CHECK_EQ(std::string("srf/action/SendGoalRequest"), events[0].type);
  const auto back = srf_engine::net::decode_rpc_request("count/send_goal", events[0].type, events[0].data.data(), events[0].data.size());
  CHECK(back.has_value());
  const auto& request = std::any_cast<const srf_engine::SendGoalRequest&>(back);
  CHECK_EQ(goal->goal_id(), request.goal_id);
  CHECK_EQ(std::string("to ten"), std::any_cast<const String&>(request.goal).data);
  CHECK_EQ(std::string("caller"), canceled.wait(2)[0].client_node);
}

// 내용을 뺀 액션: 클라이언트는 다 받고, 이벤트에는 누가 보냈는지만, 액션 이벤트에는 뺐다는 표시가 있다 (녹화기가 본다)
SRF_TEST(service_event_leaves_out_the_contents_of_an_action) {
  Context context;
  srf_engine::ActionServer<String, String, String> server(context, "sign_in", [](srf_engine::ServerGoalHandle<String, String>& handle) { return handle.goal(); }, {}, 1, ServiceIntrospection::Metadata);
  srf_engine::ActionClient<String, String, String> client(context, "sign_in");
  std::atomic<bool> marked{false};
  const auto events = context.topics().subscribe<srf_engine::ActionEvent>("sign_in/_action/event", [&](const srf_engine::ActionEvent& event) { marked = event.withheld; });
  Listener sent(context, "sign_in/send_goal");
  const auto goal = client.send_goal(String{"hunter2"});
  CHECK_EQ(std::string("hunter2"), std::any_cast<const String&>(goal->result(5.0).result).data);
  CHECK_EQ(ServiceEvent::WITHHELD, sent.wait(1)[0].contents);
  CHECK(sent.wait(1)[0].data.empty());
  for (int i = 0; i < 400 && !marked; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  CHECK(marked);
}

SRF_TEST(service_event_only_when_someone_listens) {
  Context context;
  auto server = context.services().create_service<String, String>("echo", [](const String& r) { return r; });
  std::atomic<int> published{0};
  const auto hook = context.topics().add_publish_hook([&](const std::string& topic, auto&&...) { if (topic == "echo/_service_event") ++published; });
  (void)context.services().call<String, String>("echo", {});
  CHECK_EQ(0, published.load());
  context.services().record_events(true);  // 이 App 안의 녹화기
  (void)context.services().call<String, String>("echo", {});
  CHECK_EQ(2, published.load());
  context.services().record_events(false);
  (void)context.services().call<String, String>("echo", {});
  CHECK_EQ(2, published.load());
  context.topics().remove_publish_hook(hook);
}

SRF_TEST(service_event_survives_the_codec) {
  ServiceEvent event{ServiceEvent::RESPONSE_SENT, 12.5, 77, "pc", "node", 9, "std_srvs/SetBool_Response", ServiceEvent::INCLUDED, {1, 2, 3}, false, "why"};
  const auto* codec = srf_engine::net::find_topic_type(typeid(ServiceEvent));
  srf_engine::net::RpcWriter out;
  codec->encode(out, &event);
  const auto back = std::static_pointer_cast<const ServiceEvent>(codec->decode(out.data.data(), out.data.size()));
  CHECK(back != nullptr);
  CHECK_EQ(event.event_type, back->event_type);
  CHECK_NEAR(event.stamp, back->stamp, 0.0);
  CHECK_EQ(event.client_app, back->client_app);
  CHECK_EQ(event.client_app_name + event.client_node + event.type + event.error, back->client_app_name + back->client_node + back->type + back->error);
  CHECK_EQ(event.sequence_number, back->sequence_number);
  CHECK(event.data == back->data && event.contents == back->contents && !back->ok);
  for (std::size_t size = 0; size < out.data.size(); ++size) CHECK(codec->decode(out.data.data(), size) == nullptr);
}

// 다른 App 이 불러도 한 번만: 서버가 낸다. 부른 App 과 노드가 보이고, 핸들러의 message_origin 에도 노드가 온다. 듣는 것도 다른 App 이다
SRF_TEST(service_event_across_apps_names_the_caller) {
  Context robot(network("robot"));
  std::string origin;
  auto server = robot.services().create_service<String, String>("echo", [&](const String& r) {
    origin = srf_engine::net::message_origin().name + "/" + srf_engine::net::message_origin().node;
    return r;
  });
  auto slow = robot.services().create_service<String, String>("slow", [](const String& r) {
    std::this_thread::sleep_for(std::chrono::milliseconds(900));
    return r;
  });
  const auto port = robot.peer_network()->port();
  Context pc(network("pc", port)), recorder(network("recorder", port));
  Caller caller(pc);
  Listener heard(recorder, "echo"), late(recorder, "slow"), near(pc, "slow"), missing(pc, "nobody");
  CHECK(eventually([&] { return robot.topics().subscription_count("echo/_service_event") == 1 && robot.topics().subscription_count("slow/_service_event") >= 1; }));
  CHECK(eventually([&] { return !pc.services().owners("echo").empty(); }));
  CHECK_EQ(std::string("hi"), caller.call("echo", "hi"));
  CHECK_EQ(std::string("pc/caller"), origin);
  const auto events = heard.wait(2);
  CHECK_EQ(pc.id(), events[0].client_app);
  CHECK_EQ(std::string("pc"), events[0].client_app_name);
  CHECK_EQ(std::string("caller"), events[0].client_node);
  CHECK_EQ(std::string("hi"), text_of(events[1]));

  bool timeout = false, none = false;
  try { (void)caller.call("slow", "x"); } catch (const srf_engine::ServiceTimeoutError&) { timeout = true; }
  try { (void)caller.call("nobody", "secret"); } catch (const srf_engine::ServiceNotFoundError&) { none = true; }
  CHECK(timeout && none);
  CHECK(eventually([&] { for (const auto& e : near.all()) if (e.event_type == ServiceEvent::RESPONSE_RECEIVED && !e.ok && e.client_node == "caller") return true; return false; }));
  const auto lost = missing.wait(1);
  CHECK(!lost[0].ok && lost[0].data.empty() && lost[0].contents == ServiceEvent::NONE);
  // 듣는 App 이 있어도 이웃의 토픽 목록은 늘지 않는다 (서비스 목록으로 안다). 보통 토픽은 알려진다
  const auto plain = recorder.topics().subscribe<String>("plain", [](const String&) {});
  CHECK(eventually([&] { return robot.peer_network()->remote_topics().count("plain") == 1; }));
  for (const auto& [topic, type] : robot.peer_network()->remote_topics()) CHECK(!topic.ends_with(srf_engine::SERVICE_EVENT_SUFFIX));
  CHECK_EQ(std::size_t{2}, heard.all().size());
  (void)late.wait(2);
  pc.shutdown();
  recorder.shutdown();
  robot.shutdown();
}

// 보통은 아무도 듣지 않는다: 그때 부르기에 드는 것
SRF_TEST(service_event_costs_little_when_nobody_listens) {
  Context robot(network("robot"));
  auto server = robot.services().create_service<String, String>("echo", [](const String& r) { return r; });
  constexpr int kCalls = 20000;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < kCalls; ++i) (void)robot.services().call<String, String>("echo", {});
  const double each = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count() / kCalls;
  std::printf("    a call nobody listens to: %.2f us\n", each);
  CHECK(each < 50.0);
}
