// 서비스가 불린 것을 <서비스>/_service_event 로 알린다
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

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

// to_port 로 이어 주는 줄. 거기서 오는 것은 초당 rate 바이트로만 흐른다
class SlowLine {
 public:
  SlowLine(int to_port, double rate) : rate_(rate) {
    auto address = loopback(0);
    socklen_t size = sizeof(address);
    CHECK(::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && ::listen(listener_, 1) == 0 && ::getsockname(listener_, reinterpret_cast<sockaddr*>(&address), &size) == 0);
    port_ = ntohs(address.sin_port);
    accept_ = std::thread([this, to_port] {
      near_ = ::accept(listener_, nullptr, nullptr);
      if (near_ < 0) return;
      const int small = 65536;
      ::setsockopt(far_, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
      const auto to = loopback(to_port);
      if (::connect(far_, reinterpret_cast<const sockaddr*>(&to), sizeof(to)) != 0) return;
      up_ = std::thread([this] { copy(near_, far_, 0.0); });
      copy(far_, near_, rate_);
    });
  }
  ~SlowLine() {
    quit_ = true;
    for (const int fd : {listener_, far_, near_.load()}) if (fd >= 0) ::shutdown(fd, SHUT_RDWR);
    accept_.join();
    if (up_.joinable()) up_.join();
    for (const int fd : {listener_, far_, near_.load()}) if (fd >= 0) ::close(fd);
  }
  [[nodiscard]] int port() const { return port_; }

 private:
  static sockaddr_in loopback(int port) {
    sockaddr_in address{};
    address.sin_family = AF_INET, address.sin_port = htons(static_cast<std::uint16_t>(port)), address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return address;
  }
  void copy(int from, int to, double rate) {
    char data[16384];
    for (ssize_t got; !quit_ && (got = ::read(from, data, sizeof(data))) > 0;) {
      for (ssize_t sent = 0; sent < got;) {
        const ssize_t n = ::send(to, data + sent, static_cast<std::size_t>(got - sent), MSG_NOSIGNAL);
        if (n <= 0) return;
        sent += n;
      }
      if (rate > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(static_cast<double>(got) / rate));
    }
  }
  const double rate_;
  int listener_ = ::socket(AF_INET, SOCK_STREAM, 0), far_ = ::socket(AF_INET, SOCK_STREAM, 0), port_ = 0;
  std::atomic<int> near_{-1};
  std::atomic<bool> quit_{false};
  std::thread accept_, up_;
};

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

// 이벤트 속의 이벤트는 JSON 으로 풀지 않는다: 겹쳐 보낸 0.3 MB 가 메모리 740 MB 를 썼다
SRF_TEST(service_event_json_does_not_open_events_inside_events) {
  const auto* codec = srf_engine::net::find_topic_type(typeid(ServiceEvent));
  std::vector<std::uint8_t> data;
  for (int i = 0; i < 5000; ++i) {
    ServiceEvent event;
    event.type = "srf_msgs/ServiceEvent";
    event.contents = ServiceEvent::INCLUDED;
    event.data = std::move(data);
    srf_engine::net::RpcWriter writer;
    codec->encode(writer, &event);
    data = std::move(writer.data);
  }
  const auto message = codec->decode(data.data(), data.size());
  std::string json;
  codec->to_json(json, message.get());
  CHECK(message != nullptr && json.size() < 1000);
}

// 느린 줄 (5 MB/s) 너머에서 녹화가 듣고 있고 70 MB 답이 그 줄을 채웠다. 그래도 다른 App 이 부른 stop 은 아무도 안 들을 때처럼 바로 시작하고 답한다.
// 못 보낸 이벤트는 센다. 액션의 결과는 기다리지도 잃지도 않는다
SRF_TEST(service_events_never_hold_up_a_call) {
  using Clock = std::chrono::steady_clock;
  const auto since = [](Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); };
  const auto put = [](const std::any& value) { const auto& s = std::any_cast<const String&>(value).data; return std::vector<std::uint8_t>(s.begin(), s.end()); };
  const auto get = [](const std::uint8_t* data, std::size_t size) { return std::any(String{std::string(data, data + size)}); };
  srf_engine::net::ActionCodec codec;
  codec.name = "slow_listener_count";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = put;
  codec.decode_goal = codec.decode_feedback = codec.decode_result = get;
  srf_engine::net::register_action_codec(codec);
  std::string big(70'000'000, 0);
  std::uint64_t word = 1;
  for (auto& byte : big) word = word * 6364136223846793005ULL + 1442695040888963407ULL, byte = static_cast<char>(word >> 56);  // 압축되지 않게
  for (const bool camera : {false, true})
    for (const bool listens : {false, true}) {
      const auto named = [](const char* name, int server = 0) { auto options = network(name, static_cast<std::uint16_t>(server)); options.network.rpc_timeout_sec = 5.0; return options; };
      Context robot(named("robot"));
      SlowLine line(robot.peer_network()->port(), 5e6);
      Context recorder(named("recorder", line.port())), viz(named("viz", robot.peer_network()->port()));
      std::atomic<double> began{0.0};
      Clock::time_point start;
      auto map = robot.services().create_service<String, String>("map", [&](const String&) { return String{big}; });
      auto stop = robot.services().create_service<String, String>("stop", [&](const String&) { began = since(start); return String{"ok"}; });
      srf_engine::ActionServer<String, String, String> action(robot, "slow_listener_count", [](srf_engine::ServerGoalHandle<String, String>& handle) { handle.publish_feedback(String{"one"}); return handle.goal(); });
      srf_engine::ActionClient<String, String, String> client(viz, "slow_listener_count");
      const auto image = recorder.topics().subscribe<String>("image", [](const String&) {});
      std::vector<std::unique_ptr<Listener>> heard;
      srf_engine::Subscription<srf_engine::ActionEvent> action_events;
      if (listens) {
        for (const char* service : {"map", "stop", "slow_listener_count/send_goal"}) heard.push_back(std::make_unique<Listener>(recorder, service));
        action_events = recorder.topics().subscribe<srf_engine::ActionEvent>("slow_listener_count/_action/event", [](const srf_engine::ActionEvent&) {}, srf_engine::QOS_KEEP_ALL);
      }
      std::atomic<double> events_lost{0.0};
      const auto card = robot.topics().subscribe<String>("srf/apps", [&](const String& text) {
        const auto apps = srf_engine::Json::parse(text.data);
        for (const auto& link : (*apps)["links"].as_array()) if (link["app"].as_string() == "recorder") events_lost = link["events_lost"].as_double();
      });
      CHECK(eventually([&] { return robot.topics().subscription_count("image") == 1 && (!listens || robot.topics().subscription_count("stop/_service_event") == 1) && viz.peer_network()->remote_services().size() >= 4; }));
      std::atomic<bool> quit{false};
      std::thread frames([&] { while (camera && !quit) robot.topics().publish("image", String{big.substr(0, 200000)}), std::this_thread::sleep_for(std::chrono::milliseconds(33)); });
      (void)viz.services().call<String, String>("map", {});
      double latest = 0.0, slowest = 0.0;
      for (int i = 0; i < 3; ++i) {
        start = Clock::now();
        (void)viz.services().call<String, String>("stop", {});
        latest = std::max(latest, began.load()), slowest = std::max(slowest, since(start));
      }
      start = Clock::now();
      const auto result = client.send_goal(String{"ten"})->result(10.0);
      const double acted = since(start);
      quit = true, frames.join();
      CHECK(result.status == srf_engine::GoalStatus::Succeeded);
      if (listens && !camera) CHECK(eventually([&] { return events_lost.load() >= 6.0; }));  // stop 세 번의 요청 · 답
      std::printf("    camera %d, slow listener %d: stop began after %.3f s, answered after %.3f s, action %.3f s, events left out %.0f\n", camera, listens, latest, slowest, acted, events_lost.load());
      CHECK(latest < 0.5 && slowest < 0.5 && acted < 0.5);
    }
}

// 버리지 않고 줄에 세우는 액션의 결과도 끝없이 쌓이지 않는다 (한도의 두 배까지). 듣던 App 이 떠나면 줄도 없어진다
SRF_TEST(action_results_for_a_slow_listener_are_bounded) {
  srf_engine::net::ActionCodec codec;
  codec.name = "many_results";
  codec.encode_goal = codec.encode_feedback = codec.encode_result = [](const std::any& value) { const auto& s = std::any_cast<const String&>(value).data; return std::vector<std::uint8_t>(s.begin(), s.end()); };
  codec.decode_goal = codec.decode_feedback = codec.decode_result = [](const std::uint8_t* data, std::size_t size) { return std::any(String{std::string(data, data + size)}); };
  srf_engine::net::register_action_codec(codec);
  Context robot(network("robot"));
  auto line = std::make_unique<SlowLine>(robot.peer_network()->port(), 1e5);
  Context recorder(network("recorder", line->port()));
  const auto heard = recorder.topics().subscribe<srf_engine::ActionEvent>("many_results/_action/event", [](const srf_engine::ActionEvent&) {}, srf_engine::QOS_KEEP_ALL);
  std::atomic<double> links{-1.0}, most{0.0}, events_lost{0.0};
  const auto card = robot.topics().subscribe<String>("srf/apps", [&](const String& text) {
    const auto apps = srf_engine::Json::parse(text.data);
    const auto& all = (*apps)["links"].as_array();
    links = static_cast<double>(all.size());
    for (const auto& link : all) most = std::max(most.load(), link["queued"].as_double()), events_lost = link["events_lost"].as_double();
  });
  CHECK(eventually([&] { return robot.topics().subscription_count("many_results/_action/event") == 1; }));
  std::string noise(2000, 0);
  std::uint64_t word = 1;
  for (int i = 0; i < 12000; ++i) {
    for (auto& byte : noise) word = word * 6364136223846793005ULL + 1442695040888963407ULL, byte = static_cast<char>(word >> 56);
    srf_engine::ActionEvent event;
    event.goal_id = std::to_string(i), event.has_result = true, event.result = String{noise};
    robot.topics().publish("many_results/_action/event", event, srf_engine::QOS_KEEP_ALL);
  }
  CHECK(eventually([&] { return events_lost.load() > 0.0; }));
  std::printf("    12000 results to a slow listener: at most %.0f waiting, %.0f left out\n", most.load(), events_lost.load());
  CHECK(most > 4096.0 && most < 8400.0);
  recorder.shutdown();
  line.reset();
  CHECK(eventually([&] { return links.load() == 0.0; }));
}

// 보안을 켠 App: 목록에 있는 열쇠의 App 만 서비스 이벤트를 받는다. 없는 App 은 붙지도 못한다
SRF_TEST(service_events_go_only_to_apps_on_the_list) {
  const auto locked = [](const char* name) {
    auto options = network(name);
    options.network.security = true;
    options.network.secret_key = secret_key(name);
    options.network.rpc_timeout_sec = 5.0;
    return options;
  };
  auto listed = locked("robot");
  listed.network.clients = {{{"/.*/"}, {public_key("recorder")}}};
  Context robot(listed);
  auto echo = robot.services().create_service<String, String>("echo", [](const String& r) { return r; });
  const auto attached = [&](const char* name) {
    auto options = locked(name);
    options.network.host.clear();
    options.network.trust_known_apps = true;  // 뷰어 · srf 명령처럼: 내가 붙은 App 의 것을 받는다
    options.network.add_server("127.0.0.1", robot.peer_network()->port(), public_key("robot"));
    return options;
  };
  Context recorder(attached("recorder")), stranger(attached("stranger"));
  Listener heard(recorder, "echo"), kept_out(stranger, "echo");
  CHECK(eventually([&] { return robot.topics().subscription_count("echo/_service_event") == 1; }));
  for (int i = 0; i < 3; ++i) (void)robot.services().call<String, String>("echo", String{"hi"});
  CHECK_EQ(std::string("hi"), text_of(heard.wait(6)[0]));
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));  // 다시 붙어 볼 틈
  CHECK_EQ(std::size_t{0}, kept_out.all().size());
  CHECK_EQ(1, robot.topics().subscription_count("echo/_service_event"));
  CHECK(stranger.services().owners("echo").empty() && !recorder.services().owners("echo").empty());
}
