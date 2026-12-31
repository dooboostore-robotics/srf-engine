// 보내기 큐의 차례: 연결이 느려 줄이 밀려도 자주 내는 토픽이 굶지 않고, 그 때문에 다른 것의 차례가 뒤집히지 않는다
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"
#include "test_link.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::QoS;
using srf_engine::msgs::String;

namespace {

template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 30s) {
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!done() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
  return done();
}

Context::Options options_of(const std::string& name, bool secured = false) {
  Context::Options options;
  options.network.security = secured;
  if (secured) options.network.secret_key = secret_key(name);
  if (secured && name == "robot") options.network.add_client("viewer", public_key("viewer"));
  options.network.name = name, options.network.host = "127.0.0.1", options.network.port = 0, options.network.announce = false;
  return options;
}

Context::Options viewer_of(std::uint16_t port, bool secured) {
  auto options = options_of("viewer", secured);
  if (secured) options.network.trust_known_apps = true, options.network.add_server("127.0.0.1", port, public_key("robot"));
  else options.network.servers = {"127.0.0.1:" + std::to_string(port)};
  return options;
}

// 줄이 밀린 연결: hold() 뒤에 robot 이 낸 것은 release() 까지 모두 줄에 선다
class HeldLine {
 public:
  explicit HeldLine(const std::vector<std::string>& topics, std::shared_ptr<srf_engine::TimeSource> viewer_time = nullptr, bool secured = false) : robot(options_of("robot", secured)), link_(robot.peer_network()->port(), 1'000'000'000), viewer_(viewer_options(link_.port, std::move(viewer_time), secured)) {
    for (const auto& topic : topics) {
      subscriptions_.push_back(viewer_.topics().subscribe<String>(topic, [this, topic](const String& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (message.data == "hello") return void(greeted_.insert(topic));
        if (topic != "filler") got_.push_back(topic + " " + message.data.substr(0, message.data.find('|'))), nodes_.push_back(srf_engine::net::message_origin().node);
      }, srf_engine::QOS_KEEP_ALL));
    }
    CHECK(eventually([&] {
      for (const auto& topic : topics) robot.topics().publish(topic, String{"hello"}, srf_engine::QOS_KEEP_ALL);
      std::lock_guard<std::mutex> lock(mutex_);
      return greeted_.size() == topics.size();
    }));
  }
  void hold() {
    link_.hold = true;
    for (int i = 0; i < 300; ++i) robot.topics().publish("filler", String{noise(60'000)}, srf_engine::QOS_KEEP_ALL);  // 커널 버퍼 (몇 MB) 를 채우고 남는다
  }
  std::vector<std::string> release() {  // 온 차례대로 ("토픽 글"). 마지막에 낸 "mark end" 까지
    robot.topics().publish("mark", String{"end"}, srf_engine::QOS_KEEP_ALL);
    link_.hold = false;
    CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex_); return std::find(got_.begin(), got_.end(), "mark end") != got_.end(); }));
    std::lock_guard<std::mutex> lock(mutex_);
    std::erase(got_, "mark end");
    return got_;
  }
  std::vector<std::string> nodes() {
    std::lock_guard<std::mutex> lock(mutex_);
    return nodes_;
  }
  static std::string noise(std::size_t bytes) {  // 눌리지 않는 글
    std::string out(bytes, ' ');
    std::uint32_t word = 7;
    for (auto& letter : out) word = word * 1664525U + 1013904223U, letter = static_cast<char>('A' + (word >> 24) % 58);
    return out;
  }
  Context robot;

 private:
  static Context::Options viewer_options(std::uint16_t port, std::shared_ptr<srf_engine::TimeSource> time, bool secured) {
    auto options = viewer_of(port, secured);
    options.time_source = std::move(time);
    options.executor_threads = 0;  // 콜백이 읽기 스레드에서: 온 차례 그대로 적힌다
    return options;
  }
  std::mutex mutex_;
  std::set<std::string> greeted_;
  std::vector<std::string> got_, nodes_;
  SlowLink link_;
  Context viewer_;
  std::vector<srf_engine::Subscription<String>> subscriptions_;
};

std::vector<std::string> only(const std::vector<std::string>& got, const std::string& topic) {
  std::vector<std::string> out;
  for (const auto& line : got)
    if (line.starts_with(topic + " ")) out.push_back(line.substr(topic.size() + 1));
  return out;
}
std::vector<std::string> numbers(int from, int to) {
  std::vector<std::string> out;
  for (int i = from; i < to; ++i) out.push_back(std::to_string(i));
  return out;
}

}  // namespace

SRF_TEST(send_order_newest_command_takes_the_place_of_the_waiting_one) {
  HeldLine line({"filler", "command", "mark"});
  line.hold();
  for (int i = 0; i < 100; ++i) {
    line.robot.topics().publish("command", String{std::to_string(i)}, srf_engine::QOS_COMMAND);
    line.robot.topics().publish("mark", String{std::to_string(i)}, srf_engine::QOS_KEEP_ALL);
  }
  const auto got = line.release();
  CHECK_EQ(std::size_t{101}, got.size());
  CHECK_EQ(std::string("command 99"), got.front());  // 가장 새것 하나가, 처음 선 자리에
  CHECK(only(got, "mark") == numbers(0, 100));        // 버리지 않는 것의 차례는 그대로다
}

SRF_TEST(send_order_inside_a_topic_stays_with_any_depth_and_size) {
  HeldLine line({"filler", "scan", "mark"});
  line.hold();
  std::uint32_t word = 3;
  for (int i = 0; i < 60; ++i) {
    word = word * 1664525U + 1013904223U;
    const std::size_t bytes = (word >> 16) % 3 == 0 ? 200'000 : 20;  // 작은 줄과 큰 줄 (조각) 을 오간다
    line.robot.topics().publish("scan", String{std::to_string(i) + "|" + HeldLine::noise(bytes)}, QoS{3});
    line.robot.topics().publish("mark", String{std::to_string(i)}, srf_engine::QOS_KEEP_ALL);
  }
  const auto got = line.release();
  CHECK(eventually([&] { return only(line.release(), "scan").size() >= 3; }));  // 큰 것은 표시보다 늦게 온다
  CHECK(only(line.release(), "scan") == numbers(57, 60));
  CHECK(only(got, "mark") == numbers(0, 60));
}

// 자리를 지키는 것은 토픽마다 하나뿐이다: 서비스처럼 한 번 가는 것이 기다리는 센서를 모두 앞세우지 않는다
SRF_TEST(send_order_a_single_message_waits_for_one_of_each_topic) {
  std::vector<std::string> topics{"filler", "mark"};
  for (int topic = 0; topic < 8; ++topic) topics.push_back("sensor" + std::to_string(topic));
  HeldLine line(topics);
  line.hold();
  const auto round = [&](int i) {
    for (int topic = 0; topic < 8; ++topic) line.robot.topics().publish("sensor" + std::to_string(topic), String{std::to_string(i)}, QoS{10});
  };
  for (int i = 0; i < 10; ++i) round(i);
  line.robot.topics().publish("mark", String{"call"}, srf_engine::QOS_KEEP_ALL);
  for (int i = 10; i < 30; ++i) round(i);
  const auto got = line.release();
  CHECK_EQ(std::ptrdiff_t{8}, std::find(got.begin(), got.end(), "mark call") - got.begin());  // 토픽마다 하나
  for (int topic = 0; topic < 8; ++topic) CHECK(only(got, "sensor" + std::to_string(topic)) == numbers(20, 30));
}

// E-STOP 은 세기 · 누른 이름 · 켜짐을 차례로 낸다 (opencr-srf EStopNode): 새 이름을 본 화면은 그 세기도 이미 보았어야 한다
SRF_TEST(send_order_latched_values_of_a_node_stay_in_the_order_they_were_published) {
  HeldLine line({"filler", "level", "press", "on", "mark"});
  line.hold();
  const auto tell = [&](const std::string& topic, int i) { line.robot.topics().publish(topic, String{std::to_string(i)}, srf_engine::QOS_LATCHED, "e_stop"); };
  tell("press", 0), tell("on", 0);  // 세기는 앞서 나갔다
  for (int i = 1; i < 20; ++i) {
    line.robot.topics().publish("mark", String{std::to_string(i)}, srf_engine::QOS_KEEP_ALL);
    tell("level", i), tell("press", i), tell("on", i);
  }
  const auto got = line.release();
  CHECK_EQ(std::size_t{22}, got.size());
  CHECK_EQ(std::string("level 19"), got[0]);
  CHECK_EQ(std::string("press 19"), got[1]);
  CHECK(std::find(got.begin(), got.end(), "on 19") > std::find(got.begin(), got.end(), "press 19"));
  CHECK(only(got, "mark") == numbers(1, 20));
}

// 노드의 이름표는 그 노드의 첫 메시지보다 먼저 가야 한다: 명령 (depth 1) 은 App 마다 하나라, 다른 노드의 것이 이름표보다 앞에 선 자리를 이을 수 있다
SRF_TEST(send_order_a_message_does_not_pass_the_name_of_its_node) {
  HeldLine line({"filler", "command", "mark"});
  line.hold();
  line.robot.topics().publish("command", String{"1"}, srf_engine::QOS_COMMAND, "first");
  line.robot.topics().publish("command", String{"2"}, srf_engine::QOS_COMMAND, "second");
  const auto got = line.release();
  CHECK_EQ(std::size_t{1}, got.size());
  CHECK_EQ(std::string("command 2"), got[0]);
  CHECK_EQ(std::string("second"), line.nodes()[0]);
}

// 도장의 번호는 토픽마다 하나다: 한 노드의 새것이 다른 노드의 것을 앞지르면, 받는 쪽은 뒤에 온 것을 버린다. latched 면 그 값이 영영 없다
SRF_TEST(send_order_a_node_does_not_pass_another_node_of_the_same_topic) {
  HeldLine line({"filler", "state", "scan", "mark"}, nullptr, true);
  const auto tell = [&](const std::string& node, const std::string& text) {
    line.robot.topics().publish("state", String{text}, srf_engine::QOS_LATCHED, node);
    line.robot.topics().publish("scan", String{text}, QoS{2}, node);
  };
  tell("a", "hello"), tell("b", "hello");  // 두 노드의 이름은 이미 갔다
  line.hold();
  tell("a", "a"), tell("b", "b");
  for (int i = 0; i < 100; ++i) tell("a", std::to_string(i));
  const auto got = line.release();
  CHECK(only(got, "state") == (std::vector<std::string>{"b", "99"}));
  CHECK(only(got, "scan") == (std::vector<std::string>{"b", "98", "99"}));
}

// 그 자리는 두 노드가 함께 지킨다: 둘 다 자주 내도 굶지 않는다. 명령 (depth 1) 은 App 마다 하나라 (사람과 자율주행이 같이 내는 cmd_vel) 새것이 바로 그 자리에
SRF_TEST(send_order_two_nodes_of_one_topic_are_not_starved) {
  HeldLine line({"filler", "scan", "command", "mark"});
  line.hold();
  for (int i = 0; i < 100; ++i) {
    for (const std::string node : {"a", "b"}) {
      line.robot.topics().publish("scan", String{node + std::to_string(i)}, QoS{2}, node);
      line.robot.topics().publish("command", String{node + std::to_string(i)}, srf_engine::QOS_COMMAND, node);
    }
    line.robot.topics().publish("mark", String{std::to_string(i)}, srf_engine::QOS_KEEP_ALL);
  }
  const auto got = line.release();
  CHECK_EQ(std::string("scan a98"), got.front());
  CHECK(only(got, "scan") == (std::vector<std::string>{"a98", "b98", "a99", "b99"}));
  CHECK(only(got, "command") == std::vector<std::string>{"b99"});
  CHECK(std::find(got.begin(), got.end(), "command b99") < std::find(got.begin(), got.end(), "mark 0"));
  CHECK(only(got, "mark") == numbers(0, 100));
}

// 큰 것은 큰 줄에 서지만, 작은 줄에 있는 같은 토픽의 앞의 것보다 먼저 시작하지 않는다: 조각 사이에 그것이 닿으면 받는 쪽이 모으던 것을 버린다
SRF_TEST(send_order_a_large_message_waits_for_the_small_one_before_it) {
  HeldLine line({"filler", "mesh", "mark"});
  line.hold();
  line.robot.topics().publish("mesh", String{"1"}, srf_engine::QOS_KEEP_ALL);
  line.robot.topics().publish("mesh", String{"2|" + HeldLine::noise(3'000'000)}, srf_engine::QOS_KEEP_ALL);
  line.robot.topics().publish("mesh", String{"3"}, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return only(line.release(), "mesh").size() >= 3; }, 10s));
  CHECK(only(line.release(), "mesh") == numbers(1, 4));
}

SRF_TEST(send_order_a_large_message_waits_for_the_name_of_its_node) {
  HeldLine line({"filler", "mesh", "mark"});
  line.hold();
  line.robot.topics().publish("mesh", String{"1|" + HeldLine::noise(1'000'000)}, srf_engine::QOS_KEEP_ALL, "mapper");
  CHECK(eventually([&] { return !only(line.release(), "mesh").empty(); }, 10s));
  const auto nodes = line.nodes();
  CHECK(std::find(nodes.begin(), nodes.end(), "mapper") != nodes.end());
}

namespace {
// 카메라 영상 (50 kB: 작은 줄에 선다) 이 1 MB/s 연결보다 많이 나가는 동안 큰 답 (300 kB) 과 큰 토픽이 저마다 limit 안에 오나
//   waiting: 이만큼의 영상이 늘 기다리게, 버리지 않는 것으로 (0: 버리는 것으로 쉬지 않고)
void check_large_answer_beside_images(bool secured, int waiting, std::chrono::milliseconds limit) {
  Context robot(options_of("robot", secured));
  SlowLink link(robot.peer_network()->port(), 1'000'000);
  auto viewer_options = viewer_of(link.port, secured);
  viewer_options.network.rpc_timeout_sec = 15.0;  // "가는 중" 알림도 작은 줄 뒤에 선다
  Context viewer(viewer_options);
  std::atomic<int> images{0};
  std::vector<srf_engine::Subscription<String>> cameras;
  for (const std::string name : {"left", "right"}) cameras.push_back(viewer.topics().subscribe<String>(name, [&](const String&) { ++images; }));
  std::atomic<bool> mapped{false};
  auto scene = viewer.topics().subscribe<String>("scene", [&](const String& message) { mapped = message.data.size() == 300'000; }, srf_engine::QOS_KEEP_ALL);
  std::atomic<int> pictures{0};  // 카메라보다 자주는 아니어도 연결보다 많이 나가는 큰 영상 (depth 1)
  auto picture = viewer.topics().subscribe<String>("picture", [&](const String&) { ++pictures; }, QoS{1});
  auto asks = robot.topics().subscribe<String>("ask", [](const String&) {});  // robot 도 구독 목록을 보낸다
  auto map = robot.services().create_service<String, String>("robot/map", [](const String&) { return String{HeldLine::noise(300'000)}; });
  const std::string image = HeldLine::noise(50'000), large = HeldLine::noise(300'000);
  std::atomic<bool> stop{false}, answered{false};
  std::thread wide([&] {
    for (; !stop; std::this_thread::sleep_for(100ms)) robot.topics().publish("picture", String{large}, QoS{1});
  });
  std::thread load([&] {
    for (int sent = 0; !stop; std::this_thread::sleep_for(10ms))
      for (const std::string name : {"left", "right"})
        if (waiting == 0 || images == 0 || sent - images < waiting) robot.topics().publish(name, String{image}, waiting > 0 ? srf_engine::QOS_KEEP_ALL : srf_engine::QOS_DEFAULT), ++sent;
  });
  CHECK(eventually([&] { return images > 20 + waiting / 2; }));  // 줄이 밀렸다
  robot.topics().publish("scene", String{HeldLine::noise(300'000)}, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { return mapped.load(); }, limit));
  std::size_t got = 0;
  std::thread call([&] {
    try {
      got = viewer.services().call<String, String>("robot/map", String{"?"}).data.size();
    } catch (const std::exception& error) {
      std::cerr << "    " << error.what() << "\n";
    }
    answered = true;
  });
  CHECK(eventually([&] { return answered.load(); }, limit));
  CHECK(pictures > 1);  // 첫 것은 줄이 밀리기 전에 갔을 수 있다
  stop = true;
  load.join(), wide.join(), call.join();
  CHECK_EQ(std::size_t{300'000}, got);
}
}  // namespace

SRF_TEST(send_order_a_large_message_comes_beside_camera_images) { check_large_answer_beside_images(false, 0, 10s); }  // 연결을 혼자 쓰면 0.3 초

// 보안을 켜면 구독 목록이 2 초마다 세션으로 줄에 선다. 줄이 빠지는 데 그보다 오래 걸려도 (6 초쯤) 큰 것은 뒤에 온 세션까지 기다리지 않는다
SRF_TEST(send_order_a_large_message_does_not_wait_for_later_sessions) { check_large_answer_beside_images(true, 160, 20s); }

// 받는 쪽이 나이를 모를 때 (시뮬 시간 · 처음부터 막힌 연결) 도, 줄에서 lifespan 이 지난 것은 보내는 쪽이 버린다
SRF_TEST(send_order_what_got_too_old_in_the_queue_is_not_sent) {
  HeldLine line({"filler", "command", "sensor", "big", "kept", "mark"}, std::make_shared<srf_engine::SimulatedTimeSource>(5.0));
  const auto timed = [](QoS qos, double lifespan) { qos.lifespan = lifespan; return qos; };
  line.hold();
  line.robot.topics().publish("command", String{"late"}, timed(srf_engine::QOS_COMMAND, 0.1));
  line.robot.topics().publish("big", String{"late|" + HeldLine::noise(200'000)}, timed(QoS{3}, 0.1));
  line.robot.topics().publish("sensor", String{"no lifespan"}, srf_engine::QOS_COMMAND);
  line.robot.topics().publish("kept", String{"late"}, timed(srf_engine::QOS_KEEP_ALL, 0.1));
  std::this_thread::sleep_for(200ms);
  line.robot.topics().publish("command", String{"in time"}, timed(QoS{2}, 60.0));
  line.robot.topics().publish("big", String{"in time|" + HeldLine::noise(200'000)}, timed(QoS{3}, 60.0));
  CHECK(eventually([&] { return only(line.release(), "big").size() >= 1; }));
  const auto got = line.release();
  CHECK(only(got, "command") == std::vector<std::string>{"in time"});
  CHECK(only(got, "big") == std::vector<std::string>{"in time"});
  CHECK(only(got, "sensor") == std::vector<std::string>{"no lifespan"});
  CHECK(only(got, "kept") == std::vector<std::string>{"late"});  // KEEP_ALL 은 보내는 쪽이 버리지 않는다
}

// 커널과 쓰기 스레드가 쥔 것이 적다: 초당 100 kB 연결에서도 명령이 몇 초씩 묵지 않는다
SRF_TEST(send_order_a_command_is_picked_late_on_a_slow_line) {
  using srf_engine::msgs::Twist;
  const auto seconds = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
  Context robot(options_of("robot"));
  SlowLink link(robot.peer_network()->port(), 100'000);  // 이 흉내 자체가 0.9 초쯤 쥔다
  auto viewer_options = options_of("viewer");
  viewer_options.network.servers = {"127.0.0.1:" + std::to_string(link.port)};
  Context viewer(viewer_options);
  std::atomic<int> got{0}, sensors{0};
  std::atomic<double> oldest{0};
  auto sensor = viewer.topics().subscribe<String>("sensor", [&](const String&) { ++sensors; }, srf_engine::QOS_KEEP_ALL);
  auto command = viewer.topics().subscribe<Twist>("command", [&](const Twist& twist) { ++got, oldest = std::max(oldest.load(), seconds() - twist.linear.x); }, srf_engine::QOS_COMMAND);
  CHECK(eventually([&] {
    robot.topics().publish("sensor", String{"hello"}, srf_engine::QOS_KEEP_ALL);
    robot.topics().publish("command", Twist{{seconds(), 0.0, 0.0}, {}}, srf_engine::QOS_COMMAND);
    return sensors > 0 && got > 0;
  }));
  got = 0;
  const std::string body = HeldLine::noise(1000);
  for (int i = 0; i < 120; ++i) {  // 6 초
    for (int one = 0; one < 60; ++one) robot.topics().publish("sensor", String{body}, QoS{1000});
    robot.topics().publish("command", Twist{{seconds(), 0.0, 0.0}, {}}, srf_engine::QOS_COMMAND);
    std::this_thread::sleep_for(50ms);
  }
  CHECK(got > 0);
  CHECK(oldest < 2.2);
}

// 센서가 연결보다 많이 나가는 동안에도 자주 내는 명령이 간다. cmd_vel 은 0.3 초 안에 닿아야 쓰인다 (lifespan)
SRF_TEST(send_order_frequent_topics_are_not_starved_on_a_slow_line) {
  using srf_engine::msgs::Twist;
  const char* const asked = std::getenv("SRF_LOAD_TOPICS");  // 재 보기: 토픽 수를 주면 초당 100 kB 연결에서 40 초
  const int topics = asked != nullptr ? std::atoi(asked) : 60;
  const auto sensor_period = asked != nullptr ? 50ms : 10ms;
  const auto lasts = asked != nullptr ? 40s : 4s;
  Context robot(options_of("robot"));
  SlowLink link(robot.peer_network()->port(), asked != nullptr ? 100'000 : 4'000'000);
  auto viewer_options = options_of("viewer");
  viewer_options.network.servers = {"127.0.0.1:" + std::to_string(link.port)};
  Context viewer(viewer_options);
  std::atomic<int> sensors{0}, commands{0}, speeds{0}, states{0}, calls{0};
  std::atomic<double> oldest{0};  // cmd_vel 이 닿았을 때의 나이 가운데 가장 큰 것 (초)
  const auto seconds = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
  std::atomic<bool> stop{false};
  std::vector<srf_engine::Subscription<String>> subscriptions;
  for (int i = 0; i < topics; ++i) subscriptions.push_back(viewer.topics().subscribe<String>("sensor" + std::to_string(i), [&](const String&) { ++sensors; }));
  auto command = viewer.topics().subscribe<String>("command", [&](const String&) { ++commands; }, srf_engine::QOS_COMMAND);
  auto speed = viewer.topics().subscribe<Twist>("cmd_vel", [&](const Twist& got) { ++speeds, oldest = std::max(oldest.load(), seconds() - got.linear.x); }, srf_engine::QOS_CMD_VEL);
  auto state = viewer.topics().subscribe<String>("state", [&](const String&) { ++states; }, srf_engine::QOS_LATCHED);
  auto service = viewer.services().create_service<String, String>("viewer/ask", [](const String& ask) { return ask; });
  CHECK(eventually([&] {
    robot.topics().publish("sensor0", String{"hello"});
    robot.topics().publish("command", String{"hello"}, srf_engine::QOS_COMMAND);
    return sensors > 0 && commands > 0;
  }));
  const std::string body = HeldLine::noise(1000);
  std::thread load([&] {
    for (auto next = std::chrono::steady_clock::now(); !stop; std::this_thread::sleep_until(next += sensor_period))
      for (int i = 0; i < topics; ++i) robot.topics().publish("sensor" + std::to_string(i), String{body});
  });
  std::thread asks([&] {
    double worst = 0, sum = 0;
    while (!stop) {
      const auto start = std::chrono::steady_clock::now();
      try {
        (void)robot.services().call<String, String>("viewer/ask", String{"?"});
      } catch (const std::exception&) {
      }
      const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      worst = std::max(worst, took), sum += took, ++calls;
      std::this_thread::sleep_for(500ms);
    }
    if (asked != nullptr) std::cout << "    서비스 " << calls << " 번, 평균 " << sum / calls << " s, 가장 늦은 것 " << worst << " s\n";
  });
  std::this_thread::sleep_for(1s);  // 줄이 밀릴 때까지
  sensors = commands = speeds = states = 0;
  int sent = 0;
  const auto end = std::chrono::steady_clock::now() + lasts;
  for (auto next = std::chrono::steady_clock::now(); next < end; std::this_thread::sleep_until(next += 50ms), ++sent) {
    robot.topics().publish("command", String{"go"}, srf_engine::QOS_COMMAND);
    robot.topics().publish("cmd_vel", Twist{{seconds(), 0.0, 0.0}, {}}, srf_engine::QOS_CMD_VEL);
    if (sent % 10 == 0) robot.topics().publish("state", String{"on"}, srf_engine::QOS_LATCHED, "e_stop");
  }
  if (asked != nullptr || std::getenv("SRF_LATENCY") != nullptr)
    std::cout << "    센서 토픽 " << topics << " 개: 낸 것 " << sent << ", 온 것 command " << commands << " · cmd_vel " << speeds << " (가장 늦은 것 " << oldest << " s) · state " << states << " · 센서 " << sensors << "\n";
  stop = true;
  load.join(), asks.join();
  if (asked != nullptr) return;
  CHECK(commands >= 10);
  CHECK(speeds >= 10);
}
