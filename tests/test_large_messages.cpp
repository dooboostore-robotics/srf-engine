// 수십 MB 메시지 하나 (지도의 면 · 스플랫): 앱은 한 번 내고 콜백은 한 번, 나누고 합치기는 통신층이 한다
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::QOS_LATCHED;
using srf_engine::msgs::PointCloud2;

namespace {

constexpr std::size_t kMega = 1'000'000;

template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 60s) {
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!done() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
  return done();
}

// 압축되지 않는 구름. 값이 모두 mark 에서 나오므로, 옛것과 새것이 섞이면 intact 가 안다
PointCloud2 cloud(std::uint32_t mark, std::size_t bytes) {
  PointCloud2 out;
  out.header.frame_id = std::to_string(mark);
  out.fields = {{"x", 0, 7, 1}};
  out.point_step = 4, out.height = 1, out.width = static_cast<std::uint32_t>(bytes / 4), out.row_step = out.width * 4;
  out.data.resize(out.row_step);
  std::uint32_t word = mark;
  for (std::size_t i = 0; i < out.data.size(); ++i) {
    if (i % 4 == 0) word = word * 1664525U + 1013904223U;
    out.data[i] = static_cast<std::uint8_t>(word >> (8 * (i % 4)));
  }
  return out;
}
PointCloud2 empty(const std::string& mark) {
  PointCloud2 out;
  out.header.frame_id = mark;
  return out;
}
bool intact(const PointCloud2& got) { return got.data == cloud(static_cast<std::uint32_t>(std::stoul(got.header.frame_id)), got.data.size()).data; }

struct Seen {
  std::mutex mutex;
  std::vector<std::string> marks;  // 온 차례대로, 깨졌으면 "broken"
  void operator()(const PointCloud2& got) {
    const bool good = intact(got);
    std::lock_guard<std::mutex> lock(mutex);
    marks.push_back(good ? got.header.frame_id : "broken");
  }
  std::string all() {
    std::lock_guard<std::mutex> lock(mutex);
    std::string out;
    for (const auto& mark : marks) out += (out.empty() ? "" : " ") + mark;
    return out;
  }
};

Context::Options robot_options() {
  Context::Options options;
  options.network.name = "robot", options.network.host = "127.0.0.1", options.network.port = 0, options.network.announce = false;
  return options;
}
Context::Options viewer_options(const std::string& name, std::uint16_t port) {
  Context::Options options;
  options.network.name = name, options.network.servers = {"127.0.0.1:" + std::to_string(port)};
  return options;
}

// 느린 연결: 로봇 앞에 서서 초당 rate 바이트만 넘긴다 (방향마다)
class SlowLink {
 public:
  SlowLink(std::uint16_t to, std::size_t rate) : to_(to), rate_(rate) {
    listen_ = ::socket(AF_INET, SOCK_STREAM, 0);
    const int small = 64 * 1024;
    ::setsockopt(listen_, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
    auto address = local(0);
    (void)::bind(listen_, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    (void)::listen(listen_, 4);
    socklen_t size = sizeof(address);
    ::getsockname(listen_, reinterpret_cast<sockaddr*>(&address), &size);
    port = ntohs(address.sin_port);
    accept_ = std::thread([this] {
      for (int in; (in = ::accept(listen_, nullptr, nullptr)) >= 0;) {
        const int out = ::socket(AF_INET, SOCK_STREAM, 0);
        ::setsockopt(out, SOL_SOCKET, SO_RCVBUF, &small_, sizeof(small_));
        auto robot = local(to_);
        if (::connect(out, reinterpret_cast<sockaddr*>(&robot), sizeof(robot)) != 0) { ::close(in), ::close(out); continue; }
        std::lock_guard<std::mutex> lock(mutex_);
        fds_.push_back(in), fds_.push_back(out);
        pumps_.emplace_back([this, in, out] { pump(in, out); });
        pumps_.emplace_back([this, in, out] { pump(out, in); });
      }
    });
  }
  ~SlowLink() {
    ::shutdown(listen_, SHUT_RDWR);
    accept_.join();
    cut();
    for (auto& pump : pumps_) pump.join();
    for (const int fd : fds_) ::close(fd);
    ::close(listen_);
  }
  void cut() {  // 지금 연결을 끊는다. 다시 붙는 것은 받는다
    std::lock_guard<std::mutex> lock(mutex_);
    for (const int fd : fds_) ::shutdown(fd, SHUT_RDWR);
  }
  std::uint16_t port = 0;
  std::atomic<std::size_t> passed{0};

 private:
  static sockaddr_in local(std::uint16_t port) {
    sockaddr_in out{};
    out.sin_family = AF_INET, out.sin_port = htons(port), out.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return out;
  }
  void pump(int from, int to) {
    std::vector<char> buffer(16 * 1024);
    auto due = std::chrono::steady_clock::now();
    for (ssize_t got; (got = ::recv(from, buffer.data(), buffer.size(), 0)) > 0;) {
      due = std::max(due, std::chrono::steady_clock::now()) + std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 * static_cast<double>(got) / static_cast<double>(rate_)));
      std::this_thread::sleep_until(due);
      for (ssize_t at = 0, sent; at < got; at += sent)
        if ((sent = ::send(to, buffer.data() + at, static_cast<std::size_t>(got - at), MSG_NOSIGNAL)) <= 0) return;
      passed += static_cast<std::size_t>(got);
    }
    ::shutdown(to, SHUT_RDWR), ::shutdown(from, SHUT_RDWR);
  }
  const int small_ = 64 * 1024;
  std::uint16_t to_;
  std::size_t rate_;
  int listen_ = -1;
  std::thread accept_;
  std::mutex mutex_;
  std::vector<int> fds_;
  std::vector<std::thread> pumps_;
};

}  // namespace

SRF_TEST(large_message_reaches_each_late_subscriber_exactly_once) {
  Context robot(robot_options());
  const auto port = robot.peer_network()->port();
  Seen local, seen[5];
  auto inside = robot.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { local(got); }, QOS_LATCHED);
  robot.topics().publish("big", cloud(1, 40 * kMega), QOS_LATCHED);  // 한 프레임의 상한 (32 MiB) 보다 크다
  std::vector<std::unique_ptr<Context>> viewers;
  const auto join = [&](int i) {
    viewers.push_back(std::make_unique<Context>(viewer_options("viewer" + std::to_string(i), port)));
    viewers.back()->topics().subscribe<PointCloud2>("big", [&, i](const PointCloud2& got) { seen[i](got); }, QOS_LATCHED);
  };
  for (int i = 0; i < 3; ++i) {  // 차례로
    join(i);
    CHECK(eventually([&] { return !seen[i].all().empty(); }));
  }
  join(3), join(4);  // 거의 동시에
  CHECK(eventually([&] { return !seen[3].all().empty() && !seen[4].all().empty(); }));
  std::this_thread::sleep_for(500ms);
  for (auto& one : seen) CHECK_EQ(std::string("1"), one.all());  // 이미 받은 쪽에 더 가지 않았다
  robot.topics().publish("big", cloud(2, 40 * kMega), QOS_LATCHED);
  for (auto& one : seen) CHECK(eventually([&] { return one.all() == "1 2"; }));
  robot.topics().publish("big", empty("3"), QOS_LATCHED);  // 내렸다: 빈 것
  for (auto& one : seen) CHECK(eventually([&] { return one.all() == "1 2 3"; }));
  std::this_thread::sleep_for(300ms);
  for (auto& one : seen) CHECK_EQ(std::string("1 2 3"), one.all());
  CHECK_EQ(std::string("1 2 3"), local.all());
  viewers.clear();
}

SRF_TEST(large_message_is_shared_not_copied_inside_one_app) {
  Context app(Context::Options{});
  const auto message = std::make_shared<const PointCloud2>(cloud(1, kMega));
  std::atomic<const PointCloud2*> early{nullptr}, late{nullptr};
  auto s1 = app.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { early = &got; }, QOS_LATCHED);
  app.topics().publish<PointCloud2>("big", message, QOS_LATCHED);
  auto s2 = app.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { late = &got; }, QOS_LATCHED);
  CHECK(eventually([&] { return early.load() && late.load(); }));
  CHECK(early.load() == message.get() && late.load() == message.get());
}

SRF_TEST(large_message_replaced_while_sending_never_mixes) {
  Context robot(robot_options());
#ifdef __SANITIZE_THREAD__
  constexpr std::size_t kRate = 4 * kMega;  // 싸고 누르는 것이 느리다: 그 사이 앞의 것이 다 가지 않게
#else
  constexpr std::size_t kRate = 20 * kMega;
#endif
  SlowLink link(robot.peer_network()->port(), kRate);
  Seen seen;
  Context viewer(viewer_options("viewer", link.port));
  viewer.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { seen(got); }, QOS_LATCHED);
  const auto halfway = [&](std::size_t bytes) {
    return eventually([&] {
      const auto now = viewer.peer_network()->incoming();
      return !now.empty() && now[0].topic == "big" && now[0].app == "robot" && now[0].received > bytes && now[0].received < now[0].total;
    });
  };
  const auto next = std::make_shared<const PointCloud2>(cloud(2, 40 * kMega));  // 만드는 사이 앞의 것이 다 가지 않게 미리
  robot.topics().publish("big", cloud(1, 40 * kMega), QOS_LATCHED);
  CHECK(halfway(4 * kMega));
  const auto before = link.passed.load();
  robot.topics().publish("big", next, QOS_LATCHED);
  CHECK(eventually([&] { return seen.all() == "2"; }));  // 옛것은 끝까지 가지 않았다
  CHECK(link.passed.load() - before < 48 * kMega);
  CHECK(viewer.peer_network()->incoming().empty());
  // 도중에 빈 것 (지도를 내렸다): 조각이 아니라 통째로 간다
  robot.topics().publish("big", cloud(3, 40 * kMega), QOS_LATCHED);
  CHECK(halfway(4 * kMega));
  robot.topics().publish("big", empty("4"), QOS_LATCHED);
  CHECK(eventually([&] { return seen.all() == "2 4"; }));
  CHECK(viewer.peer_network()->incoming().empty());
  // 보내는 시간보다 자주 바뀌어도 하나씩은 끝까지 간다
  for (int i = 5; i < 25; ++i) {
    robot.topics().publish("big", cloud(static_cast<std::uint32_t>(i), 8 * kMega), QOS_LATCHED);
    std::this_thread::sleep_for(150ms);
  }
  const auto during = seen.all();
  CHECK(std::count(during.begin(), during.end(), ' ') >= 3);
  CHECK(eventually([&] { return seen.all().ends_with(" 24"); }));
  CHECK(seen.all().find("broken") == std::string::npos);
}

SRF_TEST(large_message_after_a_cut_arrives_once_and_whole) {
  Context robot(robot_options());
  robot.topics().publish("big", cloud(1, 40 * kMega), QOS_LATCHED);
  SlowLink link(robot.peer_network()->port(), 40 * kMega);
  Seen seen;
  Context viewer(viewer_options("viewer", link.port));
  viewer.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { seen(got); }, QOS_LATCHED);
  CHECK(eventually([&] { const auto now = viewer.peer_network()->incoming(); return !now.empty() && now[0].received > 10 * kMega; }));
  link.cut();
  CHECK(eventually([&] { return !seen.all().empty(); }));
  std::this_thread::sleep_for(500ms);
  CHECK_EQ(std::string("1"), seen.all());
}

// 큐의 바이트 상한 (64 MiB) 을 넘는 latched 가 한꺼번에 기다려도 빠지지 않는다. 토큰이 있는 길도
SRF_TEST(large_latched_topics_waiting_together_all_arrive) {
  for (const std::string token : {"", "a-token-long-enough-for-the-check"}) {
    auto options = robot_options();
    options.network.token = token;
    Context robot(options);
    const char* topics[] = {"surface", "mesh", "splats"};
    for (std::uint32_t i = 0; i < 3; ++i) robot.topics().publish(topics[i], cloud(i, 34 * kMega), QOS_LATCHED);
    SlowLink link(robot.peer_network()->port(), 60 * kMega);
    Seen seen[3];
    std::atomic<int> commands{0};
    Context::Options viewer_side;
    viewer_side.network.name = "viewer", viewer_side.network.receive_from_known_apps = true;
    viewer_side.network.add_server("127.0.0.1", link.port, token);
    Context viewer(viewer_side);
    for (int i = 0; i < 3; ++i) viewer.topics().subscribe<PointCloud2>(topics[i], [&, i](const PointCloud2& got) { seen[i](got); }, QOS_LATCHED);
    viewer.topics().subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist&) { ++commands; });
    CHECK(eventually([&] {
      robot.topics().publish("cmd_vel", srf_engine::msgs::Twist{});  // 큐에 새 것이 들어올 때 큰 것이 밀려나지 않나
      return !seen[0].all().empty() && !seen[1].all().empty() && !seen[2].all().empty();
    }));
    for (int i = 0; i < 3; ++i) CHECK_EQ(std::to_string(i), seen[i].all());
    CHECK(commands.load() > 0);
  }
}

// 붙어 구독하는 때와 내는 때가 어떻게 겹쳐도 (싸고 누르는 데 몇십 ms 가 든다) 한 번은 온다
SRF_TEST(large_message_published_while_a_viewer_connects_arrives_once) {
  for (const std::string token : {"", "a-token-long-enough-for-the-check"})
  for (int delay = 0; delay < 40; delay += 2) {
    auto options = robot_options();
    options.network.token = token;
    Context robot(options);
    const auto message = std::make_shared<const PointCloud2>(cloud(1, 3 * kMega));
    Seen seen;
    Context::Options viewer_side;
    viewer_side.network.name = "viewer", viewer_side.network.receive_from_known_apps = true;
    viewer_side.network.add_server("127.0.0.1", robot.peer_network()->port(), token);
    Context viewer(viewer_side);
    viewer.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { seen(got); }, QOS_LATCHED);
    std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    robot.topics().publish("big", message, QOS_LATCHED);
    CHECK(eventually([&] { return !seen.all().empty(); }, 5s));
    std::this_thread::sleep_for(20ms);
    CHECK_EQ(std::string("1"), seen.all());
  }
}

SRF_TEST(large_message_over_the_limit_is_reported) {
  auto options = robot_options();
  options.network.max_message_size = kMega;
  Context robot(options);
  Seen seen;
  Context viewer(viewer_options("viewer", robot.peer_network()->port()));
  viewer.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { seen(got); }, QOS_LATCHED);
  std::atomic<bool> told{false};
  auto health = robot.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& message) {
    for (const auto& status : message.status)
      if (status.name == "network/lost" && status.level == 1 && status.values.at(0).value == "1") told = true;
  });
  robot.topics().publish("big", cloud(1, kMega / 2), QOS_LATCHED);
  CHECK(eventually([&] { return seen.all() == "1"; }));
  robot.topics().publish("big", cloud(2, 2 * kMega), QOS_LATCHED);
  CHECK(eventually([&] { return told.load(); }, 15s));
  // 늦게 온 쪽이 앞의 것을 지금 것으로 받지 않고, 연결은 그대로다
  Seen after;
  Context late(viewer_options("late", robot.peer_network()->port()));
  late.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { after(got); }, QOS_LATCHED);
  CHECK(eventually([&] { return late.peer_network()->peers().size() == 1; }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(std::string(""), after.all());
  robot.topics().publish("big", cloud(3, kMega / 2), QOS_LATCHED);
  CHECK(eventually([&] { return after.all() == "3" && seen.all() == "1 3"; }));
  // 받는 쪽의 상한이 더 작을 때: 그 메시지만 버린다
  auto narrow = viewer_options("narrow", robot.peer_network()->port());
  narrow.network.max_message_size = kMega / 4;
  Seen none;
  std::atomic<int> commands{0};
  Context small(narrow);
  small.topics().subscribe<PointCloud2>("big", [&](const PointCloud2& got) { none(got); }, QOS_LATCHED);
  small.topics().subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist&) { ++commands; });
  CHECK(eventually([&] { robot.topics().publish("cmd_vel", srf_engine::msgs::Twist{}); return commands.load() > 20; }));
  CHECK_EQ(std::string(""), none.all());
}

// 큰 것을 보내는 동안 cmd_vel 이 얼마나 늦나. SRF_LATENCY 를 켜면 조각을 끈 것 (전) 과 여러 속도도 재어 적는다
SRF_TEST(large_message_does_not_hold_back_commands) {
  const bool measure = std::getenv("SRF_LATENCY") != nullptr;
  const auto run = [&](std::size_t rate, std::size_t threshold) {
    auto options = robot_options();
    options.network.fragment_threshold = threshold;
    Context robot(options);
    std::unique_ptr<SlowLink> link;
    if (rate > 0) link = std::make_unique<SlowLink>(robot.peer_network()->port(), rate);
    std::mutex mutex;
    std::vector<double> late;
    std::atomic<bool> done{false}, ready{false};
    Context viewer(viewer_options("viewer", link ? link->port : robot.peer_network()->port()));
    const auto start = std::chrono::steady_clock::now();
    const auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
    viewer.topics().subscribe<PointCloud2>("big", [&](const PointCloud2&) { done = true; }, QOS_LATCHED);
    viewer.topics().subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& got) {
      ready = true;
      std::lock_guard<std::mutex> lock(mutex);
      if (got.linear.x > 0) late.push_back(seconds() - got.linear.x);
    }, srf_engine::QOS_KEEP_ALL);
    const auto command = [&](double at) { srf_engine::msgs::Twist twist; twist.linear.x = at; robot.topics().publish("cmd_vel", twist, srf_engine::QOS_KEEP_ALL); };
    CHECK(eventually([&] { command(0); return ready.load(); }));
    const double begin = seconds();
    robot.topics().publish("big", cloud(1, rate > 0 ? std::min(30 * kMega, rate * 4) : 30 * kMega), QOS_LATCHED);
    int sent = 0;
    while (!done.load() && seconds() - begin < 60) command(seconds()), ++sent, std::this_thread::sleep_for(rate > 0 ? 20ms : 2ms);
    const double took = seconds() - begin;
    CHECK(eventually([&] { std::lock_guard<std::mutex> lock(mutex); return late.size() >= static_cast<std::size_t>(sent); }));
    std::lock_guard<std::mutex> lock(mutex);
    std::sort(late.begin(), late.end());
    if (late.empty()) return 0.0;
    if (measure) std::cout << "    " << (rate > 0 ? std::to_string(rate / kMega) + " MB/s" : std::string("loopback")) << " fragment " << threshold / 1024 << " KiB: 큰 것 " << took << " s, cmd_vel 가운데 "
                           << late[late.size() / 2] * 1e3 << " ms, 가장 늦은 것 " << late.back() * 1e3 << " ms (" << late.size() << ")\n";
    return late.back();
  };
  const std::size_t threshold = srf_engine::net::PeerNetworkOptions{}.fragment_threshold;
  if (measure)
    for (const std::size_t rate : {std::size_t{0}, 20 * kMega, 4 * kMega, kMega})
      for (const std::size_t t : {std::size_t{0}, threshold}) run(rate, t);
#ifdef __SANITIZE_THREAD__
  run(5 * kMega, threshold);  // 느려서 시간은 재지 않는다
#else
  CHECK(run(5 * kMega, threshold) < 1.0);  // 통째로면 4 초
#endif
}

namespace {
using srf_engine::msgs::String;

std::string text(std::size_t bytes) {  // 되풀이되지 않는 글: 자리가 바뀌거나 빠지면 다르다
  const auto from = cloud(7, bytes);
  return {from.data.begin(), from.data.end()};
}
// 부르고 걸린 시간 (초)과 까닭 ("" = 맞는 답)
std::pair<double, std::string> timed_call(Context& context, const std::string& service, const std::string& request, const std::string& want) {
  const auto start = std::chrono::steady_clock::now();
  std::string why;
  try {
    if (context.services().call<String, String>(service, String{request}).data != want) why = "답이 다르다";
  } catch (const std::exception& error) {
    why = error.what();
  }
  return {std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), why};
}
}  // namespace

// 서비스의 큰 요청 · 답: 가고 있는 동안은 rpc_timeout_sec 을 세지 않는다. 중계 App 이 다 받아 다시 보내는 동안도. 답이 없는 것 · 끊긴 것은 제때 실패한다
SRF_TEST(large_service_waits_while_data_moves) {
#ifdef __SANITIZE_THREAD__
  const std::size_t size = 2 * kMega;
#else
  const std::size_t size = 6 * kMega;
#endif
  const std::string big = text(size);
  for (const std::string token : {"", "a-token-long-enough-for-the-check"})
    for (const bool relayed : {false, true}) {
      auto options = robot_options();
      options.network.token = token;
      Context robot(options);
      std::atomic<bool> leave{false};
      auto get = robot.services().create_service<String, String>("get", [&](const String&) { return String{big}; });
      auto put = robot.services().create_service<String, String>("put", [&](const String& got) { return String{got.data == big ? "ok" : "broken"}; });
      auto never = robot.services().create_service<String, String>("never", [&](const String&) {
        while (!leave) std::this_thread::sleep_for(5ms);
        return String{};
      });
      SlowLink first(robot.peer_network()->port(), size / 2);  // 2 초쯤
      Context::Options middle_options;
      middle_options.network.name = "middle", middle_options.network.host = "127.0.0.1", middle_options.network.port = 0, middle_options.network.announce = false, middle_options.network.relay = true;
      middle_options.network.add_server("127.0.0.1", first.port, token);
      std::unique_ptr<Context> middle;
      std::unique_ptr<SlowLink> second;
      if (relayed) middle = std::make_unique<Context>(middle_options), second = std::make_unique<SlowLink>(middle->peer_network()->port(), size / 2);
      Context::Options viewer_side;
      viewer_side.network.name = "viewer", viewer_side.network.rpc_timeout_sec = 1.0;
      viewer_side.network.add_server("127.0.0.1", relayed ? second->port : first.port, relayed ? "" : token);
      if (relayed && !token.empty()) viewer_side.network.add_app("robot", token);
      Context viewer(viewer_side);
      CHECK(eventually([&] { return timed_call(viewer, "put", big.substr(0, 10), "broken").second.empty(); }, 10s));

      const auto got = timed_call(viewer, "get", "", big);
      CHECK_EQ(std::string(), got.second);
      CHECK(got.first > 1.2);  // rpc_timeout_sec 보다 오래 걸렸다
      const auto sent = timed_call(viewer, "put", big, "ok");
      CHECK_EQ(std::string(), sent.second);
      CHECK(sent.first > 1.2);

      // 큰 답이 가는 동안 작은 부름은 그 뒤에 서지 않는다
      std::pair<double, std::string> behind;
      std::thread large([&] { behind = timed_call(viewer, "get", "", big); });
      std::this_thread::sleep_for(300ms);
      const auto small = timed_call(viewer, "put", "x", "broken");
      CHECK_EQ(std::string(), small.second);
      large.join();
      CHECK_EQ(std::string(), behind.second);
#ifndef __SANITIZE_THREAD__
      CHECK(small.first < 0.8);
#endif

      // 가다가 끊겼다: 마지막 기척 뒤 rpc_timeout_sec 만
      std::thread cut([&] { std::this_thread::sleep_for(700ms), first.cut(); });
      const auto broken = timed_call(viewer, "get", "", big);
      cut.join();
      CHECK(!broken.second.empty() && broken.first < 3.5);

      // 답이 아예 안 온다: 지금처럼 제때
      CHECK(eventually([&] { return timed_call(viewer, "put", "x", "broken").second.empty(); }, 10s));
      const auto silent = timed_call(viewer, "never", "", "");
      leave = true;
      CHECK(silent.second.ends_with(" timeout"));
      CHECK(silent.first > 0.9 && silent.first < 1.8);
    }
}

SRF_TEST(large_service_over_the_limit_says_so) {
  auto options = robot_options();
  options.network.max_message_size = kMega;
  Context robot(options);
  auto get = robot.services().create_service<String, String>("get", [&](const String&) { return String{text(2 * kMega)}; });
  auto side = viewer_options("viewer", robot.peer_network()->port());
  side.network.max_message_size = kMega;
  Context viewer(side);
  std::string why;
  CHECK(eventually([&] { why = timed_call(viewer, "get", "", "").second; return why.find("max_message_size") != std::string::npos; }, 5s));
  CHECK(timed_call(viewer, "get", text(2 * kMega), "").second.find("max_message_size") != std::string::npos);
}
