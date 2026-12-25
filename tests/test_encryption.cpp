// 연결 암호화: 기록 (net_protocol.hpp 의 CipherState 를 준 쓰기 · 읽기) 과, 길에서 바이트를 보고 바꾸는 쪽
#include <arpa/inet.h>
#include <netinet/in.h>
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

#include "../src/net/noise.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::Context;
using srf_engine::msgs::String;

namespace {

using Bytes = std::vector<std::uint8_t>;
using Shared = std::shared_ptr<const Frame>;

struct Sockets {
  int fd[2] = {-1, -1};
  Sockets() { CHECK(::socketpair(AF_UNIX, SOCK_STREAM, 0, fd) == 0); }
  ~Sockets() { ::close(fd[0]), ::close(fd[1]); }
};
Shared frame(std::size_t size, std::uint8_t seed) {
  Frame out{kFramePeerTopic, "topic_" + std::to_string(seed), Kind::String, Bytes(size)};
  for (std::size_t i = 0; i < size; ++i) out.payload[i] = static_cast<std::uint8_t>(i * 7 + seed);
  return std::make_shared<const Frame>(std::move(out));
}
bool same(const Frame& a, const Frame& b) { return a.type == b.type && a.topic == b.topic && a.kind == b.kind && a.payload == b.payload; }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 10000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return done();
}

// 바이트를 그대로 잇는 중계: 지나간 것을 적고, change 가 바꾼다 (from_client, 이 방향의 몇째 바이트부터인가, 바이트들)
struct Pipe {
  using Change = std::function<void(bool, std::size_t, Bytes&)>;
  int listener = ::socket(AF_INET, SOCK_STREAM, 0);
  std::uint16_t port = 0;
  std::atomic<bool> stop{false};
  std::atomic<int> connections{0};
  std::mutex mutex;
  Bytes up, down;  // 붙은 쪽 → 서버, 서버 → 붙은 쪽
  std::thread worker;
  Pipe(std::uint16_t target, Change change = {}) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && ::listen(listener, 4) == 0);
    socklen_t size = sizeof(address);
    ::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size);
    port = ntohs(address.sin_port);
    address.sin_port = htons(target);
    worker = std::thread([this, address, change] {
      while (!stop) {
        const int client = ::accept(listener, nullptr, nullptr);
        if (client < 0) return;
        const int server = ::socket(AF_INET, SOCK_STREAM, 0);
        ++connections;
        if (::connect(server, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0) {
          std::thread back([&] { pump(server, client, false, change); });
          pump(client, server, true, change);
          back.join();
        }
        ::close(client), ::close(server);
      }
    });
  }
  void pump(int from, int to, bool from_client, const Change& change) {
    Bytes buffer(65536);
    for (std::size_t at = 0; !stop;) {
      timeval wait{0, 100000};
      ::setsockopt(from, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
      const ssize_t got = ::recv(from, buffer.data(), buffer.size(), 0);
      if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) continue;
      if (got <= 0) break;
      Bytes some(buffer.begin(), buffer.begin() + got);
      if (change) change(from_client, at, some);
      at += static_cast<std::size_t>(got);
      {
        std::lock_guard<std::mutex> lock(mutex);
        auto& seen = from_client ? up : down;
        seen.insert(seen.end(), some.begin(), some.end());
      }
      if (::send(to, some.data(), some.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(some.size())) break;
    }
    ::shutdown(from, SHUT_RDWR), ::shutdown(to, SHUT_RDWR);
  }
  bool saw(const std::string& text) {
    std::lock_guard<std::mutex> lock(mutex);
    return std::string(up.begin(), up.end()).find(text) != std::string::npos || std::string(down.begin(), down.end()).find(text) != std::string::npos;
  }
  ~Pipe() {
    stop = true;
    ::shutdown(listener, SHUT_RDWR);
    worker.join();
    ::close(listener);
  }
};

Context::Options robot_side(bool encrypt = true) {
  Context::Options options;
  options.network.name = "robot", options.network.host = "127.0.0.1", options.network.announce = false, options.network.encrypt = encrypt, options.network.security = true;
  options.network.secret_key = secret_key("robot");
  options.network.add_client("viz", public_key("viz"));
  return options;
}
Context::Options viz_side(std::uint16_t port, bool encrypt = true) {
  Context::Options options;
  options.network.name = "viz", options.network.encrypt = encrypt, options.network.trust_known_apps = true, options.network.security = true;
  options.network.secret_key = secret_key("viz");
  options.network.add_server("127.0.0.1", port, public_key("robot"));
  return options;
}
std::uint16_t port(Context& context) { return context.peer_network()->port(); }

}  // namespace

// 크고 작은 프레임 · 조각 · 다 못 보내고 남은 것이 섞여도 차례대로 온다
SRF_TEST(encrypted_frames_fragments_and_leftovers_arrive_in_order) {
  Sockets sockets;
  const int small = 8192;
  ::setsockopt(sockets.fd[0], SOL_SOCKET, SO_SNDBUF, &small, sizeof(small));
  const Key key = random_key();
  CipherState out(key), in(key);
  std::vector<Shared> all;
  for (const std::size_t size : {std::size_t{0}, std::size_t{1}, std::size_t{100}, kMaxRecord - 20, kMaxRecord, std::size_t{70000}, std::size_t{300000}, std::size_t{3}}) all.push_back(frame(size, static_cast<std::uint8_t>(all.size())));
  std::vector<Shared> many;
  for (int i = 0; i < 600; ++i) many.push_back(frame(static_cast<std::size_t>(i % 40), static_cast<std::uint8_t>(i)));
  std::thread writer([&] {
    Bytes rest;
    int partial = 0;
    for (const auto& one : all) {
      const auto result = try_write_frame(sockets.fd[0], one, rest, &out);
      CHECK(result != TryWrite::Error);
      if (result == TryWrite::Partial) ++partial, CHECK(write_bytes(sockets.fd[0], rest));
    }
    CHECK(partial > 0);
    CHECK(write_frames(sockets.fd[0], many, &out));
    for (std::size_t at = 0; at < 300000; at += 65536) CHECK(write_fragment(sockets.fd[0], kFramePeerFragment, *all[6], 9, at, std::min<std::size_t>(65536, 300000 - at), &out));
    CHECK(write_frames(sockets.fd[0], {all[2]}, &out));
  });
  FrameReader reader(sockets.fd[1]);
  CHECK(reader.decrypt_with(in));
  Frame got;
  for (const auto& one : all) CHECK(reader.read(got) && same(got, *one));
  for (const auto& one : many) CHECK(reader.read(got) && same(got, *one));
  Bytes joined;
  while (joined.size() < 300000 && reader.read(got)) joined.insert(joined.end(), got.payload.begin() + 13, got.payload.end());
  CHECK(joined == all[6]->payload);
  CHECK(reader.read(got) && same(got, *all[2]) && !reader.broken());
  writer.join();
}

// 기록을 바꾸거나, 빼거나, 두 번 보내거나, 차례를 바꾸면 거기서 끊긴다. 확인 전에 끼워 넣은 맨글도
SRF_TEST(encrypted_records_cannot_be_changed_dropped_repeated_or_swapped) {
  const Key key = random_key();
  const auto record = [](CipherState& cipher, std::uint8_t seed) {
    Sockets sockets;
    CHECK(write_frames(sockets.fd[0], {frame(50, seed)}, &cipher));
    Bytes bytes(4096);
    bytes.resize(static_cast<std::size_t>(::recv(sockets.fd[1], bytes.data(), bytes.size(), 0)));
    return bytes;
  };
  const auto arrives = [&](const std::vector<Bytes>& records) {  // 온전히 온 프레임 수
    Sockets sockets;
    for (const auto& bytes : records) CHECK(::send(sockets.fd[0], bytes.data(), bytes.size(), 0) == static_cast<ssize_t>(bytes.size()));
    ::shutdown(sockets.fd[0], SHUT_WR);
    CipherState in(key);
    FrameReader reader(sockets.fd[1]);
    CHECK(reader.decrypt_with(in));
    int count = 0;
    for (Frame got; reader.read(got);) ++count;
    return count;
  };
  CipherState out(key);
  const Bytes a = record(out, 1), b = record(out, 1), c = record(out, 1);
  CHECK(a != b && b != c);
  CHECK(arrives({a, b, c}) == 3 && arrives({a, c}) == 1 && arrives({a, a, b}) == 1 && arrives({b, a}) == 0 && arrives({a, c, b}) == 1);
  for (std::size_t at = 0; at < a.size(); at += 3) {
    auto changed = a;
    changed[at] ^= 1;
    CHECK_EQ(0, arrives({changed, b, c}));
  }
  Sockets sockets;
  CHECK(write_frames(sockets.fd[0], {frame(5, 1), frame(5, 2)}));  // 첫 맨글 뒤에 하나 더 붙여 보냈다
  FrameReader reader(sockets.fd[1]);
  Frame got;
  CipherState in(key);
  CHECK(reader.read(got) && !reader.decrypt_with(in));
}

// 길에서 엿들으면 토픽 이름도 내용도 안 보인다. 끄면 보인다 (이 시험이 정말 보고 있다는 뜻)
SRF_TEST(encrypted_link_shows_nothing_on_the_wire) {
  for (const bool encrypt : {true, false}) {
    Context robot(robot_side(encrypt));
    Pipe pipe(port(robot));
    Context viz(viz_side(pipe.port, encrypt));
    std::atomic<int> got{0};
    auto sub = viz.topics().subscribe<String>("plain_topic_name", [&](const String& m) { got += m.data == "plain message text"; }, srf_engine::QOS_KEEP_ALL);
    auto service = robot.services().create_service<String, String>("plain_service_name", [](const String& m) { return m; });
    CHECK(eventually([&] { robot.topics().publish("plain_topic_name", String{"plain message text"}, srf_engine::QOS_KEEP_ALL); return got > 3; }));
    CHECK(eventually([&] { try { return viz.services().call<String, String>("plain_service_name", String{"plain request"}).data == "plain request"; } catch (const std::exception&) { return false; } }));
    CHECK_EQ(1, pipe.connections.load());
    for (const char* text : {"plain_topic_name", "plain message text", "plain_service_name", "plain request", "srf/apps", "__subscribe"}) CHECK_EQ(!encrypt, pipe.saw(text));
    CHECK(pipe.saw("__hello") && !pipe.saw("srf-secret-key"));
  }
}

// 한 바이트를 바꾸면 그 연결만 끊기고, 바뀐 것은 오지 않고, 다시 붙는다
SRF_TEST(encrypted_link_drops_on_tampering_and_comes_back) {
  Context robot(robot_side());
  std::atomic<bool> bad{false};
  Pipe pipe(port(robot), [&](bool from_client, std::size_t, Bytes& bytes) {
    if (!from_client && bad.exchange(false)) bytes[bytes.size() / 2] ^= 1;
  });
  Context viz(viz_side(pipe.port));
  std::atomic<int> got{0}, wrong{0};
  auto sub = viz.topics().subscribe<String>("said", [&](const String& m) { ++(m.data == "right" ? got : wrong); }, srf_engine::QOS_KEEP_ALL);
  const auto works = [&] {
    const int before = got;
    return eventually([&] { robot.topics().publish("said", String{"right"}, srf_engine::QOS_KEEP_ALL); return got > before + 3; });
  };
  CHECK(works());
  bad = true;
  CHECK(eventually([&] { robot.topics().publish("said", String{"right"}, srf_engine::QOS_KEEP_ALL); return pipe.connections == 2; }));
  CHECK(works());
  CHECK_EQ(0, wrong.load());
}

// hello 의 글을 길에서 바꾸면 (이름 · 암호화를 끄게) 맨글로 낮추지 않고 붙지 않는다
SRF_TEST(encrypted_link_cannot_be_talked_down) {
  for (const std::string& text : {std::string("encrypt=1"), std::string("name=viz"), std::string("pack=zstd")}) {
    Context robot(robot_side());
    Pipe pipe(port(robot), [&](bool from_client, std::size_t, Bytes& bytes) {  // 양쪽의 hello 에서
      std::string all(bytes.begin(), bytes.end());
      if (const auto at = all.find(text); at != std::string::npos && (from_client || text != "name=viz")) all[at + text.size() - 1] = text == "encrypt=1" ? '0' : 'x', bytes.assign(all.begin(), all.end());
    });
    Context viz(viz_side(pipe.port));
    CHECK(eventually([&] { return pipe.connections >= 2; }));
    CHECK(robot.peer_network()->peers().empty() && viz.peer_network()->peers().empty());
  }
}

// 엿들은 연결의 앞부분 (__auth 1 까지, 그리고 그 뒤 전부) 을 그대로 다시 보내도 붙지 못한다
SRF_TEST(recorded_link_cannot_be_replayed) {
  for (const bool encrypt : {true, false}) {
    Context robot(robot_side(encrypt));
    std::atomic<int> got{0};
    auto sub = robot.topics().subscribe<String>("cmd_vel", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
    Bytes recorded;
    {
      Pipe pipe(port(robot));
      Context viz(viz_side(pipe.port, encrypt));
      CHECK(eventually([&] { viz.topics().publish("cmd_vel", String{"go"}, srf_engine::QOS_KEEP_ALL); return got > 3; }));
      std::lock_guard<std::mutex> lock(pipe.mutex);
      recorded = pipe.up;
    }
    CHECK(eventually([&] { return robot.peer_network()->peers().empty(); }));
    const int before = got;
    sockaddr_in address{};
    address.sin_family = AF_INET, address.sin_port = htons(port(robot)), address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    (void)::send(fd, recorded.data(), recorded.size(), MSG_NOSIGNAL);
    for (int i = 0; i < 30; ++i) CHECK(robot.peer_network()->peers().empty()), std::this_thread::sleep_for(10ms);
    CHECK_EQ(before, got.load());
    ::close(fd);
  }
}

// 번호가 한 번이라도 되풀이되거나 어긋나면 끊긴다: 여러 스레드가 크고 작은 것을 몰아 보내고 받는 쪽은 느리다
SRF_TEST(encrypted_link_survives_many_threads_and_a_slow_reader) {
  auto options = robot_side();
  options.network.socket_send_buffer = 8192;
  options.network.compression_level = 0;
  Context robot(options);
  Pipe pipe(port(robot), [](bool from_client, std::size_t at, Bytes&) {
    if (!from_client && at % 7 == 0) std::this_thread::sleep_for(2ms);
  });
  auto side = viz_side(pipe.port);
  side.network.compression_level = 0;
  Context viz(side);
  constexpr int kThreads = 4, kEach = 300;
  std::atomic<int> got[kThreads] = {}, large{0}, broken{0};
  std::vector<srf_engine::Subscription<String>> subs;
  for (int i = 0; i < kThreads; ++i)
    subs.push_back(viz.topics().subscribe<String>("small_" + std::to_string(i), [&, i](const String& m) { broken += std::stoi(m.data) != got[i], ++got[i]; }, srf_engine::QOS_KEEP_ALL));
  const std::string big(1 << 20, 'b');
  subs.push_back(viz.topics().subscribe<String>("large", [&](const String& m) { broken += m.data != big, ++large; }, srf_engine::QOS_KEEP_ALL));
  std::atomic<int> ready{0};
  auto hello = viz.topics().subscribe<String>("start", [&](const String&) { ++ready; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { robot.topics().publish("start", String{"s"}, srf_engine::QOS_KEEP_ALL); return ready > 0; }));
  std::this_thread::sleep_for(200ms);
  std::vector<std::thread> threads;
  for (int i = 0; i < kThreads; ++i)
    threads.emplace_back([&, i] {
      for (int n = 0; n < kEach; ++n) {
        robot.topics().publish("small_" + std::to_string(i), String{std::to_string(n)}, srf_engine::QOS_KEEP_ALL);
        if (n % 10 == 0) std::this_thread::sleep_for(1ms);
      }
    });
  for (int n = 0; n < 4; ++n) robot.topics().publish("large", String{big}, srf_engine::QOS_KEEP_ALL);
  for (auto& thread : threads) thread.join();
  CHECK(eventually([&] {
    for (const auto& count : got) if (count < kEach) return false;
    return large == 4;
  }, 30s));
  CHECK_EQ(0, broken.load());
  CHECK_EQ(1, pipe.connections.load());
}

// 적어 둔 서버의 공개키를 대기만 하는 가짜: 붙지 않고, 아무것도 보내지 않는다
SRF_TEST(fake_server_that_only_knows_the_public_key_gets_nothing) {
  const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET, address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  CHECK(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && ::listen(listener, 1) == 0);
  socklen_t size = sizeof(address);
  ::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size);
  Context viz(viz_side(ntohs(address.sin_port)));
  const int fd = ::accept(listener, nullptr, nullptr);
  const auto say = [&](const std::string& topic, const std::string& text) { return write_frames(fd, {std::make_shared<const Frame>(Frame{kFramePeerControl, topic, Kind::String, {text.begin(), text.end()}})}); };
  CHECK(say("__hello", "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nauth=1\nname=robot\nid=5\npack=zstd\nencrypt=1\nkey=" + public_key("robot")));
  timeval wait{3, 0};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
  FrameReader reader(fd);
  Frame got;
  CHECK(reader.read(got) && got.topic == "__hello" && reader.read(got) && got.topic == "__auth");
  CHECK(std::string(got.payload.begin(), got.payload.end()).find("viz") == std::string::npos);
  CHECK(say("__auth", std::string(48, 'z')));
  CHECK(!reader.read(got));
  CHECK(viz.peer_network()->peers().empty());
  ::close(fd), ::close(listener);
}
