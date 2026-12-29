// 켜진 채로 서버를 더하고 · 빼고 · 옮긴다 (nodes::AppNode, PeerNetwork::add_server …)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/app.hpp"
#include "srf_engine/nodes/app_node.hpp"
#include "srf_engine/util/json.hpp"
#include "test_console.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::App;
using srf_engine::Context;
using srf_engine::Json;
using srf_engine::msgs::Empty;
using srf_engine::msgs::ServerRequest;
using srf_engine::msgs::String;
using srf_engine::msgs::TriggerResponse;

namespace {

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

PeerNetworkOptions options(const std::string& name, const std::vector<std::string>& lets) {
  PeerNetworkOptions out;
  out.name = name;
  out.host = "127.0.0.1";
  out.announce = false;
  out.security = true;
  out.secret_key = secret_key(name);
  for (const auto& who : lets) out.add_client(who, public_key(who));
  return out;
}
PeerNetworkOptions hub(const std::string& name) {  // 로봇과 PC 가 만나는 곳
  auto out = options(name, {"robot", "robot2", "pc", "hub_a", "hub_b"});
  out.relay.enabled = true;
  return out;
}
PeerNetworkOptions with_server(PeerNetworkOptions out, App& server) {
  out.add_server("127.0.0.1", server.context().peer_network()->port(), public_key(server.context().name()));
  return out;
}
std::uint16_t port(App& app) { return app.context().peer_network()->port(); }
std::set<std::string> attached(App& app) {
  std::set<std::string> out;
  for (const auto& peer : app.context().peer_network()->peers()) out.insert(peer.name);
  return out;
}
Json about(App& app) { return *Json::parse(app.context().services().call<Empty, String>("srf/apps/" + app_tag("", app.context().id(), 16).substr(1), {}).data); }

template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return done();
}

ServerRequest to(App& server, const std::string& key = {}) { return {"127.0.0.1", port(server), key.empty() ? public_key(server.context().name()) : key}; }

// PC: 로봇의 문을 부른다
struct Pc {
  App app;
  explicit Pc(PeerNetworkOptions given) : app(nullptr, [&] {
    given.trust_known_apps = true;
    for (const char* robot : {"robot", "robot2"}) given.add_app(robot, public_key(robot));
    return given;
  }()) {}
  TriggerResponse ask(const std::string& what, const ServerRequest& request, const std::string& robot = "robot") {
    try {
      return app.context().services().call<ServerRequest, TriggerResponse>("app/" + what + "_server", request, app_named(robot));
    } catch (const std::exception& error) {
      return {false, std::string("! ") + error.what()};
    }
  }
  bool reaches(const std::string& robot) {
    return eventually([&] { return has(ask("remove", {"127.0.0.1", 1, ""}, robot).message, "그런 서버가 없다"); });
  }
};

// 받아 주기만 하고 아무 말도 안 하는 곳
struct Silent {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  std::uint16_t port = 0;
  Silent() {
    sockaddr_in address{};
    address.sin_family = AF_INET, address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(address);
    CHECK(::bind(fd, reinterpret_cast<sockaddr*>(&address), size) == 0 && ::listen(fd, 8) == 0 && ::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size) == 0);
    port = ntohs(address.sin_port);
  }
  ~Silent() { ::close(fd); }
};

}  // namespace

SRF_TEST(app_node_takes_only_add_server_with_security_off) {
  App on(nullptr, options("robot", {"pc"}));
  CHECK(on.nodes().empty() && on.context().services().has_service("app/add_server") && on.context().services().has_service("app/move_server"));
  CHECK_EQ(0.0, about(on)["receives"].as_double());  // 중계만 하는 App 은 여전히 명령을 받는 App 이 아니다
  auto off = options("robot", {"pc"});
  off.security = false;
  App open(nullptr, off), alone;
  PeerNetworkOptions unsaid;
  unsaid.host = "127.0.0.1", unsaid.announce = false;
  App plain(nullptr, unsaid);  // 말이 없으면 끔이다
  for (App* app : {&open, &plain}) {
    auto& services = app->context().services();
    CHECK(services.has_service("app/add_server"));
    for (const char* closed : {"app/remove_server", "app/move_server", "app/connect_server", "app/disconnect_server", "app/return_server", "app/set_fallback", "app/set_relay"}) CHECK(!services.has_service(closed));
    CHECK(app->context().peer_network()->public_key().empty());
  }
  CHECK_EQ(0.0, about(plain)["receives"].as_double());
  CHECK_EQ(public_key("robot"), on.context().peer_network()->public_key());
  CHECK(!alone.context().services().has_service("app/add_server"));
  bool refused = false;
  try { srf_engine::nodes::AppNode node(alone.context()); } catch (const std::invalid_argument&) { refused = true; }  // 네트워크가 없는 앱이 손으로 만들어도
  CHECK(refused);
}

// 보안을 끈 App 들: 붙기만 하던 App (viz) 이 켜진 채로 문을 열고 "나에게 붙어라" 고 한다
SRF_TEST(app_node_attaches_to_a_door_that_opened_later) {
  const auto plain = [](const char* name) {
    PeerNetworkOptions out;
    out.name = name, out.standby = true, out.announce = false;
    return out;
  };
  auto door = plain("robot");
  door.host = "127.0.0.1";
  App robot(nullptr, door), viewer(nullptr, plain("viewer"));  // viewer: 서버도 문도 없이 켰다
  auto& network = *viewer.context().peer_network();
  CHECK(network.running() && network.port() == 0 && about(viewer)["listen"].as_int() == 0);
  network.add_server({"127.0.0.1:" + std::to_string(port(robot))});
  network.listen("127.0.0.1");
  const auto opened = network.port();
  CHECK(opened != 0 && about(viewer)["listen"].as_int() == opened);
  network.listen("127.0.0.1");  // 이미 열려 있다
  CHECK_EQ(opened, network.port());
  TriggerResponse answer;
  CHECK(eventually([&] {
    try { answer = viewer.context().services().call<ServerRequest, TriggerResponse>("app/add_server", {"127.0.0.1", opened, ""}, app_named("robot")); } catch (const std::exception&) {}
    return answer.success;
  }));
  CHECK_EQ(std::size_t{1}, about(robot)["servers"].as_array().size());
  bool taken = false;
  try { network.listen("127.0.0.1"), robot.context().peer_network()->listen("127.0.0.1", opened); } catch (const std::exception&) { taken = true; }
  CHECK(!taken);  // robot 의 문은 이미 열려 있다: 그대로
  App late(nullptr, plain("late"));
  try { late.context().peer_network()->listen("127.0.0.1", opened); } catch (const std::exception&) { taken = true; }
  CHECK(taken && late.context().peer_network()->port() == 0);  // 남이 쓰는 포트
}

SRF_TEST(app_node_adds_and_removes_a_server) {
  App a(nullptr, hub("hub_a")), b(nullptr, hub("hub_b"));
  App robot(nullptr, with_server(options("robot", {"pc"}), a));
  Pc pc(with_server(options("pc", {}), a));
  CHECK(pc.reaches("robot"));
  const auto added = pc.ask("add", to(b));
  CHECK(added.success && has(added.message, "After a restart"));
  CHECK(attached(b) == std::set<std::string>{"robot"});  // 답이 왔으면 이미 붙어 있다
  CHECK_EQ(std::size_t{2}, about(robot)["servers"].as_array().size());
  const auto again = pc.ask("add", to(b));
  CHECK(!again.success && has(again.message, "이미 있음"));
  CHECK(pc.ask("remove", to(b)).success);
  CHECK(eventually([&] { return attached(b).empty(); }));
  std::this_thread::sleep_for(1500ms);  // 다시 붙지 않는다
  CHECK(attached(b).empty() && attached(a) == (std::set<std::string>{"robot", "pc"}));
  CHECK(has(pc.ask("remove", to(b)).message, "그런 서버가 없다"));
  CHECK(pc.ask("add", to(b)).success);  // 뺐던 것을 다시
}

SRF_TEST(app_node_says_why_it_could_not_attach) {
  std::string log;
  std::vector<std::string> said;
  {
    Console console;
    App a(nullptr, hub("hub_a")), closed(nullptr, options("closed", {"pc"}));
    auto off = options("open", {});
    off.security = false;
    App open(nullptr, off);
    App robot(nullptr, with_server(options("robot", {"pc"}), a));
    Pc pc(with_server(options("pc", {}), a));
    CHECK(pc.reaches("robot"));
    const auto refused = [&](const ServerRequest& request, const char* why) {
      const auto start = std::chrono::steady_clock::now();
      const auto reply = pc.ask("add", request);
      said.push_back(reply.message);
      CHECK(!reply.success && has(reply.message, why));
      CHECK(std::chrono::steady_clock::now() - start < 4s);
      CHECK_EQ(std::size_t{1}, about(robot)["servers"].as_array().size());  // 못 붙은 것은 남지 않는다
    };
    std::uint16_t nobody = 0;
    { nobody = Silent().port; }
    Silent silent;
    refused({"127.0.0.1", nobody, public_key("x")}, "닿지 않음");
    refused(to(a, public_key("x")), "이미 있음");
    refused(to(closed, public_key("x")), "열쇠가 다름");
    refused(to(closed), "받아 주지 않음");  // 그 App 의 목록에 robot 이 없다
    refused(to(open), "받아 주지 않음");    // 그 App 은 보안을 껐다
    refused({"127.0.0.1", silent.port, public_key("x")}, "시간 초과");
    refused({"127.0.0.1", port(robot), public_key("robot")}, "자기 자신");
    refused({"127.0.0.1", 0, public_key("x")}, "wrong address");
    refused({"", 9000, public_key("x")}, "wrong address");
    refused({"a b", 9000, public_key("x")}, "wrong address");
    refused({"127.0.0.1", port(closed), ""}, "public key");
    refused({"127.0.0.1", port(closed), "garbage-value"}, "public key");
    refused({"127.0.0.1", port(closed), secret_key("x")}, "public key");  // 비밀키를 잘못 넣었다
    CHECK(attached(a) == (std::set<std::string>{"robot", "pc"}));
    const auto relay = pc.app.context().services().call<srf_engine::msgs::RelayRequest, TriggerResponse>("app/set_relay", {true, {"viz:panel"}, {}, false}, app_named("robot"));
    CHECK(!relay.success && has(relay.message, "viz:panel"));  // 넘겨주기는 App 만 고른다
    log = console.text();
  }
  for (const auto& text : {log, [&] { std::string all; for (const auto& one : said) all += one; return all; }()})
    CHECK(!has(text, "secret_key:") && !has(text, secret_key("x").substr(15, 12)) && !has(text, "garbage-value"));
}

SRF_TEST(app_node_moves_a_robot_to_another_server) {
  App a(nullptr, hub("hub_a")), b(nullptr, hub("hub_b"));
  App robot(nullptr, with_server(options("robot", {"pc", "hub_a", "hub_b"}), a)), robot2(nullptr, with_server(options("robot2", {"pc"}), a));
  Pc pc(with_server(with_server(options("pc", {}), a), b));
  std::atomic<int> got{0};
  auto sub = pc.app.context().topics().subscribe<String>("scan", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  std::atomic<bool> done{false};
  std::thread talking([&] {
    while (!done) robot.context().topics().publish("scan", String{"s"}, srf_engine::QOS_KEEP_ALL), std::this_thread::sleep_for(10ms);
  });
  CHECK(pc.reaches("robot") && pc.reaches("robot2") && eventually([&] { return got > 0; }));

  const auto wrong = pc.ask("move", to(b, public_key("x")));  // 못 옮기면 옛 서버에 그대로
  CHECK(!wrong.success && has(wrong.message, "열쇠가 다름"));
  int before = got;
  CHECK(attached(a) == (std::set<std::string>{"robot", "robot2", "pc"}) && eventually([&] { return got > before + 5; }));

  const auto moved = pc.ask("move", to(b));  // 이 답은 옛 서버를 거쳐 온다
  CHECK(moved.success && has(moved.message, "does not go back"));
  CHECK(attached(b).count("robot") == 1);
  CHECK(eventually([&] { return attached(a) == (std::set<std::string>{"robot2", "pc"}); }));  // 고른 App 만 옮겼다
  before = got;
  CHECK(eventually([&] { return got > before + 5; }));
  CHECK_EQ(std::size_t{1}, about(robot)["servers"].as_array().size());

  auto same = to(b);  // 같은 App 의 다른 주소로
  same.host = "localhost";
  CHECK(pc.reaches("robot") && pc.ask("move", same).success);
  before = got;
  CHECK(eventually([&] { return got > before + 5; }));
  std::this_thread::sleep_for(1500ms);
  CHECK(attached(b) == (std::set<std::string>{"robot", "pc"}));

  CHECK(pc.ask("add", to(a)).success);  // 서버가 둘이면 어느 것을 옮길지 모른다
  CHECK(has(pc.ask("move", to(b)).message, "하나일 때만"));
  done = true;
  talking.join();
}

SRF_TEST(app_node_does_not_hold_other_services_back) {
  App a(nullptr, hub("hub_a"));
  App robot(nullptr, with_server(options("robot", {"pc"}), a));
  auto stop = robot.context().services().create_service<String, String>("stop", [](const String& m) { return m; });
  Pc pc(with_server(options("pc", {}), a));
  CHECK(pc.reaches("robot"));
  Silent silent;
  TriggerResponse moved;
  std::thread moving([&] { moved = pc.ask("move", {"127.0.0.1", silent.port, public_key("x")}); });
  std::this_thread::sleep_for(300ms);
  auto slowest = 0ms;
  for (int i = 0; i < 20; ++i) {
    const auto start = std::chrono::steady_clock::now();
    CHECK_EQ(std::string("now"), (pc.app.context().services().call<String, String>("stop", String{"now"}, app_named("robot")).data));
    slowest = std::max(slowest, std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start));
    std::this_thread::sleep_for(50ms);
  }
  moving.join();
  CHECK(!moved.success && has(moved.message, "시간 초과"));
  CHECK(slowest < 100ms);
}

SRF_TEST(removing_a_server_while_it_attaches_stops_it) {
  App robot(nullptr, options("robot", {"pc"}));
  auto& network = *robot.context().peer_network();
  Silent silent;
  const std::string address = "127.0.0.1:" + std::to_string(silent.port);
  std::string why;
  const auto start = std::chrono::steady_clock::now();
  std::thread adding([&] {
    try {
      network.add_server({address, public_key("x")});
    } catch (const std::exception& error) {
      why = error.what();
    }
  });
  CHECK(eventually([&] { return !about(robot)["servers"].as_array().empty(); }));
  network.remove_server(address);
  adding.join();
  CHECK(has(why, "붙는 동안 뺐다") && std::chrono::steady_clock::now() - start < 2s);
  CHECK(about(robot)["servers"].as_array().empty());
}

// 서로가 서로의 서버: 고리가 생겨도 한 번씩만 온다
SRF_TEST(servers_added_in_a_loop_deliver_once) {
  App a(nullptr, hub("hub_a")), b(nullptr, hub("hub_b"));
  a.context().peer_network()->add_server({"127.0.0.1:" + std::to_string(port(b)), public_key("hub_b")});
  b.context().peer_network()->add_server({"127.0.0.1:" + std::to_string(port(a)), public_key("hub_a")});
  std::atomic<int> got{0};
  auto sub = b.context().topics().subscribe<String>("said", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  CHECK(eventually([&] { a.context().topics().publish("said", String{"x"}, srf_engine::QOS_KEEP_ALL); return got > 0; }));
  std::this_thread::sleep_for(300ms);
  const int before = got;
  for (int i = 0; i < 20; ++i) a.context().topics().publish("said", String{"x"}, srf_engine::QOS_KEEP_ALL), std::this_thread::sleep_for(5ms);
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(before + 20, got.load());
}

// 더하기 · 빼기 · 옮기기와 자기 소개 · 끄기가 겹친다 (ThreadSanitizer 로도 돌린다)
SRF_TEST(servers_change_while_the_app_is_asked_and_shut_down) {
  App a(nullptr, hub("hub_a")), b(nullptr, hub("hub_b"));
  const PeerServer first{"127.0.0.1:" + std::to_string(port(a)), public_key("hub_a")}, second{"127.0.0.1:" + std::to_string(port(b)), public_key("hub_b")};
  for (int round = 0; round < 4; ++round) {
    auto robot = std::make_unique<App>(nullptr, options("robot", {"pc"}));
    auto& network = *robot->context().peer_network();
    std::atomic<bool> done{false};
    const auto tries = [&](auto what) {
      return std::thread([&done, what] {
        while (!done) {
          try {
            what();
          } catch (const std::exception&) {  // 겹쳐서 못 한 것
          }
          std::this_thread::sleep_for(1ms);
        }
      });
    };
    std::vector<std::thread> threads;
    threads.push_back(tries([&] { network.add_server(first); }));
    threads.push_back(tries([&] { network.move_server(second); }));
    threads.push_back(tries([&] { network.remove_server(first.address), network.remove_server(second.address); }));
    threads.push_back(tries([&] { (void)about(*robot); }));
    std::this_thread::sleep_for(600ms);
    robot->context().shutdown();
    done = true;
    for (auto& thread : threads) thread.join();
    robot.reset();
  }
}

// 비상 정지 같은 서비스 (CallbackGroup::Reentrant) 는 다른 서비스가 오래 걸려도, 요청이 한 줄에 256 넘게 쌓여 버려져도 바로 답한다: 보안 켬 · 끔, 바로 · 중계를 거쳐
SRF_TEST(reentrant_service_answers_at_once_while_others_take_long) {
  for (const bool security : {true, false}) {
    for (const bool relayed : {true, false}) {
      const auto set = [&](PeerNetworkOptions out) {
        out.rpc_timeout_sec = 30.0;
        if (security) return out;
        out.security = false, out.secret_key.clear(), out.clients.clear();
        return out;
      };
      const auto known = [&](PeerNetworkOptions out) {
        if (security) out.trust_known_apps = true, out.add_app("robot", public_key("robot"));
        return set(out);
      };
      const auto at = [&](PeerNetworkOptions out, App& server) {
        out.add_server("127.0.0.1", port(server), security ? public_key(server.context().name()) : "");
        return out;
      };
      App hub_app(nullptr, set(hub("hub_a")));
      App robot(nullptr, set(relayed ? at(options("robot", {"pc", "robot2"}), hub_app) : options("robot", {"pc", "robot2"})));
      App& door = relayed ? hub_app : robot;
      App pc(nullptr, known(at(options("pc", {}), door))), other(nullptr, known(at(options("robot2", {}), door)));
      std::atomic<bool> go{false};
      std::atomic<int> began{0}, pressed{0}, answered{0};
      auto& services = robot.context().services();
      auto slow = services.create_service<String, String>("map/save", [&](const String& in) {
        ++began;
        while (!go) std::this_thread::sleep_for(5ms);
        return in;
      });
      const auto press = [&](const Empty&) { return ++pressed, TriggerResponse{true, ""}; };
      auto stop = services.create_service<Empty, TriggerResponse>("stop", press, srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);
      CHECK(eventually([&] { return pc.context().services().owners("stop").size() == 1 && other.context().services().owners("map/save").size() == 1; }));
      std::vector<std::thread> calls;
      const auto flood = [&](int count) {
        for (int i = 0; i < count; ++i) calls.emplace_back([&] {
          try { (void)other.context().services().call<String, String>("map/save", {}); } catch (const std::exception&) {}  // 버려진 요청
          ++answered;
        });
      };
      flood(1);
      CHECK(eventually([&] { return began == 1; }));
      flood(300);
      std::this_thread::sleep_for(300ms);
      double worst = 0.0;
      for (int i = 0; i < 20; ++i) {
        const auto start = std::chrono::steady_clock::now();
        CHECK((pc.context().services().call<Empty, TriggerResponse>("stop", {}).success));
        worst = std::max(worst, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
      }
      std::printf("  security %d relayed %d: worst answer %.1f ms\n", security, relayed, worst * 1000.0);
      CHECK_EQ(20, pressed.load());
      CHECK_EQ(1, began.load());
      CHECK(worst < 0.1);
      go = true;
      robot.shutdown();
      other.shutdown();
      for (auto& call : calls) call.join();
    }
  }
}
