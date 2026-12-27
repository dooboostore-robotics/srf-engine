// 서버 둘에 붙은 App 들: 한 번 낸 것은 한 번만 나가고 한 번만 닿는다. 서버가 죽으면 다른 서버로 넘어간다
#include <atomic>
#include <chrono>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"
#include "test_link.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::msgs::Empty;
using srf_engine::msgs::String;
namespace net = srf_engine::net;

namespace {

Context::Options app(const std::string& name, bool keyed) {
  Context::Options options;
  options.network.name = name, options.network.host = "127.0.0.1", options.network.announce = false;
  options.network.security = keyed;
  if (keyed) {
    options.network.secret_key = secret_key(name);
    for (const char* who : {"b", "q", "w", "s1", "s2"}) {
      if (who == name) continue;
      options.network.add_client(who, public_key(who));
      options.network.add_app(who, public_key(who));
    }
  }
  return options;
}
Context::Options hub(const std::string& name, bool keyed) {
  auto options = app(name, keyed);
  options.network.relay.enabled = true;
  return options;
}
void attach(Context::Options& options, std::uint16_t port, const std::string& server) { options.network.add_server("127.0.0.1", port, options.network.security_on() ? public_key(server) : ""); }
std::uint16_t port(Context& context) { return context.peer_network()->port(); }
template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 10000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return done();
}
// 이 App 이 붙은 App 마다 보낸 바이트
std::map<std::string, double> sent(Context& context) {
  std::map<std::string, double> out;
  const auto about = srf_engine::Json::parse(context.services().call<Empty, String>("srf/apps/" + net::app_tag("", context.id(), 16).substr(1), {}).data);
  for (const auto& link : (*about)["links"].as_array()) out[link["app"].as_string()] += link["tx_bytes"].as_double();
  return out;
}
struct Viewer {
  Context context;
  std::atomic<int> got{0};
  srf_engine::Subscription<String> subscription;
  explicit Viewer(const Context::Options& options)
      : context(options), subscription(context.topics().subscribe<String>("big", [this](const String& message) { got += message.data.size() > 1000; }, srf_engine::QOS_KEEP_ALL)) {}
};

}  // namespace

// 나간 바이트로 센다: 눌리지 않는 200 KB 를 10 번 = 2 MB. 두 번 나가면 4 MB 다
SRF_TEST(two_servers_one_publish_leaves_once_and_arrives_once) {
  std::string noise(200'000, 0);
  std::mt19937 random(7);
  for (auto& byte : noise) byte = static_cast<char>(random());
  for (const bool keyed : {false, true})
    for (const bool joined : {false, true})      // S1 과 S2 도 서로 붙었다
      for (const bool third : {false, true}) {  // W 는 S2 에만
        Context s1(hub("s1", keyed));
        auto second = hub("s2", keyed);
        if (joined) attach(second, port(s1), "s1");
        Context s2(second);
        const auto both = [&](const std::string& name) {
          auto options = app(name, keyed);
          attach(options, port(s1), "s1"), attach(options, port(s2), "s2");
          return options;
        };
        Context b(both("b"));
        Viewer q(both("q"));
        std::unique_ptr<Viewer> w;
        if (third) {
          auto options = app("w", keyed);
          attach(options, port(s2), "s2");
          w = std::make_unique<Viewer>(options);
        }
        const auto publisher = b.topics().create_publisher<String>("big", srf_engine::QOS_KEEP_ALL);
        CHECK(eventually([&] { return publisher.get_subscription_count() == (third ? 2U : 1U) && b.peer_network()->peers().size() == 2 && q.context.peer_network()->peers().size() == 2; }));
        std::this_thread::sleep_for(1s);  // 두 길이 다 알려진 뒤
        const auto duplicates = [&] { return b.peer_network()->duplicates_dropped() + s1.peer_network()->duplicates_dropped() + s2.peer_network()->duplicates_dropped() + q.context.peer_network()->duplicates_dropped() + (w ? w->context.peer_network()->duplicates_dropped() : 0); };
        const auto before = duplicates();
        auto from_b = sent(b), from_s1 = sent(s1), from_s2 = sent(s2);
        for (int i = 0; i < 10; ++i) publisher.publish(String{noise});
        CHECK(eventually([&] { return q.got == 10 && (!w || w->got == 10); }));
        std::this_thread::sleep_for(300ms);
        const auto more = [](std::map<std::string, double>& old, Context& context) {
          auto now = sent(context);
          for (auto& [name, bytes] : now) bytes -= old[name];
          return now;
        };
        auto b_sent = more(from_b, b), s1_sent = more(from_s1, s1), s2_sent = more(from_s2, s2);
        std::cout << "keyed=" << keyed << " joined=" << joined << " third=" << third << " b→s1 " << b_sent["s1"] << " b→s2 " << b_sent["s2"] << " q " << s1_sent["q"] + s2_sent["q"] << " s1↔s2 " << s1_sent["s2"] + s2_sent["s1"] << "\n";
        const auto once = [](double bytes) { return bytes >= 2e6 && bytes < 2.2e6; };
        CHECK(once(b_sent["s1"] + b_sent["s2"]));
        CHECK(once(s1_sent["q"] + s2_sent["q"]));
        CHECK(s1_sent["s2"] + s2_sent["s1"] < 2e5 && s1_sent["b"] + s2_sent["b"] < 2e5);
        if (third) CHECK(once(b_sent["s2"]) && once(s2_sent["w"]));  // Q 와 W 를 S2 로 묶는다
        CHECK_EQ(10, q.got.load());
        if (w) CHECK_EQ(10, w->got.load());
        CHECK_EQ(before, duplicates());
      }
}

// 쓰던 서버가 꺼지거나 (연결이 끊긴다) 전원이 나가면 (끊긴 줄도 모른다) 다른 서버로
SRF_TEST(two_servers_when_one_dies_the_other_takes_over) {
  for (const bool keyed : {false, true})
    for (const bool frozen : {false, true}) {
      std::map<std::string, std::unique_ptr<Context>> servers;
      std::map<std::string, std::unique_ptr<SlowLink>> links;
      for (const char* name : {"s1", "s2"}) {
        servers[name] = std::make_unique<Context>(hub(name, keyed));
        links[name] = std::make_unique<SlowLink>(port(*servers[name]), 1'000'000'000);
      }
      auto b_options = app("b", keyed), q_options = app("q", keyed);
      for (auto& [name, link] : links) attach(b_options, link->port, name), attach(q_options, link->port, name);
      Context b(b_options), q(q_options);
      std::mutex mutex;
      std::map<int, int> seen;
      auto last = std::chrono::steady_clock::now();
      std::chrono::steady_clock::duration gap{};
      auto subscription = q.topics().subscribe<String>("count", [&](const String& message) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto now = std::chrono::steady_clock::now();
        gap = std::max(gap, now - last), last = now;
        ++seen[std::stoi(message.data)];
      }, srf_engine::QOS_KEEP_ALL);
      const auto publisher = b.topics().create_publisher<String>("count", srf_engine::QOS_KEEP_ALL);
      CHECK(eventually([&] { return publisher.get_subscription_count() == 1 && b.peer_network()->peers().size() == 2 && q.peer_network()->peers().size() == 2; }));
      std::this_thread::sleep_for(1s);
      int number = 0;
      const auto run = [&](std::chrono::milliseconds how_long) {
        for (const auto end = std::chrono::steady_clock::now() + how_long; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(10ms)) publisher.publish(String{std::to_string(++number)});
      };
      auto before = sent(b);
      run(1s);
      auto after = sent(b);
      const std::string used = after["s1"] - before["s1"] > after["s2"] - before["s2"] ? "s1" : "s2";
      {
        std::lock_guard<std::mutex> lock(mutex);
        gap = {}, last = std::chrono::steady_clock::now();
      }
      if (frozen) links[used]->hold = true;
      else servers[used].reset();
      run(8s);
      std::this_thread::sleep_for(300ms);
      std::lock_guard<std::mutex> lock(mutex);
      const int lost = number - static_cast<int>(seen.size());
      const auto quiet = std::chrono::duration_cast<std::chrono::milliseconds>(gap).count();
      std::cout << "keyed=" << keyed << " frozen=" << frozen << ": " << quiet << " ms 조용, " << number << " 개 중 " << lost << " 개 잃음\n";
      CHECK(seen.count(number) == 1);
      CHECK(quiet < (frozen ? 5000 : 1000));
      CHECK(lost < (frozen ? 500 : 100));
      for (const auto& [value, times] : seen) CHECK_EQ(1, times);
    }
}

// 전원이 나갔다 다시 켜진 App: 옛 연결이 남아 같은 이름이 둘로 보이는 (고를 수 없는) 때가 짧아야 한다
SRF_TEST(an_app_that_came_back_replaces_its_dead_connection) {
  for (const bool keyed : {false, true}) {
    Context server(hub("s1", keyed));
    SlowLink link(port(server), 1'000'000'000);
    const auto start = [&](std::uint16_t at) {
      auto options = app("q", keyed);
      attach(options, at, "s1");
      auto context = std::make_unique<Context>(options);
      return context;
    };
    const auto named_q = [&] {
      int count = 0;
      for (const auto& peer : server.peer_network()->peers()) count += peer.name == "q";
      return count;
    };
    auto first = start(link.port);
    CHECK(eventually([&] { return named_q() == 1; }));
    link.hold = true;
    first.reset();
    std::this_thread::sleep_for(200ms);
    CHECK_EQ(1, named_q());  // 서버는 아직 모른다
    const auto second = start(port(server));
    CHECK(eventually([&] { return named_q() == 2; }, 1000ms));
    const auto began = std::chrono::steady_clock::now();
    CHECK(eventually([&] { return named_q() == 1; }));
    const auto took = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began).count();
    std::cout << "keyed=" << keyed << ": 옛 연결을 " << took << " ms 뒤에 치움\n";
    CHECK(took < 3000);
    CHECK(server.peer_network()->peers().front().id == second->id());
    // 답하는 App 은 이름이 같아도 그대로 둔다
    const auto third = start(port(server));
    CHECK(eventually([&] { return named_q() == 2; }));
    std::this_thread::sleep_for(3s);
    CHECK_EQ(2, named_q());
  }
}

namespace {
struct Maps {  // latched "map" 을 보는 App: 몇 번째 값을 몇 번 받았나
  std::mutex mutex;
  std::map<std::string, int> got;
  srf_engine::Subscription<String> subscription;
  explicit Maps(Context& context, const net::AppFilter& from = {}) : subscription(context.topics().subscribe<String>("map", [this](const String& m) { std::lock_guard<std::mutex> lock(mutex); ++got[m.data]; }, srf_engine::QOS_LATCHED, from)) {}
  ~Maps() { subscription.cancel(); }  // 콜백이 사라진 got 을 쓰지 않게
  int count(const std::string& value) {
    std::lock_guard<std::mutex> lock(mutex);
    return got[value];
  }
};
struct Counted {  // KEEP_ALL "count" 를 내는 App 과 받는 App 사이에 잃은 것 · 두 번 온 것
  std::mutex mutex;
  std::map<int, int> got;
  int number = 0;
  Context& from;
  srf_engine::Subscription<String> subscription;
  std::string pad;
  Counted(Context& from, Context& to, std::size_t bytes = 0) : from(from) {
    std::mt19937 random(3);
    pad.resize(bytes);
    for (auto& byte : pad) byte = static_cast<char>(random());
    subscription = to.topics().subscribe<String>("count", [this](const String& m) { std::lock_guard<std::mutex> lock(mutex); ++got[std::stoi(m.data)]; }, srf_engine::QOS_KEEP_ALL);
    CHECK(eventually([&] { publish(); std::lock_guard<std::mutex> lock(mutex); return !got.empty(); }));
    std::this_thread::sleep_for(1s);
    std::lock_guard<std::mutex> lock(mutex);
    number = 0, got.clear();
  }
  ~Counted() { subscription.cancel(); }
  void publish() { from.topics().publish("count", String{std::to_string(++number) + " " + pad}, srf_engine::QOS_KEEP_ALL); }
  void run(int count) {
    for (int i = 0; i < count; ++i) publish(), std::this_thread::sleep_for(10ms);
  }
  int lost() {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& [value, times] : got) CHECK_EQ(1, times);
    return number - static_cast<int>(got.size());
  }
};
}  // namespace

// 지도가 가는 길에 연결이 멎었다 끊긴다: 다시 붙으면 (또는 남은 길로) 온다. 다시 붙은 뒤에 그 App 안에서 새로 구독해도 받는다
SRF_TEST(latched_value_lost_on_the_way_comes_again) {
  for (const bool keyed : {false, true})
    for (const std::string shape : {"one server", "two in a row", "ring"}) {
      Context s1(hub("s1", keyed));
      auto second = hub("s2", keyed);
      if (shape != "ring") attach(second, port(s1), "s1");
      Context s2(second);
      SlowLink to_s1(port(s1), 1'000'000'000), to_s2(port(s2), 1'000'000'000);
      auto b_options = app("b", keyed), q_options = app("q", keyed);
      attach(b_options, port(s1), "s1");
      if (shape == "ring") attach(b_options, port(s2), "s2");
      if (shape != "two in a row") attach(q_options, to_s1.port, "s1");
      if (shape != "one server") attach(q_options, to_s2.port, "s2");
      Context b(b_options), q(q_options);
      const std::size_t links = shape == "ring" ? 2 : 1;
      CHECK(eventually([&] { return b.peer_network()->peers().size() == links && q.peer_network()->peers().size() == links; }));
      std::this_thread::sleep_for(500ms);
      auto before = sent(b);
      Maps maps(q);
      b.topics().publish("map", String{"old " + std::string(5000, 'x')}, srf_engine::QOS_LATCHED);
      CHECK(eventually([&] { return maps.count("old " + std::string(5000, 'x')) == 1; }));
      std::this_thread::sleep_for(300ms);
      auto after = sent(b);
      auto& used = shape == "two in a row" || after["s2"] - before["s2"] > after["s1"] - before["s1"] ? to_s2 : to_s1;
      used.hold = true;
      b.topics().publish("map", String{"new"}, srf_engine::QOS_LATCHED);
      std::this_thread::sleep_for(300ms);
      used.refuse = true, used.cut();
      used.hold = false;
      CHECK(eventually([&] { return q.peer_network()->peers().size() == links - 1; }));
      if (shape != "ring") {
        std::this_thread::sleep_for(500ms);
        CHECK_EQ(0, maps.count("new"));
        used.refuse = false;
      }
      const auto began = std::chrono::steady_clock::now();
      const bool came = eventually([&] { return maps.count("new") > 0; }, 6s);
      std::cout << "keyed=" << keyed << " " << shape << ": " << (came ? "다시 옴 " : "안 옴 ") << std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began).count() << " ms\n";
      CHECK(came);
      used.refuse = false;
      std::this_thread::sleep_for(2500ms);
      CHECK_EQ(1, maps.count("new"));
      Maps late(q);
      CHECK(eventually([&] { return late.count("new") == 1; }, 3s));
    }
}

// 바로도 붙고 서버로도 닿는다: 바로 붙은 것이 끊겨도 서버로 이어지고, 다시 붙어도 두 번 오지 않는다
SRF_TEST(losing_the_direct_link_goes_on_through_the_server) {
  for (const bool keyed : {false, true}) {
    Context s1(hub("s1", keyed));
    auto b_options = app("b", keyed), q_options = app("q", keyed);
    attach(b_options, port(s1), "s1");
    Context b(b_options);
    SlowLink link(port(b), 1'000'000'000);
    attach(q_options, port(s1), "s1"), attach(q_options, link.port, "b");
    Context q(q_options);
    CHECK(eventually([&] { return q.peer_network()->peers().size() == 2; }));
    Counted count(b, q);
    Maps maps(q);
    b.topics().publish("map", String{"first"}, srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return maps.count("first") == 1; }));
    link.cut();  // 이미 받은 값은 서버로 다시 와도 두 번 받지 않는다
    count.run(200);
    CHECK(eventually([&] { return q.peer_network()->peers().size() == 2; }));
    count.run(100);
    CHECK_EQ(1, maps.count("first"));
    link.hold = true;
    b.topics().publish("map", String{"new"}, srf_engine::QOS_LATCHED);
    link.refuse = true, link.cut();
    link.hold = false;
    count.run(300);
    CHECK(eventually([&] { return maps.count("new") == 1; }));
    link.refuse = false;
    count.run(200);
    std::this_thread::sleep_for(500ms);
    std::cout << "keyed=" << keyed << ": " << count.number << " 개 중 " << count.lost() << " 개 잃음\n";
    CHECK(count.lost() < 30);
    CHECK_EQ(1, maps.count("new"));
  }
}

// 길이 여러 번 바뀌어도 이미 받은 지도는 다시 오지 않는다: 그 사이 다른 토픽이 많이 와도 (순번은 App 마다 하나다). 목록에 없는 App 의 것은
//   이 App 안에 남기지 않으므로, 구독을 끊었다 다시 하면 그때는 다시 온다
SRF_TEST(a_received_latched_value_does_not_come_again_when_links_change) {
  for (const std::string who : {"open", "listed", "chosen"}) {
    const bool keyed = who != "open";
    Context s1(hub("s1", keyed)), s2(hub("s2", keyed));
    SlowLink l1(port(s1), 1'000'000'000), l2(port(s2), 1'000'000'000);
    auto b_options = app("b", keyed), q_options = app("q", keyed);
    if (who == "chosen") std::erase_if(q_options.network.clients, [](const auto& client) { return client.names != std::vector<std::string>{"s1"}; });
    attach(b_options, port(s1), "s1"), attach(b_options, port(s2), "s2");
    attach(q_options, l1.port, "s1"), attach(q_options, l2.port, "s2");
    Context b(b_options), q(q_options);
    auto maps = std::make_unique<Maps>(q, net::app_named("b"));
    std::atomic<int> ticks{0};
    auto tick = q.topics().subscribe<String>("tick", [&](const String&) { ++ticks; }, srf_engine::QOS_KEEP_ALL, net::app_named("b"));
    CHECK(eventually([&] { return b.peer_network()->peers().size() == 2 && q.peer_network()->peers().size() == 2; }));
    b.topics().publish("map", String{"map"}, srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return maps->count("map") == 1; }));
    CHECK(eventually([&] { b.topics().publish("tick", String{}, srf_engine::QOS_KEEP_ALL); return ticks > 0; }));
    for (int i = 0; i < 5000; ++i) b.topics().publish("tick", String{}, srf_engine::QOS_KEEP_ALL);
    CHECK(eventually([&] { return ticks > 5000; }));
    for (auto* link : {&l1, &l2, &l1, &l2}) {
      link->refuse = true, link->cut();
      std::this_thread::sleep_for(700ms);
      link->refuse = false;
      CHECK(eventually([&] { return q.peer_network()->peers().size() == 2; }));
      std::this_thread::sleep_for(700ms);
    }
    std::cout << who << ": 지도 " << maps->count("map") << " 번\n";
    CHECK_EQ(1, maps->count("map"));
    maps.reset();
    std::this_thread::sleep_for(500ms);
    maps = std::make_unique<Maps>(q, net::app_named("b"));
    CHECK(eventually([&] { return maps->count("map") == 1; }));
    std::this_thread::sleep_for(500ms);
    CHECK_EQ(1, maps->count("map"));
    tick.cancel();
  }
}

// b – s1 – w – q 가 짧은 길, s1 – s2 – w 가 돌아가는 길. s1 – w 가 멎은 사이 지도를 내고 그 줄이 끊긴다: b 의 이웃 s1 은 계속 q 를 알리고 거리만 는다
SRF_TEST(latched_value_lost_in_the_middle_comes_by_the_longer_way) {
  for (const bool keyed : {false, true}) {
    Context s1(hub("s1", keyed));
    SlowLink link(port(s1), 1'000'000'000);
    auto s2_options = hub("s2", keyed), w_options = hub("w", keyed), b_options = app("b", keyed), q_options = app("q", keyed);
    attach(s2_options, port(s1), "s1");
    Context s2(s2_options);
    attach(w_options, link.port, "s1"), attach(w_options, port(s2), "s2");
    Context w(w_options);
    attach(b_options, port(s1), "s1"), attach(q_options, port(w), "w");
    Context b(b_options), q(q_options);
    Maps maps(q);
    CHECK(eventually([&] { return w.peer_network()->peers().size() == 3 && s1.peer_network()->peers().size() == 3; }));
    b.topics().publish("map", String{"old"}, srf_engine::QOS_LATCHED);
    CHECK(eventually([&] { return maps.count("old") == 1; }));
    std::this_thread::sleep_for(1s);
    link.hold = true;
    b.topics().publish("map", String{"new"}, srf_engine::QOS_LATCHED);
    std::this_thread::sleep_for(300ms);
    link.refuse = true, link.cut();
    link.hold = false;
    CHECK(eventually([&] { return maps.count("new") > 0; }));
    link.refuse = false;
    std::this_thread::sleep_for(3s);
    std::cout << "keyed=" << keyed << ": old " << maps.count("old") << " 번, new " << maps.count("new") << " 번\n";
    CHECK(maps.count("old") == 1 && maps.count("new") == 1);
  }
}

// 상대가 느려 큐가 가득일 때 만든 서비스도, 풀리면 보인다
SRF_TEST(service_made_while_the_queue_is_full_is_seen_later) {
  for (const bool keyed : {false, true}) {
    Context b(app("b", keyed));
    SlowLink link(port(b), 1'000'000'000);
    auto options = app("q", keyed);
    attach(options, link.port, "b");
    Context q(options);
    Counted count(b, q, 900);
    link.hold = true;
    for (auto took = 0ms; took < 1000ms && count.number < 60000;) {
      const auto began = std::chrono::steady_clock::now();
      count.publish();
      took = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began);
    }
    std::vector<srf_engine::ServiceServer> services;  // 셋: 큐에 버릴 수 있는 것 (srf/apps) 이 하나쯤 있으면 그 자리로 하나는 들어간다
    for (const char* name : {"late/one", "late/two", "late/service"}) services.push_back(b.services().create_service<String, String>(name, [](const String&) { return String{"ok"}; }));
    std::this_thread::sleep_for(2500ms);
    link.hold = false;
    CHECK(eventually([&] {
      try { return q.services().call<String, String>("late/service", String{}).data == "ok"; } catch (const std::exception&) { return false; }
    }));
  }
}

// 느린 연결에 밀린 것이 있을 때 서버를 옮긴다: 밀린 것이 옛 길로 다 간 뒤에 끊는다
SRF_TEST(moving_the_server_does_not_drop_what_is_queued) {
  for (const bool keyed : {false, true}) {
    Context s1(hub("s1", keyed)), s2(hub("s2", keyed));
    SlowLink link(port(s1), 100'000);
    auto b_options = app("b", keyed), q_options = app("q", keyed);
    attach(b_options, link.port, "s1");
    attach(q_options, port(s1), "s1"), attach(q_options, port(s2), "s2");
    Context b(b_options), q(q_options);
    CHECK(eventually([&] { return q.peer_network()->peers().size() == 2 && b.peer_network()->peers().size() == 1; }));
    Counted count(b, q, 1500);  // 초에 150 KB: 옮길 때 1.5 초어치쯤 밀려 있고 더 밀린다
    count.run(300);
    std::thread mover([&] { b.peer_network()->move_server({"127.0.0.1:" + std::to_string(port(s2)), keyed ? public_key("s2") : ""}); });
    count.run(300);
    mover.join();
    (void)eventually([&] { return count.lost() == 0; });
    std::cout << "keyed=" << keyed << ": " << count.number << " 개 중 " << count.lost() << " 개 잃음\n";
    CHECK(count.lost() < 20);
  }
}
