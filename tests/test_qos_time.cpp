// QoS 의 시간: lifespan (지난 메시지는 콜백에 주지 않는다) · deadline (간격을 어기면 알린다) · 네트워크로 온 메시지의 나이 (시계 차이로 고친다)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "test_framework.hpp"
#include "test_link.hpp"

using namespace std::chrono_literals;
using srf_engine::Context;
using srf_engine::Node;
using srf_engine::QoS;
using srf_engine::msgs::String;

namespace {

QoS timed(QoS qos, double lifespan, double deadline) {
  qos.lifespan = lifespan;
  qos.deadline = deadline;
  return qos;
}

struct Sim {
  std::shared_ptr<srf_engine::SimulatedTimeSource> time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
  Context context;
  explicit Sim(std::size_t threads = 0) : context(options(time, threads)) {}
  static Context::Options options(std::shared_ptr<srf_engine::TimeSource> time, std::size_t threads) {
    Context::Options out;
    out.network.security = false;
    out.time_source = std::move(time);
    out.executor_threads = threads;
    return out;
  }
};

// 시스템 시계가 shift 초 어긋난 PC 흉내
class ShiftedTime final : public srf_engine::TimeSource {
 public:
  explicit ShiftedTime(double shift) : shift_(shift) {}
  [[nodiscard]] double now() const override { return system_.now() + shift_.load(); }
  [[nodiscard]] double monotonic() const override { return system_.monotonic(); }
  [[nodiscard]] bool realtime() const override { return true; }
  void set_shift(double shift) { shift_ = shift; }

 private:
  srf_engine::SystemTimeSource system_;
  std::atomic<double> shift_;
};

Context::Options peer(const std::string& name, std::vector<std::uint16_t> servers = {}, std::shared_ptr<srf_engine::TimeSource> time = nullptr) {
  Context::Options out;
  out.network.security = false;
  out.network.name = name;
  out.network.announce = false;
  if (servers.empty()) out.network.host = "127.0.0.1", out.network.relay.enabled = true;
  for (const auto port : servers) out.network.servers.push_back("127.0.0.1:" + std::to_string(port));
  out.time_source = std::move(time);
  return out;
}

template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}

bool knows_clock(Context& context, const Context& other) {
  for (const auto& clock : context.peer_network()->clocks())
    if (clock.id == other.id() && !clock.simulated) return true;
  return false;
}

}  // namespace

SRF_TEST(qos_lifespan_drops_what_waited_too_long_in_the_queue) {
  Sim sim(1);
  Node node(sim.context, "slow");
  std::mutex gate;
  std::atomic<int> first{0};
  std::vector<std::string> got;  // gate
  auto subscription = node.subscribe<String>("cmd", [&](const String& message) {
    ++first;
    std::lock_guard<std::mutex> lock(gate);
    got.push_back(message.data);
  });
  const QoS qos = timed(srf_engine::QOS_DEFAULT, 0.5, 0.0);
  {
    std::lock_guard<std::mutex> hold(gate);  // 첫 콜백이 여기서 막혀 뒤의 것이 큐에서 기다린다
    node.publish("cmd", String{"1"}, qos);
    CHECK(eventually([&] { return first == 1; }));
    node.publish("cmd", String{"2"}, qos);
    node.publish("cmd", String{"no lifespan"});
    sim.time->advance(0.4);
    node.publish("cmd", String{"3"}, qos);
    sim.time->advance(0.2);  // 2 는 0.6 초, 3 은 0.2 초 됐다
  }
  CHECK(eventually([&] { return subscription.delivered() == 3; }));
  std::lock_guard<std::mutex> lock(gate);
  CHECK(got == (std::vector<std::string>{"1", "no lifespan", "3"}));
  const auto stats = subscription.stats();
  CHECK_EQ(1u, stats.expired);
  CHECK_EQ(0u, stats.dropped);
  CHECK_NEAR(0.2, stats.age, 1e-6);
  CHECK_EQ(std::string("received 3 · dropped 1 (late 1) · age 200 ms"), srf_engine::to_string(stats));
}

SRF_TEST(qos_cmd_vel_skips_a_command_that_got_stuck) {
  Sim sim(1);
  Node node(sim.context, "robot");
  std::mutex gate;
  std::atomic<int> first{0};
  std::vector<std::string> got;  // gate
  auto subscription = node.subscribe<String>("cmd", [&](const String& message) {
    ++first;
    std::lock_guard<std::mutex> lock(gate);
    got.push_back(message.data);
  });
  {
    std::lock_guard<std::mutex> hold(gate);
    node.publish("cmd", String{"go"}, srf_engine::QOS_CMD_VEL);
    CHECK(eventually([&] { return first == 1; }));
    node.publish("cmd", String{"stuck"}, srf_engine::QOS_CMD_VEL);
    sim.time->advance(0.25);
    node.publish("cmd", String{"fresh"}, srf_engine::QOS_CMD_VEL);
    sim.time->advance(0.1);  // stuck 은 0.35 초, fresh 는 0.1 초 됐다
  }
  CHECK(eventually([&] { return subscription.delivered() == 2; }));
  std::lock_guard<std::mutex> lock(gate);
  CHECK(got == (std::vector<std::string>{"go", "fresh"}));
  CHECK_EQ(1u, subscription.stats().expired);
}

SRF_TEST(qos_lifespan_applies_to_latched_history) {
  Sim sim;
  Node node(sim.context, "latch");
  node.publish("map", String{"old"}, timed(srf_engine::QOS_LATCHED, 1.0, 0.0));
  sim.time->advance(0.9);
  int early = 0, late = 0;
  node.subscribe<String>("map", [&](const String&) { ++early; }, srf_engine::QOS_LATCHED);
  sim.time->advance(0.2);
  auto subscription = node.subscribe<String>("map", [&](const String&) { ++late; }, srf_engine::QOS_LATCHED);
  CHECK_EQ(1, early);
  CHECK_EQ(0, late);
  CHECK_EQ(1u, subscription.stats().expired);
}

SRF_TEST(qos_deadline_tells_the_subscriber) {
  Sim sim;
  Node node(sim.context, "watch");
  auto publisher = node.create_publisher<String>("scan", timed(srf_engine::QOS_DEFAULT, 0.0, 0.2));
  int got = 0;
  std::vector<srf_engine::DeadlineMissed> told;
  auto subscription = node.subscribe<String>("scan", [&](const String&) { ++got; }, timed(srf_engine::QOS_DEFAULT, 0.0, 0.2));
  subscription.on_deadline_missed([&](const srf_engine::DeadlineMissed& missed) { told.push_back(missed); });
  const auto run = [&](double seconds) { for (int i = 0; i < static_cast<int>(seconds / 0.01 + 0.5); ++i) sim.time->advance(0.01); };
  run(1.0);  // 첫 메시지 전에는 세지 않는다
  CHECK_EQ(0u, subscription.stats().deadline_missed);
  for (int i = 0; i < 10; ++i) publisher.publish(String{"x"}), run(0.1);
  CHECK_EQ(10, got);
  CHECK(told.empty());
  run(0.55);  // 마지막 메시지 뒤 0.65 초: 0.2 · 0.4 · 0.6 에서 어겼다
  CHECK_EQ(3u, subscription.stats().deadline_missed);
  CHECK(subscription.stats().late);
  CHECK(!told.empty() && told.back().total_count == 3);
  std::uint64_t changes = 0;
  for (const auto& missed : told) changes += missed.total_count_change;
  CHECK_EQ(3u, changes);
  CHECK_EQ(3u, publisher.deadline_missed());  // 내는 쪽도 약속을 못 지켰다
  const auto status = node.diagnostic_status();
  CHECK_EQ(1, static_cast<int>(status.level));
  CHECK(status.message.find("scan deadline 안에 안 온다") != std::string::npos);
  CHECK(status.message.find("scan deadline 안에 못 낸다") != std::string::npos);
  publisher.publish(String{"x"});  // 다시 온다: 버리지 않았고 경고도 풀린다
  CHECK_EQ(11, got);
  CHECK(!subscription.stats().late);
  CHECK_EQ(0, static_cast<int>(node.diagnostic_status().level));
  auto plain = node.subscribe<String>("scan", [](const String&) {});
  CHECK_THROWS_AS(plain.on_deadline_missed({}), std::logic_error);
}

SRF_TEST(qos_deadline_follows_simulated_time_at_a_tenth_of_real_speed) {
  Sim sim;
  Node node(sim.context, "slow_sim");
  const QoS qos = timed(srf_engine::QOS_DEFAULT, 0.02, 0.02);  // 시뮬 20 ms
  auto publisher = node.create_publisher<String>("odom", qos);
  auto subscription = node.subscribe<String>("odom", [](const String&) {}, qos);
  auto timer = node.create_timer(0.01, [&] { publisher.publish(String{"x"}); });
  for (int i = 0; i < 40; ++i) {  // 시뮬 80 ms 를 실제 800 ms 에 (0.1 배속): 메시지 사이가 실제로 100 ms 다
    sim.time->advance(0.002);
    std::this_thread::sleep_for(20ms);
  }
  CHECK(subscription.delivered() >= 7);
  CHECK_EQ(0u, subscription.stats().deadline_missed);
  CHECK_EQ(0u, publisher.deadline_missed());
  CHECK_EQ(0u, subscription.stats().expired);
}

SRF_TEST(qos_deadline_compatibility_is_offered_not_longer_than_requested) {
  Sim sim;
  Node node(sim.context, "match");
  const auto delivered = [&](double offered, double requested) {
    int got = 0;
    auto subscription = node.subscribe<String>("t", [&](const String&) { ++got; }, timed(srf_engine::QOS_DEFAULT, 0.0, requested));
    node.publish("t", String{"x"}, timed(srf_engine::QOS_DEFAULT, 0.0, offered));
    CHECK_EQ(got == 1 ? 0u : 1u, subscription.stats().incompatible);
    subscription.cancel();
    return got == 1;
  };
  CHECK(delivered(0.0, 0.0));
  CHECK(delivered(0.1, 0.0));
  CHECK(delivered(0.1, 0.1));
  CHECK(delivered(0.1, 0.2));
  CHECK(!delivered(0.2, 0.1));  // 약속이 더 길다
  CHECK(!delivered(0.0, 0.1));  // 약속이 없다
}

SRF_TEST(qos_lifespan_over_the_network_corrects_the_clock_offset) {
  // 로봇 시계가 1.2 초 늦다: 고치지 않으면 모든 메시지가 1.2 초 묵은 것으로 보여 (lifespan 0.3) 전부 버려진다
  for (const double shift : {-1.2, 1.2}) {
    Context viz(peer("life_viz"));
    auto clock = std::make_shared<ShiftedTime>(shift);
    Context robot(peer("life_robot", {viz.peer_network()->port()}, clock));
    std::atomic<int> got{0};
    auto subscription = viz.topics().subscribe<String>("cmd", [&](const String&) { ++got; }, srf_engine::QOS_KEEP_ALL);
    CHECK(eventually([&] { return knows_clock(viz, robot); }));
    const QoS qos = timed(srf_engine::QOS_KEEP_ALL, 0.3, 0.0);
    CHECK(eventually([&] { robot.topics().publish("cmd", String{"warm"}, qos); std::this_thread::sleep_for(20ms); return got > 0; }));
    std::this_thread::sleep_for(100ms);
    got = 0;
    const auto before = subscription.stats().expired;
    for (int i = 0; i < 20; ++i) robot.topics().publish("cmd", String{"fresh"}, qos);
    CHECK(eventually([&] { return got == 20; }));
    CHECK_EQ(before, subscription.stats().expired);
    CHECK(subscription.stats().age >= 0.0 && subscription.stats().age < 0.2);
    clock->set_shift(shift - 1.0);  // 이제 내는 것은 1 초 전에 보낸 것이 된다 (선에서 1 초 밀린 것과 같다)
    for (int i = 0; i < 5; ++i) robot.topics().publish("cmd", String{"late"}, qos);
    clock->set_shift(shift);
    robot.topics().publish("cmd", String{"fresh"}, qos);
    CHECK(eventually([&] { return got == 21; }));
    CHECK_EQ(before + 5, subscription.stats().expired);
  }
}

SRF_TEST(qos_lifespan_does_not_drop_when_the_age_is_unknown) {
  // 시뮬 시간 App 이 받는다: 남의 시계와 견줄 수 없다 → 버리지 않고 diagnostics 에 낸다
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>(5.0);
  Context sim(peer("unknown_sim", {}, time));
  Context robot(peer("unknown_robot", {sim.peer_network()->port()}));
  Node node(sim, "listener");
  std::atomic<int> got{0};
  auto subscription = node.subscribe<String>("cmd", [&](const String&) { ++got; });
  const QoS qos = timed(srf_engine::QOS_DEFAULT, 0.001, 0.0);
  CHECK(eventually([&] { robot.topics().publish("cmd", String{"x"}, qos); std::this_thread::sleep_for(20ms); return got >= 5; }));
  const auto stats = subscription.stats();
  CHECK_EQ(0u, stats.expired);
  CHECK(stats.age_unknown && stats.age < 0.0);
  const auto status = node.diagnostic_status();
  CHECK_EQ(1, static_cast<int>(status.level));
  CHECK(status.message.find("나이를 못 재") != std::string::npos);
}

SRF_TEST(qos_lifespan_drops_what_is_late_however_uncertain_the_clock_is) {
  // 오가는 데 1 초 넘게 걸려 시계 차이의 불확실도가 lifespan 보다 크다. 가장 젊게 보아도 지난 것은 버리고, 모르는 것은 받는다
  Context viz(peer("slow_viz"));
  SlowLink link(viz.peer_network()->port(), 1'000'000'000);
  link.delay_ms = 600;
  auto clock = std::make_shared<ShiftedTime>(0.0);
  Context robot(peer("slow_robot", {link.port}, clock));
  std::mutex mutex;
  std::vector<std::string> got;
  auto subscription = viz.topics().subscribe<String>("cmd", [&](const String& message) { std::lock_guard<std::mutex> lock(mutex); got.push_back(message.data); }, srf_engine::QOS_KEEP_ALL);
  const auto last = [&] { std::lock_guard<std::mutex> lock(mutex); return got.empty() ? std::string() : got.back(); };
  CHECK(eventually([&] { return knows_clock(viz, robot); }, 20s));
  CHECK(eventually([&] { robot.topics().publish("cmd", String{"warm"}, srf_engine::QOS_KEEP_ALL); std::this_thread::sleep_for(50ms); return last() == "warm"; }, 20s));
  CHECK(viz.peer_network()->clocks()[0].uncertainty > 0.3);
  const QoS qos = timed(srf_engine::QOS_KEEP_ALL, 0.3, 0.0);
  clock->set_shift(-10.0);  // 10 초 전에 보낸 것이 된다
  robot.topics().publish("cmd", String{"late"}, qos);
  clock->set_shift(0.0);
  // 하나씩, 앞의 것이 다 간 뒤에: 몰아 보내면 이 연결에서 서로 밀려 정말 늦는다
  CHECK(eventually([&] { robot.topics().publish("cmd", String{"unknown"}, qos); std::this_thread::sleep_for(1500ms); return last() == "unknown"; }, 30s));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(std::find(got.begin(), got.end(), "late") == got.end());
}

SRF_TEST(qos_expired_latched_value_is_not_given_to_a_late_peer) {
  Context robot(peer("latched_robot"));
  robot.topics().publish("goal", String{"old"}, timed(srf_engine::QOS_LATCHED, 0.2, 0.0));
  robot.topics().publish("map", String{"kept"}, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(300ms);
  Context viz(peer("latched_viz", {robot.peer_network()->port()}));
  std::atomic<int> goals{0}, maps{0};
  auto a = viz.topics().subscribe<String>("goal", [&](const String&) { ++goals; }, srf_engine::QOS_LATCHED);
  auto b = viz.topics().subscribe<String>("map", [&](const String&) { ++maps; }, srf_engine::QOS_LATCHED);
  CHECK(eventually([&] { return maps == 1; }));
  std::this_thread::sleep_for(200ms);
  CHECK_EQ(0, goals.load());
}

SRF_TEST(qos_deadline_and_age_through_a_relay) {
  Context hub(peer("qos_hub"));
  const auto port = hub.peer_network()->port();
  Context robot(peer("qos_robot", {port}, std::make_shared<ShiftedTime>(1.2)));
  Context far(peer("qos_far", {port}, std::make_shared<ShiftedTime>(-0.3)));
  Node node(far, "far");
  std::atomic<int> got{0}, strict{0}, told{0};
  auto ok = node.subscribe<String>("odom", [&](const String&) { ++got; }, timed(srf_engine::QOS_DEFAULT, 0.0, 0.5));
  ok.on_deadline_missed([&](const srf_engine::DeadlineMissed& missed) { told = static_cast<int>(missed.total_count); });
  auto tight = node.subscribe<String>("odom", [&](const String&) { ++strict; }, timed(srf_engine::QOS_DEFAULT, 0.0, 0.05));
  const QoS qos = timed(srf_engine::QOS_DEFAULT, 1.0, 0.4);
  CHECK(eventually([&] { robot.topics().publish("odom", String{"x"}, qos); std::this_thread::sleep_for(20ms); return knows_clock(far, robot) && got > 20 && !ok.stats().age_unknown; }));  // 두 연결 건너의 시계를 알기까지 몇 초
  CHECK_EQ(0u, ok.stats().deadline_missed);
  CHECK_EQ(0u, ok.stats().expired);
  CHECK(!ok.stats().age_unknown && ok.stats().age >= 0.0 && ok.stats().age < 0.2);  // 두 연결의 차이 (1.5 초) 를 고쳤다
  CHECK_EQ(0, strict.load());  // 약속 0.4 초 > 바라는 0.05 초
  CHECK(tight.stats().incompatible > 0);
  CHECK(eventually([&] { return told > 0; }));  // 로봇이 멈췄다
}
