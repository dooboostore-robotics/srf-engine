#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_engine/time/timer.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

SRF_TEST(timer_simulated_period_and_missed) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "timer");
  int calls = 0;
  auto timer = node.create_timer(0.1, [&] { ++calls; });
  time_source->set(0.05);
  CHECK_EQ(0, calls);
  time_source->set(0.1);
  CHECK_EQ(1, calls);
  time_source->set(0.35);
  CHECK_EQ(2, calls);
  CHECK_EQ(1u, timer.missed());
  time_source->set(0.4);
  CHECK_EQ(3, calls);
  timer.cancel();
  time_source->set(0.8);
  CHECK_EQ(3, calls);
  CHECK_EQ(3u, timer.calls());
}

SRF_TEST(timer_cancel_from_callback) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "cancel_timer");
  int calls = 0;
  srf_engine::Timer timer;
  timer = node.create_timer(0.1, [&, timer_ptr = &timer] {
    ++calls;
    timer_ptr->cancel();
  });
  time_source->set(0.1);
  time_source->set(0.2);
  CHECK_EQ(1, calls);
  CHECK(timer.canceled());
}

SRF_TEST(timer_realtime_runs) {
  auto time_source = std::make_shared<srf_engine::SystemTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  options.executor_threads = 1;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "realtime_timer", {{"node_diagnostics_period", 0.0}});  // 노드 diagnostics 타이머는 세지 않는다
  std::atomic<int> calls{0};
  auto timer = node.create_timer(0.005, [&] { calls.fetch_add(1, std::memory_order_relaxed); });
  std::this_thread::sleep_for(80ms);
  timer.cancel();
  (void)context.timers().join();
  CHECK(calls.load() >= 1);
  CHECK_EQ(0u, context.timers().timer_count());
}

SRF_TEST(timer_manager_stats) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "stats", {{"node_diagnostics_period", 0.0}});  // 노드 diagnostics 타이머는 세지 않는다
  auto timer = node.create_timer(0.1, [] {});
  time_source->set(0.1);
  const auto stats = context.timers().stats();
  CHECK_EQ(1u, stats.size());
  if (!stats.empty()) {
    CHECK_EQ(std::string("stats"), stats[0].name);
    CHECK_NEAR(0.1, stats[0].period, 1e-12);
    CHECK_EQ(1u, stats[0].calls);
  }
}

SRF_TEST(wall_timer_runs_while_the_clock_of_the_app_stands_still) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>(5.0);
  srf_engine::Context context(options);
  std::atomic<int> wall{0}, app{0};
  {
    srf_engine::Node node(context, "node");
    node.create_wall_timer(0.01, [&] { ++wall; });
    node.create_timer(0.01, [&] { ++app; });
    for (int i = 0; i < 300 && wall < 3; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(wall >= 3 && app == 0);
  }
  const int last = wall;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK_EQ(last, wall.load());  // 노드와 함께 멈춘다
}
