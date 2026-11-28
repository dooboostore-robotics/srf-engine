#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "srf/context.hpp"
#include "srf/executor.hpp"
#include "srf/node.hpp"
#include "srf/time/time.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

SRF_TEST(topic_inline_publish_and_unsubscribe) {
  srf::Context context;
  srf::Node node(context, "topics");
  int received = 0;
  auto subscription = node.subscribe<srf::msgs::String>("chat", [&](const srf::msgs::String& message) {
    ++received;
    CHECK_EQ(std::string("hello"), message.data);
  });
  node.publish("chat", srf::msgs::String{"hello"});
  CHECK_EQ(1, received);
  CHECK_EQ(1u, subscription.delivered());
  subscription.cancel();
  node.publish("chat", srf::msgs::String{"again"});
  CHECK_EQ(1, received);
}

SRF_TEST(topic_type_is_locked) {
  srf::Context context;
  srf::Node node(context, "types");
  node.publish("mixed", 1);
  CHECK_THROWS_AS(node.subscribe<double>("mixed", [](double) {}), std::runtime_error);
  CHECK_THROWS_AS(node.publish("mixed", 1.5), std::runtime_error);
}

SRF_TEST(topic_latched_history) {
  srf::Context context;
  srf::Node node(context, "latch");
  node.publish("config", srf::msgs::String{"one"}, srf::QOS_LATCHED);
  node.publish("config", srf::msgs::String{"two"}, srf::QOS_LATCHED);
  std::string received;
  node.subscribe<srf::msgs::String>("config", [&](const srf::msgs::String& message) { received = message.data; },
                                      srf::QOS_LATCHED);
  CHECK_EQ(std::string("two"), received);
}

SRF_TEST(topic_depth_drops_oldest) {
  srf::Context::Options options;
  options.executor_threads = 1;
  options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  srf::Context context(options);
  srf::Node node(context, "depth");
  std::mutex mutex;
  std::condition_variable cv;
  bool started = false;
  bool release = false;
  std::vector<int> received;
  auto subscription = node.subscribe<int>(
      "numbers",
      [&](const int& value) {
        std::unique_lock<std::mutex> lock(mutex);
        received.push_back(value);
        if (received.size() == 1) {
          started = true;
          cv.notify_all();
          cv.wait(lock, [&] { return release; });
        }
      },
      srf::QOS_COMMAND);
  node.publish<int>("numbers", 1);
  {
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait(lock, [&] { return started; });
  }
  node.publish<int>("numbers", 2);
  node.publish<int>("numbers", 3);
  node.publish<int>("numbers", 4);
  {
    std::lock_guard<std::mutex> lock(mutex);
    release = true;
  }
  cv.notify_all();
  context.executor().join();
  CHECK_EQ(2u, received.size());
  if (received.size() == 2) {
    CHECK_EQ(1, received[0]);
    CHECK_EQ(4, received[1]);
  }
  CHECK_EQ(2u, subscription.dropped());
}

SRF_TEST(executor_pool_join) {
  srf::Executor executor(4);
  std::atomic<int> count{0};
  for (int i = 0; i < 1000; ++i) {
    executor.post([&] { count.fetch_add(1, std::memory_order_relaxed); });
  }
  executor.join();
  CHECK_EQ(1000, count.load());
  executor.shutdown();
}

SRF_TEST(node_names_are_unique) {
  srf::Context context;
  srf::Node first(context, "same");
  CHECK_THROWS_AS(srf::Node(context, "same"), std::runtime_error);
}

SRF_TEST(publish_after_shutdown_is_dropped) {
  srf::Context::Options options;
  options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  auto context = std::make_unique<srf::Context>(options);
  auto node = std::make_unique<srf::Node>(*context, "shutdown");
  context->shutdown();
  CHECK_NOTHROW(node->publish("late", 1));
}

SRF_TEST(topic_publisher_handle) {
  srf::Context context;
  srf::Node node(context, "publisher");
  std::vector<std::string> received;
  node.subscribe<srf::msgs::String>("chat", [&](const srf::msgs::String& message) { received.push_back(message.data); });
  auto publisher = node.create_publisher<srf::msgs::String>("chat");
  CHECK(publisher.valid());
  publisher.publish(srf::msgs::String{"a"});
  node.publish("chat", srf::msgs::String{"b"});  // 이름으로 발행해도 같은 채널
  CHECK_EQ(2u, received.size());
  CHECK_EQ(std::string("a"), received[0]);
  // 타입이 다른 채널이면 만들 때 바로 실패한다.
  CHECK_THROWS_AS(node.create_publisher<int>("chat"), std::runtime_error);
  // latched 발행자는 나중 구독자에게도 전달된다.
  auto latched = node.create_publisher<srf::msgs::String>("config", srf::QOS_LATCHED);
  latched.publish(srf::msgs::String{"late"});
  std::string late;
  node.subscribe<srf::msgs::String>("config", [&](const srf::msgs::String& message) { late = message.data; },
                                      srf::QOS_LATCHED);
  CHECK_EQ(std::string("late"), late);
  context.shutdown();
  publisher.publish(srf::msgs::String{"after shutdown"});  // 종료 뒤 발행은 조용히 무시
  CHECK_EQ(2u, received.size());
}

SRF_TEST(topic_default_qos_matches_ros2) {
  CHECK(srf::QOS_DEFAULT.depth.has_value());
  CHECK_EQ(10u, *srf::QOS_DEFAULT.depth);
  CHECK_EQ(5u, *srf::QOS_SENSOR_DATA.depth);
  CHECK_EQ(1000u, *srf::QOS_PARAMETER_EVENTS.depth);
  CHECK(!srf::QOS_KEEP_ALL.depth.has_value());
}
