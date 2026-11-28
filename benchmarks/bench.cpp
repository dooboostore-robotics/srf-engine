#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

#include "srf/context.hpp"
#include "srf/node.hpp"
#include "srf/simulator/worlds/maze_world.hpp"
#include "srf/tf/tf.hpp"

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

}  // namespace

int main() {
  {
    srf::Executor executor(0);
    srf::TopicRegistry topics(executor);
    std::atomic<std::uint64_t> received{0};
    topics.subscribe<srf::msgs::String>("bench", [&](const srf::msgs::String&) {
      received.fetch_add(1, std::memory_order_relaxed);
    });
    constexpr int kCount = 1'000'000;
    const auto start = Clock::now();
    for (int i = 0; i < kCount; ++i) {
      topics.publish("bench", srf::msgs::String{"hello"});
    }
    const double elapsed = seconds_since(start);
    std::printf("pub/sub inline      : %8.1f ns/op  (%llu received)\n", elapsed / kCount * 1e9,
                static_cast<unsigned long long>(received.load()));
  }
  {
    srf::Executor executor(4);
    srf::TopicRegistry topics(executor);
    std::atomic<std::uint64_t> received{0};
    topics.subscribe<srf::msgs::String>("bench", [&](const srf::msgs::String&) {
      received.fetch_add(1, std::memory_order_relaxed);
    }, srf::QOS_DEFAULT);
    constexpr int kCount = 200'000;
    const auto start = Clock::now();
    for (int i = 0; i < kCount; ++i) {
      topics.publish("bench", srf::msgs::String{"hello"});
    }
    executor.join();
    const double elapsed = seconds_since(start);
    std::printf("pub/sub pool(4)     : %8.1f ns/op  (%llu received, all delivered)\n", elapsed / kCount * 1e9,
                static_cast<unsigned long long>(received.load()));
  }
  {
    srf::Buffer buffer;
    for (int i = 0; i < 300; ++i) {
      srf::msgs::Transform transform;
      transform.translation = {static_cast<double>(i) * 0.01, 0.0, 0.0};
      buffer.set_transform("odom", "base", static_cast<double>(i) * 0.01, transform);
    }
    constexpr int kCount = 1'000'000;
    const auto start = Clock::now();
    double sum = 0.0;
    for (int i = 0; i < kCount; ++i) {
      sum += buffer.lookup_transform("odom", "base").transform.translation.x;
    }
    const double elapsed = seconds_since(start);
    std::printf("tf lookup           : %8.1f ns/op  (sum %.3f)\n", elapsed / kCount * 1e9, sum);
  }
  {
    srf::simulator::MazeWorld world(0);
    std::vector<double> angles(360);
    for (int i = 0; i < 360; ++i) {
      angles[static_cast<std::size_t>(i)] = static_cast<double>(i) * 0.017453292519943295;
    }
    std::vector<float> ranges;
    constexpr int kCount = 10'000;
    const auto start = Clock::now();
    for (int i = 0; i < kCount; ++i) {
      world.ray_distances(0.0, 0.0, angles, 0.132, ranges);
    }
    const double elapsed = seconds_since(start);
    std::printf("lidar 360 rays      : %8.1f us/scan\n", elapsed / kCount * 1e6);
  }
  return 0;
}
