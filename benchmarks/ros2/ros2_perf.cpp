// ros2_perf — srf_perf와 같은 시나리오를 ROS 2(rclcpp)로 잰다. 결과는 같은 JSON 형식이다.
//
// 같은 기계·같은 컨테이너에서 srf_perf와 나란히 돌려 비교한다 (benchmarks/compare.sh).
// 설정은 ROS 2에서 흔히 쓰는 "빠른" 쪽으로 맞춘다: 프로세스 안은 intra-process comms,
// 프로세스 사이는 기본 RMW(Lyrical: rmw_fastrtps_cpp, 같은 호스트면 공유 메모리).
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace {

using Clock = std::chrono::steady_clock;
using Twist = geometry_msgs::msg::Twist;
using Image = sensor_msgs::msg::Image;

struct Options {
  std::string filter;
  std::string json;
  bool quick = false;
};

struct Result {
  std::string name;
  std::string unit;
  double value = 0.0;
  double p99 = -1.0;
  double max = -1.0;
  std::string note;
};

std::vector<Result> g_results;

double seconds_since(Clock::time_point start) { return std::chrono::duration<double>(Clock::now() - start).count(); }
double micros(Clock::duration duration) { return std::chrono::duration<double, std::micro>(duration).count(); }

void add(Result result) {
  if (result.p99 >= 0.0) {
    std::printf("  %-34s %10.2f %-6s p99 %10.2f  max %10.2f  %s\n", result.name.c_str(), result.value,
                result.unit.c_str(), result.p99, result.max, result.note.c_str());
  } else {
    std::printf("  %-34s %10.2f %-6s %s\n", result.name.c_str(), result.value, result.unit.c_str(), result.note.c_str());
  }
  std::fflush(stdout);
  g_results.push_back(std::move(result));
}

Result latency(std::string name, std::vector<double> samples, std::string note = {}) {
  std::sort(samples.begin(), samples.end());
  Result result{std::move(name), "us", 0.0, 0.0, 0.0, std::move(note)};
  if (samples.empty()) {
    result.note += " (no samples)";
    return result;
  }
  const auto at = [&](double ratio) {
    return samples[std::min(samples.size() - 1, static_cast<std::size_t>(ratio * static_cast<double>(samples.size())))];
  };
  result.value = at(0.50);
  result.p99 = at(0.99);
  result.max = samples.back();
  return result;
}

std::unique_ptr<Image> payload(std::size_t bytes) {
  auto image = std::make_unique<Image>();
  image->encoding = "mono8";
  image->width = static_cast<std::uint32_t>(bytes);
  image->height = 1;
  image->step = static_cast<std::uint32_t>(bytes);
  image->data.assign(bytes, 0x5a);
  return image;
}

std::string size_label(std::size_t bytes) {
  if (bytes >= 1024 * 1024) {
    return std::to_string(bytes / (1024 * 1024)) + "MiB";
  }
  if (bytes >= 1024) {
    return std::to_string(bytes / 1024) + "KiB";
  }
  return std::to_string(bytes) + "B";
}

rclcpp::NodeOptions intra() { return rclcpp::NodeOptions().use_intra_process_comms(true); }

// 실행기를 별도 스레드에서 돌린다.
struct Spinner {
  explicit Spinner(std::shared_ptr<rclcpp::Executor> executor_value) : executor(std::move(executor_value)) {
    thread = std::thread([this] { executor->spin(); });
  }
  ~Spinner() {
    executor->cancel();
    thread.join();
  }
  std::shared_ptr<rclcpp::Executor> executor;
  std::thread thread;
};

// ---------------------------------------------------------------------------
// 프로세스 안
// ---------------------------------------------------------------------------

void intra_publish(const Options& options) {
  const int count = options.quick ? 200'000 : 2'000'000;
  constexpr int kBatch = 1000;  // intra-process는 KEEP_LAST만 된다: 깊이 안에서 묶어 보내고 비운다
  {
    auto node = std::make_shared<rclcpp::Node>("perf_pub", intra());
    std::uint64_t received = 0;
    auto sub = node->create_subscription<Twist>("cmd", rclcpp::QoS(kBatch), [&](const Twist&) { ++received; });
    auto pub = node->create_publisher<Twist>("cmd", rclcpp::QoS(kBatch));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto start = Clock::now();
    for (int sent = 0; sent < count; sent += kBatch) {
      for (int i = 0; i < kBatch; ++i) {
        pub->publish(std::make_unique<Twist>());
      }
      while (received < static_cast<std::uint64_t>(sent + kBatch)) {
        executor.spin_some();
      }
    }
    const double elapsed = seconds_since(start);
    add({"intra.publish_deliver", "ns/msg", elapsed / count * 1e9, -1, -1,
         "intra-process, SingleThreadedExecutor (" + std::to_string(received) + ")"});
  }
  {
    auto node = std::make_shared<rclcpp::Node>("perf_pool", intra());
    std::atomic<std::uint64_t> received{0};
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = group;
    auto sub = node->create_subscription<Twist>(
        "cmd", rclcpp::QoS(kBatch), [&](const Twist&) { received.fetch_add(1, std::memory_order_relaxed); }, sub_options);
    auto pub = node->create_publisher<Twist>("cmd", rclcpp::QoS(kBatch));
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    executor->add_node(node);
    Spinner spinner(executor);
    const int pool_count = count / 4;
    const auto start = Clock::now();
    for (int sent = 0; sent < pool_count; sent += kBatch) {
      for (int i = 0; i < kBatch; ++i) {
        pub->publish(std::make_unique<Twist>());
      }
      while (received.load() < static_cast<std::uint64_t>(sent + kBatch)) {
        std::this_thread::yield();
      }
    }
    const double elapsed = seconds_since(start);
    add({"intra.throughput_pool4", "Mmsg/s", pool_count / elapsed / 1e6, -1, -1,
         "MultiThreadedExecutor(4), all delivered (" + std::to_string(received.load()) + ")"});
  }
}

void intra_latency(const Options& options) {
  const int rounds = options.quick ? 2'000 : 20'000;
  auto ping = std::make_shared<rclcpp::Node>("perf_ping", intra());
  auto pong = std::make_shared<rclcpp::Node>("perf_pong", intra());
  auto to_ping = pong->create_publisher<Twist>("pong", 10);
  auto pong_sub = pong->create_subscription<Twist>("ping", 10, [&](Twist::UniquePtr m) { to_ping->publish(std::move(m)); });
  std::mutex mutex;
  std::condition_variable cv;
  bool back = false;
  auto ping_sub = ping->create_subscription<Twist>("pong", 10, [&](Twist::UniquePtr) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      back = true;
    }
    cv.notify_one();
  });
  auto to_pong = ping->create_publisher<Twist>("ping", 10);
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
  executor->add_node(ping);
  executor->add_node(pong);
  Spinner spinner(executor);
  std::vector<double> samples;
  for (int i = 0; i < rounds; ++i) {
    const auto start = Clock::now();
    to_pong->publish(std::make_unique<Twist>());
    std::unique_lock<std::mutex> lock(mutex);
    if (!cv.wait_for(lock, std::chrono::seconds(2), [&] { return back; })) {
      break;
    }
    back = false;
    samples.push_back(micros(Clock::now() - start));
  }
  add(latency("intra.rtt_pool4", std::move(samples), "ping-pong between two nodes, MultiThreadedExecutor(4), intra-process"));
}

void intra_fanout(const Options& options) {
  const int count = options.quick ? 2'000 : 20'000;
  constexpr int kBatch = 100;
  auto node = std::make_shared<rclcpp::Node>("perf_fanout", intra());
  std::uint64_t received = 0;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subs;
  for (int i = 0; i < 10; ++i) {
    subs.push_back(node->create_subscription<Image>("image", rclcpp::QoS(kBatch), [&](Image::ConstSharedPtr image) {
      ++received;
      (void)image->data[image->data.size() / 2];
    }));
  }
  auto pub = node->create_publisher<Image>("image", rclcpp::QoS(kBatch));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  // 만드는 시간은 빼고, 발행부터 구독자 10개 전달(spin)까지만 잰다.
  Clock::duration total{};
  for (int i = 0; i < count; ++i) {
    auto image = std::make_unique<Image>();
    image->data.resize(1024 * 1024);
    const auto start = Clock::now();
    pub->publish(std::move(image));
    while (received < static_cast<std::uint64_t>(i + 1) * 10) {
      executor.spin_some();
    }
    total += Clock::now() - start;
  }
  const double elapsed = std::chrono::duration<double>(total).count();
  add({"intra.fanout_1MiB_x10", "us/msg", elapsed / count * 1e6, -1, -1,
       "intra-process, 10 subscribers (ConstSharedPtr), new message each publish, delivery only (" + std::to_string(received) + ")"});
}

void timer_jitter(const Options& options, double hz) {
  const double period = 1.0 / hz;
  const double duration = options.quick ? 1.0 : 3.0;
  auto node = std::make_shared<rclcpp::Node>("perf_timer");
  std::mutex mutex;
  std::vector<Clock::time_point> ticks;
  auto timer = node->create_wall_timer(std::chrono::duration<double>(period), [&] {
    std::lock_guard<std::mutex> lock(mutex);
    ticks.push_back(Clock::now());
  });
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  {
    Spinner spinner(executor);
    std::this_thread::sleep_for(std::chrono::duration<double>(duration));
  }
  std::vector<double> errors;
  for (std::size_t i = 1; i < ticks.size(); ++i) {
    errors.push_back(std::abs(micros(ticks[i] - ticks[i - 1]) - period * 1e6));
  }
  const std::string label = hz >= 1000 ? "timer.jitter_1kHz" : "timer.jitter_" + std::to_string(static_cast<int>(hz)) + "Hz";
  add(latency(label, std::move(errors), "|period error|, wall timer, SingleThreadedExecutor"));
}

void timer_jitter_pool(const Options& options, double hz) {
  const double period = 1.0 / hz;
  const double duration = options.quick ? 1.0 : 3.0;
  auto node = std::make_shared<rclcpp::Node>("perf_timer_pool");
  std::mutex mutex;
  std::vector<Clock::time_point> ticks;
  auto timer = node->create_wall_timer(std::chrono::duration<double>(period), [&] {
    std::lock_guard<std::mutex> lock(mutex);
    ticks.push_back(Clock::now());
  });
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
  executor->add_node(node);
  {
    Spinner spinner(executor);
    std::this_thread::sleep_for(std::chrono::duration<double>(duration));
  }
  std::vector<double> errors;
  for (std::size_t i = 1; i < ticks.size(); ++i) {
    errors.push_back(std::abs(micros(ticks[i] - ticks[i - 1]) - period * 1e6));
  }
  add(latency("timer.jitter_1kHz_pool4", std::move(errors), "|period error|, wall timer, MultiThreadedExecutor(4)"));
}

// ---------------------------------------------------------------------------
// 프로세스 사이 (fork한 에코 노드, 기본 RMW)
// ---------------------------------------------------------------------------

rclcpp::QoS reliable_keep_all() { return rclcpp::QoS(rclcpp::KeepAll()).reliable(); }

[[noreturn]] void echo_peer() {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("perf_echo");
  auto pong = node->create_publisher<Image>("pong", reliable_keep_all());
  auto ping = node->create_subscription<Image>("ping", reliable_keep_all(), [&](Image::UniquePtr m) { pong->publish(std::move(m)); });
  std::uint64_t bulk = 0;
  std::int64_t expected = -1;
  Clock::time_point last_bulk = Clock::now();
  auto bulk_sub = node->create_subscription<Image>("bulk", reliable_keep_all(), [&](Image::ConstSharedPtr) {
    ++bulk;
    last_bulk = Clock::now();
  });
  auto ack = node->create_publisher<std_msgs::msg::String>("bulk_ack", reliable_keep_all());
  auto done = node->create_subscription<std_msgs::msg::String>("bulk_done", reliable_keep_all(),
                                                               [&](const std_msgs::msg::String& m) {
                                                                 expected = std::stoll(m.data);
                                                               });
  // 토픽 사이 순서가 보장되지 않으므로, 기대 개수에 닿거나 5초 동안 새 메시지가 없으면 답한다 (DDS 재전송 복구 시간보다 길게).
  auto check = node->create_wall_timer(std::chrono::milliseconds(1), [&] {
    if (expected >= 0 && (bulk >= static_cast<std::uint64_t>(expected) || seconds_since(last_bulk) > 5.0)) {
      std_msgs::msg::String reply;
      reply.data = std::to_string(bulk);
      ack->publish(reply);
      bulk = 0;
      expected = -1;
    }
  });
  auto service = node->create_service<std_srvs::srv::SetBool>(
      "perf/rpc", [](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                     std::shared_ptr<std_srvs::srv::SetBool::Response> response) { response->success = request->data; });
  std::thread stopper([] {
    char byte = 0;
    while (::read(STDIN_FILENO, &byte, 1) > 0) {
    }
    rclcpp::shutdown();
  });
  rclcpp::spin(node);
  stopper.join();
  std::_Exit(0);
}

void network(const Options& options) {
  int stop_pipe[2];
  if (::pipe(stop_pipe) != 0) {
    std::perror("pipe");
    return;
  }
  std::fflush(stdout);  // fork가 출력 버퍼를 복제하지 않게
  const pid_t child = ::fork();
  if (child == 0) {
    ::close(stop_pipe[1]);
    ::dup2(stop_pipe[0], STDIN_FILENO);
    echo_peer();
  }
  ::close(stop_pipe[0]);
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("perf_client");
    std::mutex mutex;
    std::condition_variable cv;
    std::uint64_t pongs = 0;
    std::string ack;
    auto pong_sub = node->create_subscription<Image>("pong", reliable_keep_all(), [&](Image::UniquePtr) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        ++pongs;
      }
      cv.notify_one();
    });
    auto ack_sub = node->create_subscription<std_msgs::msg::String>("bulk_ack", reliable_keep_all(),
                                                                    [&](const std_msgs::msg::String& m) {
                                                                      {
                                                                        std::lock_guard<std::mutex> lock(mutex);
                                                                        ack = m.data;
                                                                      }
                                                                      cv.notify_one();
                                                                    });
    auto ping = node->create_publisher<Image>("ping", reliable_keep_all());
    auto bulk = node->create_publisher<Image>("bulk", reliable_keep_all());
    auto done = node->create_publisher<std_msgs::msg::String>("bulk_done", reliable_keep_all());
    auto client = node->create_client<std_srvs::srv::SetBool>("perf/rpc");
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
    Spinner spinner(executor);

    // 디스커버리가 끝날 때까지 ping.
    bool ready = false;
    const auto deadline = Clock::now() + std::chrono::seconds(10);
    while (Clock::now() < deadline) {
      ping->publish(payload(64));
      std::unique_lock<std::mutex> lock(mutex);
      if (cv.wait_for(lock, std::chrono::milliseconds(50), [&] { return pongs > 0; })) {
        ready = true;
        break;
      }
    }
    if (!ready) {
      std::fprintf(stderr, "  network: echo peer not reachable\n");
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      for (const std::size_t bytes : {std::size_t{64}, std::size_t{1024}, std::size_t{64 * 1024}, std::size_t{1024 * 1024}}) {
        const int rounds = bytes >= 1024 * 1024 ? (options.quick ? 50 : 300) : (options.quick ? 500 : 5000);
        std::vector<double> samples;
        for (int i = 0; i < rounds + 20; ++i) {
          auto message = payload(bytes);  // 만드는 시간은 재지 않는다
          std::uint64_t target = 0;
          {
            std::lock_guard<std::mutex> lock(mutex);
            target = pongs + 1;
          }
          const auto start = Clock::now();
          ping->publish(std::move(message));
          std::unique_lock<std::mutex> lock(mutex);
          if (!cv.wait_for(lock, std::chrono::seconds(2), [&] { return pongs >= target; })) {
            break;
          }
          if (i >= 20) {
            samples.push_back(micros(Clock::now() - start));
          }
        }
        add(latency("net.rtt_" + size_label(bytes), std::move(samples), "two processes, default RMW, reliable"));
      }
      for (const std::size_t bytes : {std::size_t{1024}, std::size_t{64 * 1024}}) {
        const int count = bytes >= 64 * 1024 ? (options.quick ? 1'000 : 10'000) : (options.quick ? 20'000 : 200'000);
        const Image message = *payload(bytes);
        {
          std::lock_guard<std::mutex> lock(mutex);
          ack.clear();
        }
        const auto start = Clock::now();
        for (int i = 0; i < count; ++i) {
          bulk->publish(message);
        }
        std_msgs::msg::String marker;
        marker.data = std::to_string(count);
        done->publish(marker);
        std::unique_lock<std::mutex> lock(mutex);
        const bool finished = cv.wait_for(lock, std::chrono::seconds(60), [&] { return !ack.empty(); });
        const double elapsed = seconds_since(start);
        const double received = finished ? std::stod(ack) : 0.0;
        add({"net.throughput_" + size_label(bytes), "Mmsg/s", received / elapsed / 1e6, -1, -1,
             std::to_string(static_cast<long long>(received)) + "/" + std::to_string(count) + " delivered, " +
                 std::to_string(static_cast<int>(received * static_cast<double>(bytes) / elapsed / (1024 * 1024))) +
                 " MiB/s"});
      }
      if (client->wait_for_service(std::chrono::seconds(5))) {
        const int rounds = options.quick ? 500 : 5000;
        std::vector<double> samples;
        for (int i = 0; i < rounds + 20; ++i) {
          auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
          request->data = true;
          const auto start = Clock::now();
          auto future = client->async_send_request(request);
          if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
            break;
          }
          if (i >= 20) {
            samples.push_back(micros(Clock::now() - start));
          }
        }
        add(latency("net.rpc_rtt", std::move(samples), "service call, two processes"));
      }
    }
  }
  rclcpp::shutdown();
  ::close(stop_pipe[1]);
  int status = 0;
  ::waitpid(child, &status, 0);
}

void write_json(const std::string& path) {
  std::ofstream out(path);
  out << "{\n  \"framework\": \"ros2\",\n  \"results\": [\n";
  for (std::size_t i = 0; i < g_results.size(); ++i) {
    const auto& r = g_results[i];
    out << "    {\"name\": \"" << r.name << "\", \"unit\": \"" << r.unit << "\", \"value\": " << r.value;
    if (r.p99 >= 0.0) {
      out << ", \"p99\": " << r.p99 << ", \"max\": " << r.max;
    }
    if (!r.note.empty()) {
      out << ", \"note\": \"" << r.note << "\"";
    }
    out << "}" << (i + 1 < g_results.size() ? "," : "") << "\n";
  }
  out << "  ]\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if (argument == "--filter" && i + 1 < argc) {
      options.filter = argv[++i];
    } else if (argument == "--json" && i + 1 < argc) {
      options.json = argv[++i];
    } else if (argument == "--quick") {
      options.quick = true;
    } else {
      std::printf("usage: ros2_perf [--filter TEXT] [--quick] [--json FILE]\n");
      return argument == "--help" || argument == "-h" ? 0 : 2;
    }
  }
  const auto selected = [&](const char* group) {
    return options.filter.empty() || std::string(group).find(options.filter) != std::string::npos ||
           options.filter.find(group) != std::string::npos;
  };
  std::printf("ros2_perf%s (rmw: %s)\n", options.quick ? " (quick)" : "", rmw_get_implementation_identifier());
  // 네트워크는 fork를 쓰므로 rclcpp를 초기화하기 전에 먼저 돌린다 (자식/부모가 각자 init).
  if (selected("net.")) {
    network(options);
  }
  rclcpp::init(argc, argv);
  if (selected("intra.publish")) {
    intra_publish(options);
  }
  if (selected("intra.rtt")) {
    intra_latency(options);
  }
  if (selected("intra.fanout")) {
    intra_fanout(options);
  }
  if (selected("timer.")) {
    timer_jitter(options, 100.0);
    timer_jitter(options, 1000.0);
    timer_jitter_pool(options, 1000.0);
  }
  rclcpp::shutdown();
  if (!options.json.empty()) {
    write_json(options.json);
  }
  return 0;
}
