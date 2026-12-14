// srf_perf — SRF 성능 스위트.
//
// 시나리오 이름은 benchmarks/ros2/ros2_perf.cpp와 같다 (같은 기계에서 나란히 비교한다).
//   srf_perf                       # 전부
//   srf_perf --filter net.         # 이름에 net.이 들어간 것만
//   srf_perf --quick --json out.json
//
// 네트워크 시나리오는 fork()로 띄운 별도 프로세스(에코 피어)와 TCP loopback으로 잰다.
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/tf/tf.hpp"
#ifdef SRF_PERF_WITH_SIMULATOR
#include "srf_simulator/worlds/maze_world.hpp"
#endif
#ifdef SRF_PERF_WITH_BAG
#include <filesystem>

#include "srf_engine/app.hpp"
#include "srf/bag/recorder.hpp"
#endif

namespace {

using Clock = std::chrono::steady_clock;

struct Options {
  std::string filter;
  std::string json;
  bool quick = false;
  long fragment_threshold = -1;  // -1 = 기본값
  long send_buffer = -1;
};

void apply_network(const Options& options, srf_engine::net::PeerNetworkOptions& network) {
  if (options.fragment_threshold >= 0) {
    network.fragment_threshold = static_cast<std::size_t>(options.fragment_threshold);
  }
  if (options.send_buffer >= 0) {
    network.socket_send_buffer = static_cast<std::size_t>(options.send_buffer);
  }
}

struct Result {
  std::string name;
  std::string unit;
  double value = 0.0;  // 대표값 (지연이면 p50)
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

srf_engine::msgs::Image payload(std::size_t bytes) {
  srf_engine::msgs::Image image;
  image.encoding = "mono8";
  image.width = static_cast<std::uint32_t>(bytes);
  image.height = 1;
  image.step = static_cast<std::uint32_t>(bytes);
  image.data.assign(bytes, 0x5a);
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

bool wait_for(const std::function<bool()>& done, double seconds) {
  const auto deadline = Clock::now() + std::chrono::duration<double>(seconds);
  while (!done()) {
    if (Clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }
  return true;
}

// ---------------------------------------------------------------------------
// 프로세스 안
// ---------------------------------------------------------------------------

void intra_publish(const Options& options) {
  const int count = options.quick ? 200'000 : 2'000'000;
  {
    srf_engine::Context context;  // inline 실행기
    srf_engine::Node node(context, "perf_pub");
    std::uint64_t received = 0;
    node.subscribe<srf_engine::msgs::Twist>("cmd", [&](const srf_engine::msgs::Twist&) { ++received; }, srf_engine::QOS_KEEP_ALL);
    auto publisher = node.create_publisher<srf_engine::msgs::Twist>("cmd");
    const auto message = std::make_shared<const srf_engine::msgs::Twist>();
    const auto start = Clock::now();
    for (int i = 0; i < count; ++i) {
      publisher.publish(message);
    }
    const double elapsed = seconds_since(start);
    add({"intra.publish_deliver", "ns/msg", elapsed / count * 1e9, -1, -1,
         "inline, Publisher handle, callback included (" + std::to_string(received) + ")"});
  }
  {
    srf_engine::Context::Options context_options;
    context_options.executor_threads = 4;
    srf_engine::Context context(context_options);
    srf_engine::Node node(context, "perf_pool");
    std::atomic<std::uint64_t> received{0};
    node.subscribe<srf_engine::msgs::Twist>(
        "cmd", [&](const srf_engine::msgs::Twist&) { received.fetch_add(1, std::memory_order_relaxed); }, srf_engine::QOS_KEEP_ALL);
    auto publisher = node.create_publisher<srf_engine::msgs::Twist>("cmd");
    const auto message = std::make_shared<const srf_engine::msgs::Twist>();
    const int pool_count = count / 4;
    const auto start = Clock::now();
    for (int i = 0; i < pool_count; ++i) {
      publisher.publish(message);
    }
    context.executor().join();
    const double elapsed = seconds_since(start);
    add({"intra.throughput_pool4", "Mmsg/s", pool_count / elapsed / 1e6, -1, -1,
         "4 workers, all delivered (" + std::to_string(received.load()) + ")"});
  }
}

#ifdef SRF_PERF_WITH_BAG
// 녹화를 켠 채로 같은 발행→전달을 잰다. 발행 스레드가 내는 추가 비용과, 기록 스레드가 못 따라가 버린 수를 보여 준다.
void intra_publish_recording(const Options& options) {
  const int count = options.quick ? 200'000 : 1'000'000;
  const std::string path = (std::filesystem::temp_directory_path() / "srf_perf_recording.mcap").string();
  srf::bag::RecorderOptions recorder_options;
  recorder_options.path = path;
  recorder_options.quiet = true;
  recorder_options.max_queue = static_cast<std::size_t>(count);  // 버리지 않게 넉넉히 (비용만 본다)
  auto recorder = std::make_unique<srf::bag::Recorder>(recorder_options);
  auto* recorder_ptr = recorder.get();
  std::uint64_t received = 0;
  double elapsed = 0.0;
  srf::bag::Recorder::Stats stats;
  {
    srf_engine::App app(nullptr, {}, srf_engine::extensions(std::move(recorder)));
    srf_engine::Node node(app.context(), "perf_rec");
    node.subscribe<srf_engine::msgs::Twist>("cmd", [&](const srf_engine::msgs::Twist&) { ++received; }, srf_engine::QOS_KEEP_ALL);
    auto publisher = node.create_publisher<srf_engine::msgs::Twist>("cmd");
    const auto message = std::make_shared<const srf_engine::msgs::Twist>();
    const auto start = Clock::now();
    for (int i = 0; i < count; ++i) {
      publisher.publish(message);
    }
    elapsed = seconds_since(start);
    node.shutdown();
    app.shutdown();  // 쌓인 것을 다 쓰고 닫는다
    stats = recorder_ptr->stats();
  }
  add({"intra.publish_deliver_recording", "ns/msg", elapsed / count * 1e9, -1, -1,
       "+ bag Recorder: " + std::to_string(stats.recorded) + " recorded, " + std::to_string(stats.dropped) +
           " dropped (" + std::to_string(received) + " delivered)"});
  std::filesystem::remove(path);
}
#endif

// 스레드 4개가 각자 다른 토픽에 동시에 발행 (inline: 콜백도 발행 스레드에서). 락 경합이 있으면 여기서 드러난다.
void intra_publish_parallel(const Options& options) {
  const int per_thread = options.quick ? 200'000 : 1'000'000;
  constexpr int kThreads = 4;
  srf_engine::Context context;
  srf_engine::Node node(context, "perf_parallel");
  std::vector<srf_engine::Publisher<srf_engine::msgs::Twist>> publishers;
  std::vector<std::unique_ptr<std::atomic<std::uint64_t>>> received;
  for (int t = 0; t < kThreads; ++t) {
    const std::string topic = "par" + std::to_string(t);
    received.push_back(std::make_unique<std::atomic<std::uint64_t>>(0));
    auto* counter = received.back().get();
    node.subscribe<srf_engine::msgs::Twist>(topic, [counter](const srf_engine::msgs::Twist&) { counter->fetch_add(1, std::memory_order_relaxed); },
                                     srf_engine::QOS_KEEP_ALL, srf_engine::CallbackGroup::Reentrant);
    publishers.push_back(node.create_publisher<srf_engine::msgs::Twist>(topic));
  }
  const auto start = Clock::now();
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; ++t) {
    threads.emplace_back([&, t] {
      // 스레드마다 자기 메시지 (같은 객체를 여러 스레드가 발행하면 참조 카운트 경합만 재게 된다)
      const auto message = std::make_shared<const srf_engine::msgs::Twist>();
      for (int i = 0; i < per_thread; ++i) {
        publishers[static_cast<std::size_t>(t)].publish(message);
      }
    });
  }
  for (auto& thread : threads) {
    thread.join();
  }
  const double elapsed = seconds_since(start);
  add({"intra.publish_parallel4", "Mmsg/s", kThreads * per_thread / elapsed / 1e6, -1, -1,
       "4 threads, each its own topic, inline delivery"});
}

void codec_costs(const Options& options) {
  const int count = options.quick ? 50'000 : 300'000;
  const auto* scan_codec = srf_engine::net::find_topic_type("sensor_msgs/LaserScan");
  const auto* odom_codec = srf_engine::net::find_topic_type("nav_msgs/Odometry");
  srf_engine::msgs::LaserScan scan;
  scan.ranges.assign(360, 1.5F);
  scan.intensities.assign(360, 100.0F);
  srf_engine::msgs::Odometry odom;
  srf_engine::net::RpcWriter writer;
  auto start = Clock::now();
  for (int i = 0; i < count; ++i) {
    writer.data.clear();
    scan_codec->encode(writer, &scan);
  }
  add({"codec.encode_scan_360", "ns/msg", seconds_since(start) / count * 1e9, -1, -1, "LaserScan 360 ranges + intensities"});
  const auto bytes = writer.data;
  start = Clock::now();
  for (int i = 0; i < count; ++i) {
    (void)scan_codec->decode(bytes.data(), bytes.size());
  }
  add({"codec.decode_scan_360", "ns/msg", seconds_since(start) / count * 1e9, -1, -1, "LaserScan 360 ranges + intensities"});
  start = Clock::now();
  for (int i = 0; i < count; ++i) {
    writer.data.clear();
    odom_codec->encode(writer, &odom);
  }
  add({"codec.encode_odom", "ns/msg", seconds_since(start) / count * 1e9, -1, -1, "Odometry (2 x 36 covariance)"});
}

// 두 노드 ping-pong (워커 4개). 한 노드의 콜백은 직렬(Strand)이고 노드끼리는 병렬.
void intra_latency(const Options& options) {
  const int rounds = options.quick ? 2'000 : 20'000;
  srf_engine::Context::Options context_options;
  context_options.executor_threads = 4;
  srf_engine::Context context(context_options);
  srf_engine::Node ping(context, "perf_ping");
  srf_engine::Node pong(context, "perf_pong");
  auto to_pong = ping.create_publisher<srf_engine::msgs::Twist>("ping");
  auto to_ping = pong.create_publisher<srf_engine::msgs::Twist>("pong");
  pong.subscribe<srf_engine::msgs::Twist>("ping", [&](const srf_engine::msgs::Twist& m) { to_ping.publish(m); });
  std::mutex mutex;
  std::condition_variable cv;
  bool back = false;
  ping.subscribe<srf_engine::msgs::Twist>("pong", [&](const srf_engine::msgs::Twist&) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      back = true;
    }
    cv.notify_one();
  });
  std::vector<double> samples;
  samples.reserve(static_cast<std::size_t>(rounds));
  for (int i = 0; i < rounds; ++i) {
    const auto start = Clock::now();
    to_pong.publish(srf_engine::msgs::Twist{});
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait(lock, [&] { return back; });
    back = false;
    samples.push_back(micros(Clock::now() - start));
  }
  add(latency("intra.rtt_pool4", std::move(samples), "ping-pong between two nodes, 4 workers"));
}

// 1 MiB 이미지를 구독자 10개에게. 복사가 없으면 크기와 무관하게 빠르다.
void intra_fanout(const Options& options) {
  const int count = options.quick ? 2'000 : 20'000;
  srf_engine::Context context;
  srf_engine::Node node(context, "perf_fanout");
  std::uint64_t received = 0;
  std::uint64_t bytes = 0;
  for (int i = 0; i < 10; ++i) {
    node.subscribe<srf_engine::msgs::Image>(
        "image",
        [&](const srf_engine::msgs::Image& image) {
          ++received;
          bytes += image.data[image.data.size() / 2];  // 실제로 읽는다
        },
        srf_engine::QOS_KEEP_ALL);
  }
  auto publisher = node.create_publisher<srf_engine::msgs::Image>("image");
  // ROS 2와 같은 조건: 발행마다 새 1 MiB 메시지. 만드는 시간은 빼고, 발행부터 구독자 10개 전달까지만 잰다.
  Clock::duration total{};
  for (int i = 0; i < count; ++i) {
    auto fresh = std::make_shared<srf_engine::msgs::Image>();
    fresh->data.resize(1024 * 1024);
    std::shared_ptr<const srf_engine::msgs::Image> message = std::move(fresh);
    const auto start = Clock::now();
    publisher.publish(message);
    total += Clock::now() - start;
  }
  add({"intra.fanout_1MiB_x10", "us/msg", micros(total) / count, -1, -1,
       "inline, 10 subscribers, new message each publish, delivery only (" + std::to_string(received) + ")"});
  // 같은 메시지를 다시 발행 (SRF만 가능: shared_ptr<const T>를 그대로 넘긴다).
  const auto image = std::make_shared<const srf_engine::msgs::Image>(payload(1024 * 1024));
  const auto start = Clock::now();
  for (int i = 0; i < count; ++i) {
    publisher.publish(image);
  }
  const double elapsed = seconds_since(start);
  add({"intra.fanout_1MiB_x10_reuse", "us/msg", elapsed / count * 1e6, -1, -1, "same shared message, zero-copy"});
  (void)bytes;
}

// threads=0: 스케줄러 스레드가 콜백까지 돌린다 (ROS 2 SingleThreadedExecutor와 같은 조건).
// threads>0: 콜백을 워커 풀로 넘긴다 (로봇 앱 기본 구성).
void timer_jitter(const Options& options, double hz, std::size_t threads) {
  const double period = 1.0 / hz;
  const double duration = options.quick ? 1.0 : 3.0;
  srf_engine::Context::Options context_options;
  context_options.executor_threads = threads;
  srf_engine::Context context(context_options);
  srf_engine::Node node(context, "perf_timer");
  std::mutex mutex;
  std::vector<Clock::time_point> ticks;
  ticks.reserve(static_cast<std::size_t>(hz * duration * 1.2) + 16);
  auto timer = node.create_timer(period, [&] {
    std::lock_guard<std::mutex> lock(mutex);
    ticks.push_back(Clock::now());
  });
  std::this_thread::sleep_for(std::chrono::duration<double>(duration));
  timer.cancel();
  std::vector<double> errors;
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (std::size_t i = 1; i < ticks.size(); ++i) {
      errors.push_back(std::abs(micros(ticks[i] - ticks[i - 1]) - period * 1e6));
    }
  }
  std::string label = hz >= 1000 ? "timer.jitter_1kHz" : "timer.jitter_" + std::to_string(static_cast<int>(hz)) + "Hz";
  if (threads > 0) {
    label += "_pool" + std::to_string(threads);
  }
  add(latency(label, std::move(errors),
              "|period error|, " + std::string(threads == 0 ? "single thread" : "worker pool") + ", " +
                  std::to_string(static_cast<int>(duration)) + "s"));
}

void tf_lookup(const Options& options) {
  srf_engine::Buffer buffer;
  for (int i = 0; i < 300; ++i) {
    srf_engine::msgs::Transform transform;
    transform.translation = {static_cast<double>(i) * 0.01, 0.0, 0.0};
    buffer.set_transform("odom", "base", static_cast<double>(i) * 0.01, transform);
  }
  const int count = options.quick ? 200'000 : 1'000'000;
  double sum = 0.0;
  const auto start = Clock::now();
  for (int i = 0; i < count; ++i) {
    sum += buffer.lookup_transform("odom", "base").transform.translation.x;
  }
  add({"tf.lookup", "ns/op", seconds_since(start) / count * 1e9, -1, -1, "300 samples, latest"});
  (void)sum;
}

#ifdef SRF_PERF_WITH_SIMULATOR
void lidar_rays(const Options& options) {
  srf_simulator::MazeWorld world(0);
  std::vector<double> angles(360);
  for (int i = 0; i < 360; ++i) {
    angles[static_cast<std::size_t>(i)] = static_cast<double>(i) * 0.017453292519943295;
  }
  std::vector<float> ranges;
  const int count = options.quick ? 2'000 : 10'000;
  const auto start = Clock::now();
  for (int i = 0; i < count; ++i) {
    world.ray_distances(0.0, 0.0, angles, 0.132, ranges);
  }
  add({"sim.lidar_360", "us/scan", seconds_since(start) / count * 1e6, -1, -1, "maze world"});
}
#endif

// ---------------------------------------------------------------------------
// 프로세스 사이 (fork한 에코 피어 + TCP loopback)
// ---------------------------------------------------------------------------

// 자식: ping → pong (받은 메시지를 그대로 다시 발행), bulk 개수 세기, rpc.
[[noreturn]] void echo_peer(int port_pipe, const Options& perf_options) {
  srf_engine::Context::Options options;
  apply_network(perf_options, options.network);
  options.network.name = "perf_echo";
  options.network.host = "127.0.0.1";
  options.network.port = 0;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "perf_echo");
  auto pong = node.create_publisher<srf_engine::msgs::Image>("pong");
  node.subscribe<srf_engine::msgs::Image>(
      "ping", [&](const srf_engine::msgs::Image& message) { pong.publish(message); }, srf_engine::QOS_KEEP_ALL);
  std::uint64_t bulk = 0;
  node.subscribe<srf_engine::msgs::Image>("bulk", [&](const srf_engine::msgs::Image&) { ++bulk; }, srf_engine::QOS_KEEP_ALL);
  node.subscribe<srf_engine::msgs::String>("bulk_done", [&](const srf_engine::msgs::String&) {
    node.publish("bulk_ack", srf_engine::msgs::String{std::to_string(bulk)}, srf_engine::QOS_KEEP_ALL);
    bulk = 0;
  }, srf_engine::QOS_KEEP_ALL);
  node.create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "perf/rpc", [](const srf_engine::msgs::SetBoolRequest& request) { return srf_engine::msgs::SetBoolResponse{request.data, ""}; });
  const std::uint16_t port = context.peer_network()->port();
  if (::write(port_pipe, &port, sizeof(port)) != sizeof(port)) {
    std::_Exit(1);
  }
  ::close(port_pipe);
  // 부모가 끝나면 stdin이 닫힌다 → 종료.
  char byte = 0;
  while (::read(STDIN_FILENO, &byte, 1) > 0) {
  }
  std::_Exit(0);
}

void network(const Options& options) {
  int port_pipe[2];
  int stop_pipe[2];
  if (::pipe(port_pipe) != 0 || ::pipe(stop_pipe) != 0) {
    std::perror("pipe");
    return;
  }
  std::fflush(stdout);  // fork가 출력 버퍼를 복제하지 않게
  const pid_t child = ::fork();
  if (child == 0) {
    ::close(port_pipe[0]);
    ::close(stop_pipe[1]);
    ::dup2(stop_pipe[0], STDIN_FILENO);
    echo_peer(port_pipe[1], options);
  }
  ::close(port_pipe[1]);
  ::close(stop_pipe[0]);
  std::uint16_t port = 0;
  if (::read(port_pipe[0], &port, sizeof(port)) != sizeof(port)) {
    std::fprintf(stderr, "echo peer failed\n");
    return;
  }

  srf_engine::Context::Options context_options;
  context_options.network.name = "perf_client";
  context_options.network.servers = {"127.0.0.1:" + std::to_string(port)};
  context_options.network.rpc_timeout_sec = 3.0;
  apply_network(options, context_options.network);
  srf_engine::Context context(context_options);
  srf_engine::Node node(context, "perf_client");

  std::mutex mutex;
  std::condition_variable cv;
  std::uint64_t pongs = 0;
  std::string ack;
  node.subscribe<srf_engine::msgs::Image>("pong", [&](const srf_engine::msgs::Image&) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++pongs;
    }
    cv.notify_one();
  }, srf_engine::QOS_KEEP_ALL);
  node.subscribe<srf_engine::msgs::String>("bulk_ack", [&](const srf_engine::msgs::String& message) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      ack = message.data;
    }
    cv.notify_one();
  }, srf_engine::QOS_KEEP_ALL);
  auto ping = node.create_publisher<srf_engine::msgs::Image>("ping", srf_engine::QOS_KEEP_ALL);
  auto bulk = node.create_publisher<srf_engine::msgs::Image>("bulk", srf_engine::QOS_KEEP_ALL);

  // 연결 + 구독 교환이 끝날 때까지 ping을 보낸다.
  const auto small = std::make_shared<const srf_engine::msgs::Image>(payload(64));
  const bool ready = wait_for([&] {
    ping.publish(small);
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, std::chrono::milliseconds(20), [&] { return pongs > 0; });
  }, 5.0);
  if (!ready) {
    std::fprintf(stderr, "  network: echo peer not reachable\n");
  } else {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    for (const std::size_t bytes : {std::size_t{64}, std::size_t{1024}, std::size_t{64 * 1024}, std::size_t{1024 * 1024}}) {
      const int rounds = bytes >= 1024 * 1024 ? (options.quick ? 50 : 300) : (options.quick ? 500 : 5000);
      const auto message = std::make_shared<const srf_engine::msgs::Image>(payload(bytes));
      std::vector<double> samples;
      for (int i = 0; i < rounds + 20; ++i) {
        std::uint64_t target = 0;
        {
          std::lock_guard<std::mutex> lock(mutex);
          target = pongs + 1;
        }
        const auto start = Clock::now();
        ping.publish(message);
        std::unique_lock<std::mutex> lock(mutex);
        if (!cv.wait_for(lock, std::chrono::seconds(2), [&] { return pongs >= target; })) {
          break;
        }
        if (i >= 20) {  // 처음 몇 번은 버린다 (워밍업)
          samples.push_back(micros(Clock::now() - start));
        }
      }
      add(latency("net.rtt_" + size_label(bytes), std::move(samples), "two processes, TCP loopback"));
    }
    {
      // 카메라 10 fps(1 MiB × 10/s)를 보내는 동안 작은 메시지(명령) 왕복 — 큰 메시지가 명령을 막는지.
      std::atomic<bool> streaming{true};
      const auto big = std::make_shared<const srf_engine::msgs::Image>(payload(1024 * 1024));
      auto stream_pub = node.create_publisher<srf_engine::msgs::Image>("bulk", srf_engine::QOS_SENSOR_DATA);
      std::thread streamer([&] {
        while (streaming.load()) {
          stream_pub.publish(big);
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      });
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      const auto small_message = std::make_shared<const srf_engine::msgs::Image>(payload(64));
      std::vector<double> samples;
      const int rounds = options.quick ? 150 : 500;
      for (int i = 0; i < rounds; ++i) {
        std::uint64_t target = 0;
        {
          std::lock_guard<std::mutex> lock(mutex);
          target = pongs + 1;
        }
        const auto start = Clock::now();
        ping.publish(small_message);
        std::unique_lock<std::mutex> lock(mutex);
        if (!cv.wait_for(lock, std::chrono::seconds(2), [&] { return pongs >= target; })) {
          break;
        }
        samples.push_back(micros(Clock::now() - start));
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(7));  // 이미지 주기와 어긋나게
      }
      streaming = false;
      streamer.join();
      node.publish("bulk_done", srf_engine::msgs::String{"done"}, srf_engine::QOS_KEEP_ALL);  // 에코 쪽 카운터를 비운다
      {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait_for(lock, std::chrono::seconds(5), [&] { return !ack.empty(); });
        ack.clear();
      }
      add(latency("net.rtt_64B_under_camera", std::move(samples), "command ping while streaming 1 MiB images at 10 fps"));
    }
    for (const std::size_t bytes : {std::size_t{1024}, std::size_t{64 * 1024}}) {
      const int count = bytes >= 64 * 1024 ? (options.quick ? 1'000 : 10'000) : (options.quick ? 20'000 : 200'000);
      const auto message = std::make_shared<const srf_engine::msgs::Image>(payload(bytes));
      {
        std::lock_guard<std::mutex> lock(mutex);
        ack.clear();
      }
      const auto start = Clock::now();
      for (int i = 0; i < count; ++i) {
        bulk.publish(message);
      }
      node.publish("bulk_done", srf_engine::msgs::String{"done"}, srf_engine::QOS_KEEP_ALL);
      std::unique_lock<std::mutex> lock(mutex);
      const bool done = cv.wait_for(lock, std::chrono::seconds(30), [&] { return !ack.empty(); });
      const double elapsed = seconds_since(start);
      const double received = done ? std::stod(ack) : 0.0;
      add({"net.throughput_" + size_label(bytes), "Mmsg/s", received / elapsed / 1e6, -1, -1,
           std::to_string(static_cast<long long>(received)) + "/" + std::to_string(count) + " delivered, " +
               std::to_string(static_cast<int>(received * static_cast<double>(bytes) / elapsed / (1024 * 1024))) +
               " MiB/s"});
    }
    {
      const int rounds = options.quick ? 500 : 5000;
      std::vector<double> samples;
      for (int i = 0; i < rounds + 20; ++i) {
        const auto start = Clock::now();
        try {
          (void)node.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("perf/rpc", {true});
        } catch (const std::exception& error) {
          std::fprintf(stderr, "  rpc failed: %s\n", error.what());
          break;
        }
        if (i >= 20) {
          samples.push_back(micros(Clock::now() - start));
        }
      }
      add(latency("net.rpc_rtt", std::move(samples), "service call, two processes"));
    }
  }
  context.shutdown();
  ::close(stop_pipe[1]);
  int status = 0;
  ::waitpid(child, &status, 0);
}

void write_json(const std::string& path) {
  std::ofstream out(path);
  out << "{\n  \"framework\": \"srf\",\n  \"results\": [\n";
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
    } else if (argument == "--fragment-threshold" && i + 1 < argc) {
      options.fragment_threshold = std::stol(argv[++i]);
    } else if (argument == "--sndbuf" && i + 1 < argc) {
      options.send_buffer = std::stol(argv[++i]);
    } else {
      std::printf("usage: srf_perf [--filter TEXT] [--quick] [--json FILE] [--fragment-threshold BYTES] [--sndbuf BYTES]\n");
      return argument == "--help" || argument == "-h" ? 0 : 2;
    }
  }
  const auto run = [&](const char* group, const std::function<void()>& body) {
    if (options.filter.empty() || std::string(group).find(options.filter) != std::string::npos ||
        options.filter.find(group) != std::string::npos) {
      body();
    }
  };
  std::printf("srf_perf%s\n", options.quick ? " (quick)" : "");
  // 네트워크는 fork를 쓰므로 스레드를 만들기 전에 먼저 돌린다.
  run("net.", [&] { network(options); });
  run("intra.publish", [&] { intra_publish(options); });
#ifdef SRF_PERF_WITH_BAG
  run("intra.publish", [&] { intra_publish_recording(options); });
#endif
  run("intra.publish_parallel", [&] { intra_publish_parallel(options); });
  run("intra.rtt", [&] { intra_latency(options); });
  run("codec.", [&] { codec_costs(options); });
  run("intra.fanout", [&] { intra_fanout(options); });
  run("timer.", [&] {
    timer_jitter(options, 100.0, 0);
    timer_jitter(options, 1000.0, 0);
    timer_jitter(options, 1000.0, 4);
  });
  run("tf.", [&] { tf_lookup(options); });
#ifdef SRF_PERF_WITH_SIMULATOR
  run("sim.", [&] { lidar_rays(options); });  // needs srf-simulator
#endif
  if (!options.json.empty()) {
    write_json(options.json);
  }
  return 0;
}
