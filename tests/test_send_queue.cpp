// 보내기 줄의 규칙 (docs/peer-network.md 8) 을 소켓 없이: 줄에 세우고 꺼내 본다. 연결까지 낀 것은 test_send_order.cpp
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../src/net/frame_header.hpp"
#include "../src/net/pack.hpp"
#include "../src/net/send/send_queue.hpp"
#include "test_framework.hpp"

using namespace srf_engine;
using namespace srf_engine::net;
using Answer = SendQueue::Answer;
using WhenFull = SendQueue::WhenFull;

namespace {

constexpr std::size_t kThreshold = 128 * 1024;

SendQueue::FramePtr topic(const std::string& name, QoS qos, std::uint32_t seq, std::size_t size = 0, std::uint32_t node = 1) {
  RpcWriter writer;
  write_qos(writer, qos, 7, seq, 0.0, node);
  writer.data.resize(kQosHeaderSize + size);
  return std::make_shared<const Frame>(Frame{kFramePeerTopic, name, Kind::String, std::move(writer.data)});
}
SendQueue::FramePtr other(std::uint8_t type, const std::string& name = {}, std::size_t size = 1) { return std::make_shared<const Frame>(Frame{type, name, Kind::Rpc, std::vector<std::uint8_t>(size)}); }
SendQueue::FramePtr session() { return other(kFrameSession); }
SendQueue::FramePtr names() { return other(kFramePeerControl, "__nodes"); }

// 토픽은 "이름 순번", 나머지는 이름이나 "session" · "rpc"
std::string text(const Frame& frame) {
  if (is_topic(frame)) return frame.topic + std::to_string(read_origin(frame).second);
  return frame.type == kFrameSession ? "session" : is_rpc(frame) ? "rpc" : frame.topic;
}

class Line {
 public:
  SendQueue queue{kThreshold, [this](const Frame& frame) { return text(frame) == expired; }};
  std::string expired;

  Answer add(const SendQueue::FramePtr& frame, WhenFull when_full = WhenFull::drop) {
    const auto answer = queue.offer(frame, when_full).answer;
    if (answer == Answer::room) queue.put(frame);
    return answer;
  }
  // 줄이 빌 때까지 나간 차례. 큰 것은 첫 조각의 자리에 "[이름" 으로, 다 가면 "이름]"
  std::string drain() {
    std::string out;
    const auto say = [&](const std::string& word) { out += (out.empty() ? "" : " ") + word; };
    while (!queue.empty()) {
      const auto turn = queue.next();
      for (const auto& frame : turn.small) say(text(*frame));
      if (const auto& part = turn.fragment; part.of != nullptr) {
        if (part.offset == 0) say("[" + text(*part.of));
        if (part.offset + part.size == part.of->payload.size()) say(text(*part.of) + "]");
      }
    }
    return out;
  }
};

}  // namespace

SRF_TEST(send_queue_keeps_the_order_and_the_depth) {
  Line line;
  for (std::uint32_t i = 1; i <= 3; ++i) line.add(topic("a", QOS_KEEP_ALL, i));
  line.add(other(kFrameRpcRequest));
  for (std::uint32_t i = 1; i <= 3; ++i) line.add(topic("b", QoS{2}, i));
  CHECK_EQ(line.queue.stats().frames, 6U);
  CHECK_EQ(line.drain(), "a1 a2 a3 rpc b2 b3");
  CHECK_EQ(line.queue.stats().dropped, 1U);
  CHECK_EQ(line.queue.stats().lost, 0U);  // 새것에 밀린 것은 잃은 것이 아니다
  CHECK_EQ(line.queue.stats().bytes, 0U);
}

SRF_TEST(send_queue_gives_the_place_of_the_oldest_to_the_next) {
  Line line;
  line.add(topic("cmd", QoS{1}, 1)), line.add(topic("scan", QoS{2}, 1)), line.add(topic("scan", QoS{2}, 2)), line.add(other(kFrameRpcRequest));
  CHECK(line.add(topic("cmd", QoS{1}, 2)) == Answer::placed);
  CHECK(line.add(topic("scan", QoS{2}, 3)) == Answer::room);  // 앞자리는 scan2 가 잇고 새것은 맨 뒤로
  CHECK_EQ(line.drain(), "cmd2 scan2 rpc scan3");

  // 이름표 앞으로는 가지 않는다: 받는 쪽이 읽지 못한다
  line.add(topic("cmd", QoS{2}, 1, 0, 1)), line.add(topic("cmd", QoS{2}, 2, 0, 1)), line.add(names());
  line.add(topic("map", QOS_LATCHED, 1)), line.add(names()), line.add(topic("map", QOS_LATCHED, 2));
  CHECK_EQ(line.drain(), "cmd1 cmd2 __nodes __nodes map2");
}

SRF_TEST(send_queue_moves_the_latched_ones_of_a_node_up_together) {
  Line line;
  line.add(topic("level", QOS_LATCHED, 1)), line.add(topic("scan", QoS{1}, 1)), line.add(topic("who", QOS_LATCHED, 2));
  line.add(topic("level", QOS_LATCHED, 3));
  CHECK_EQ(line.drain(), "who2 scan1 level3");
}

SRF_TEST(send_queue_starves_neither_the_small_nor_the_large) {
  // 작은 줄이 비지 않아도 큰 것은 128 개마다 · 128 KiB 마다 한 조각씩 간다
  for (const std::size_t size : {std::size_t{0}, std::size_t{50'000}}) {
    Line line;
    line.add(topic("map", QOS_LATCHED, 1, 4 * SendQueue::kFragmentSize));
    std::size_t sent = 0, bytes = 0, fragments = 0;
    std::uint32_t seq = 0;
    for (int turns = 0; turns < 10'000 && fragments < 5; ++turns) {
      while (line.queue.stats().frames < 600) line.add(topic("image", QOS_KEEP_ALL, ++seq, size));
      const auto turn = line.queue.next();
      std::size_t taken = 0;
      for (const auto& frame : turn.small) taken += frame->payload.size();
      CHECK(taken < 16 * 1024 + kQosHeaderSize + size);  // 꺼낸 것은 바꿀 수 없다: 조금씩
      sent += turn.small.size(), bytes += taken;
      if (turn.fragment.of == nullptr) continue;
      CHECK(sent >= SendQueue::kSmallPerFragment || bytes >= SendQueue::kSmallBytesPerFragment);
      CHECK(sent < 2 * SendQueue::kSmallPerFragment + 256 && bytes < SendQueue::kSmallBytesPerFragment + 16 * 1024 + kQosHeaderSize + size);
      sent = bytes = 0, ++fragments;
    }
    CHECK_EQ(fragments, 5U);
  }
}

SRF_TEST(send_queue_starts_a_large_one_after_what_it_needs) {
  // 작은 줄의 앞 256 개가 한 번에 나가므로, 그보다 뒤에 그것들을 세운다. 조각은 이미 128 개가 나가 있다
  const auto position = [](const SendQueue::FramePtr& needed, bool later) {
    Line line;
    for (std::uint32_t i = 1; i <= 300; ++i) line.add(topic("tf", QOS_KEEP_ALL, i));
    if (!later) line.add(needed);
    line.add(topic("map", QoS{2}, 9, kThreshold));
    if (later) line.add(needed);
    for (std::uint32_t i = 301; i <= 900; ++i) line.add(topic("tf", QOS_KEEP_ALL, i));
    const auto out = line.drain();
    return out.find("[map9") < out.find(text(*needed));
  };
  CHECK(!position(topic("map", QoS{2}, 8), false));  // 같은 토픽의 작은 것
  CHECK(!position(names(), false));
  CHECK(!position(session(), false));
  CHECK(position(session(), true));  // 나중 세션은 기다리지 않는다
  CHECK(position(topic("map", QoS{2}, 10), true));  // 뒤에 온 작은 것도 큰 줄에 선다: 앞지르지 않는다
  CHECK(position(topic("odom", QoS{2}, 1), false));

  Line line;  // 큰 답과 세션은 토픽이 같다 (빈 글): 그래도 세션은 뒤따르는 토픽보다 먼저다
  line.add(other(kFrameRpcResponse, {}, 2 * kThreshold)), line.add(session()), line.add(topic("cmd", QoS{1}, 1));
  CHECK_EQ(line.drain(), "session cmd1 [rpc rpc]");
}

SRF_TEST(send_queue_keeps_the_wait_of_a_large_one_when_a_newer_takes_its_place) {
  Line line;
  for (std::uint32_t i = 1; i <= 300; ++i) line.add(topic("tf", QOS_KEEP_ALL, i));
  line.add(topic("map", QoS{1}, 1, kThreshold));
  for (std::uint32_t i = 2; i <= 5; ++i) line.add(session()), CHECK(line.add(topic("map", QoS{1}, i, kThreshold)) == Answer::placed);
  const auto out = line.drain();
  CHECK(out.find("[map5") < out.find("session"));
  CHECK(out.find("map4") == std::string::npos);
}

SRF_TEST(send_queue_leaves_a_half_sent_latched_one_once) {
  Line line;
  const auto map = [](std::uint32_t seq) { return topic("map", QOS_LATCHED, seq, 4 * SendQueue::kFragmentSize); };
  const auto first = map(1);
  line.add(first);
  CHECK(line.queue.next().fragment.of == first);
  CHECK(line.add(first) == Answer::repeated);
  line.add(map(2));  // 1 의 나머지는 보내지 않는다
  auto part = line.queue.next().fragment;
  CHECK_EQ(text(*part.of), "map2");
  CHECK_EQ(part.offset, 0U);
  line.add(map(3));  // 또 갈아타면 영영 못 간다: 2 를 끝까지
  CHECK_EQ(line.drain(), "map2] [map3 map3]");
}

SRF_TEST(send_queue_does_not_send_what_outlived_its_lifespan) {
  Line line;
  line.add(topic("cmd", QoS{2}, 1)), line.add(topic("cmd", QoS{2}, 2)), line.add(topic("all", QOS_KEEP_ALL, 1)), line.add(topic("cloud", QoS{2}, 1, kThreshold)), line.add(topic("cloud", QoS{2}, 2, kThreshold));
  line.expired = "cmd1";
  const auto turn = line.queue.next();
  CHECK_EQ(turn.small.size(), 2U);
  CHECK_EQ(text(*turn.small.front()), "cmd2");
  CHECK_EQ(line.queue.stats().dropped, 1U);
  line.expired = "cloud2";  // cloud1 은 이미 가고 있다
  CHECK_EQ(line.drain(), "cloud1]");
  CHECK_EQ(line.queue.stats().dropped, 2U);
  CHECK_EQ(line.queue.stats().lost, 0U);

  line.add(topic("all", QOS_KEEP_ALL, 2));  // KEEP_ALL 은 버리지 않는다
  line.expired = "all2";
  CHECK_EQ(line.drain(), "all2");
}

SRF_TEST(send_queue_when_full) {
  Line line;
  line.add(topic("map", QOS_LATCHED, 1)), line.add(topic("scan", QoS{1}, 1));
  for (std::uint32_t i = 1; !line.queue.full(); ++i) line.add(topic("all", QOS_KEEP_ALL, i));
  CHECK_EQ(line.queue.stats().frames, SendQueue::kMaxQueue);

  // 버릴 수 있는 것부터 버린다: latched 는 빼고
  const auto offered = line.queue.offer(topic("all", QOS_KEEP_ALL, 9000), WhenFull::wait);
  CHECK(offered.answer == Answer::room);
  CHECK(offered.lost != nullptr && text(*offered.lost) == "scan1");
  CHECK_EQ(line.queue.stats().lost, 1U);
  line.queue.put(topic("all", QOS_KEEP_ALL, 9000));

  CHECK(line.queue.offer(topic("all", QOS_KEEP_ALL, 9001), WhenFull::wait).answer == Answer::wait);
  CHECK(line.queue.offer(topic("all", QOS_KEEP_ALL, 9001), WhenFull::drop).answer == Answer::refused);
  CHECK(line.queue.offer(topic("scan", QoS{1}, 2), WhenFull::wait).answer == Answer::refused);
  CHECK(line.queue.offer(other(kFrameRpcResponse), WhenFull::queue).answer == Answer::room);  // 두 배까지
  CHECK(line.queue.offer(topic("other_map", QOS_LATCHED, 1), WhenFull::drop).answer == Answer::room);
  CHECK_EQ(line.queue.stats().lost, 3U);

  // 알릴 것은 늘 선다. 그것만 끝없이 밀리면 읽지 않는 상대다
  for (std::size_t i = 0; i < SendQueue::kMaxQueue; ++i) CHECK(line.add(names()) == Answer::room);
  CHECK(line.add(names()) == Answer::unread);
}
