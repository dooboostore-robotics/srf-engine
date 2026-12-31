#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "srf_engine/net/net_protocol.hpp"

namespace srf_engine::net {

// 연결 하나의 보내기 줄: 다음에 무엇이 나가나, 새것이 무엇을 밀어내나, 가득이면 무엇을 버리나 (규칙과 까닭은 docs/peer-network.md 8).
//   소켓 · 암호 · 잠금 · 기다리기는 모른다: Peer 가 제 잠금 (queue_mutex) 을 쥔 채 부른다
class SendQueue {
 public:
  using FramePtr = std::shared_ptr<const Frame>;

  // 상한. 넘치면 KEEP_LAST 토픽 프레임부터 버리고, 버릴 수 없는 프레임 (KEEP_ALL 토픽, RPC, 제어) 은 자리가 날 때까지 발행자를 잠깐 기다리게 한다
  static constexpr std::size_t kMaxQueue = 4096;
  static constexpr std::size_t kMaxQueueBytes = 64u * 1024u * 1024u;
  // 큰 프레임 (PeerNetworkOptions::fragment_threshold 초과) 은 조각으로 나눠, 작은 줄이 빌 때 (아니면 작은 것이 kSmallPerFragment 개나 kSmallBytesPerFragment 나갈 때마다) 하나씩 보낸다.
  // 그래서 1 MiB 이미지를 보내는 중에도 명령(cmd_vel 등)은 조각 하나만큼만 기다린다.
  static constexpr std::size_t kFragmentSize = 32u * 1024u;
  static constexpr std::size_t kSmallPerFragment = 128, kSmallBytesPerFragment = 128u * 1024u;  // 바이트도 센다: 작은 줄에는 큰 것보다 조금 작은 카메라 영상도 선다

  // 큐가 버릴 수 없는 프레임으로 가득일 때: 자리를 기다린다 · 버리고 센다 · 상한을 넘겨 줄을 세운다 (액션의 결과: 부른 쪽이 기다리는 하나)
  enum class WhenFull { wait, drop, queue };

  enum class Answer {
    room,      // 자리가 있다: put 하거나, 줄이 비었으면 바로 쓴다
    placed,    // 옛것의 자리에 섰다
    repeated,  // 같은 것이 이미 줄에 있다
    refused,   // 자리가 없어 버렸다
    wait,      // 자리가 없다: full 이 풀리면 put, 끝내 안 풀리면 lose
    unread,    // 제어 프레임이 너무 밀렸다: 읽지 않는 상대다
  };
  struct Offered {
    Answer answer = Answer::room;
    FramePtr lost{};  // 자리가 없어 버린 것: 앞서 줄 서 있던 것이거나 (room · placed) 이 프레임 (refused)
  };
  struct Fragment {
    FramePtr of{};  // 없으면 이번에는 조각이 없다
    std::uint32_t id = 0;
    std::size_t offset = 0, size = 0;
  };
  // 한 번에 쓸 것. 작은 것들이 먼저다
  struct Turn {
    std::vector<FramePtr> small{};
    Fragment fragment{};
    std::vector<FramePtr> moving{};  // 가고 있거나 그 뒤에서 기다리는 큰 RPC: 기다리는 쪽에 알린다 (가끔만 채운다)
  };
  struct Stats {
    std::size_t frames = 0, bytes = 0;
    std::uint64_t dropped = 0;      // 안 보낸 것 모두 (새것에 밀린 것도)
    std::uint64_t lost = 0;         // 버리면 안 되는데 못 보낸 것: dropped 와 달리 KEEP_LAST 로 새 것에 밀린 것은 세지 않는다
    std::uint64_t events_lost = 0;  // lost 가운데 서비스 · 액션이 불린 것을 알리는 것: 녹화가 몇 개를 못 받았는지 적는다
  };

  // fragment_threshold: 0 = 프레임 하나의 상한에 가까울 때만 나눈다. expired: lifespan 이 확실히 지났나 (보낼 차례에 묻는다)
  SendQueue(std::size_t fragment_threshold, std::function<bool(const Frame&)> expired);

  [[nodiscard]] Offered offer(const FramePtr& frame, WhenFull when_full);
  void put(FramePtr frame);
  void lose(const Frame& frame);  // 못 보낸 것으로 센다
  [[nodiscard]] Turn next();

  [[nodiscard]] bool empty() const { return small_.empty() && bulk_.empty() && sending_ == nullptr; }
  [[nodiscard]] bool full(std::size_t times = 1) const { return small_.size() + bulk_.size() >= times * kMaxQueue || bytes_ >= times * kMaxQueueBytes; }
  [[nodiscard]] Stats stats() const { return {small_.size() + bulk_.size(), bytes_, dropped_, lost_, events_lost_}; }

 private:
  // 줄의 한 자리. 번호는 자리의 것이라, 프레임이 앞자리로 옮겨 가도 줄의 번호는 늘 커지는 차례다
  struct Place {
    FramePtr frame;
    std::uint64_t number = 0;  // 작은 줄: 설 때마다 1 씩 는다. 큰 줄: 작은 줄에서 이 번호까지 나간 뒤에 시작한다 (after)
    const Frame& operator*() const { return *frame; }
    const Frame* operator->() const { return frame.get(); }
  };
  using Lane = std::deque<Place>;

  void erase(Lane& from, Lane::iterator it);
  [[nodiscard]] bool replace(Lane& lane, Lane::iterator oldest, const FramePtr& frame);  // true: frame 이 그 자리에 섰다 (아직 세지 않았다)
  [[nodiscard]] bool bulky(const Frame& frame) const;                                   // 큰 줄에 설 것인가
  [[nodiscard]] std::uint64_t after(const Frame& large) const;  // 지금 작은 줄에 있는, large 보다 먼저 가야 할 마지막 것의 번호 (없으면 0)
  [[nodiscard]] bool late(const Frame& frame);                  // 보낼 차례가 왔지만 lifespan 이 이미 지났다: 버리고 센다
  void count(const Frame& frame, bool in_bulk);
  void uncount(const Frame& frame, bool in_bulk);

  const std::size_t threshold_;
  const std::function<bool(const Frame&)> expired_;
  Lane small_;  // 작은 프레임 (먼저 나간다)
  Lane bulk_;   // 큰 프레임 (조각으로 나간다)
  std::uint64_t last_number_ = 0;
  std::unordered_map<std::string, std::size_t> bulk_per_topic_;  // bulk (+ 보내는 중) 에 있는 토픽별 수: 같은 토픽은 순서를 지키려고 뒤에 선다
  std::unordered_map<std::string, std::size_t> per_topic_;       // KEEP_LAST 대기 프레임 수 (keep_key: 토픽 + 낸 App)
  FramePtr sending_;                                             // 지금 조각으로 보내는 큰 프레임
  std::size_t sending_offset_ = 0;
  std::uint32_t sending_id_ = 0, next_id_ = 1;
  std::set<std::string> replaced_;  // 보내다 새 것으로 갈아탄 토픽 (keep_key): 하나를 끝까지 보낼 때까지 또 갈아타지 않는다 — 느린 연결에서 자주 바뀌는 지도가 영영 안 가지 않게
  std::size_t small_sent_ = 0, small_bytes_ = 0;  // 지난 조각 뒤로 나간 작은 프레임
  std::size_t bytes_ = 0;
  std::size_t control_ = 0, control_bytes_ = 0;  // 그중 제어 프레임
  std::uint64_t dropped_ = 0, lost_ = 0, events_lost_ = 0;
  std::chrono::steady_clock::time_point told_progress_{};
};

}  // namespace srf_engine::net
