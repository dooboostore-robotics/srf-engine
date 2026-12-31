#include "send_queue.hpp"

#include <algorithm>
#include <utility>

#include "../frame_header.hpp"

namespace srf_engine::net {

namespace {

constexpr std::size_t kMaxControlBytes = 16u * 1024u * 1024u;  // 밀린 제어 프레임: 이만큼 (또는 kMaxQueue 개) 밀리면 읽지 않는 상대다
// 한 번에 꺼내는 양: 꺼낸 것은 늦어도 버리거나 새것으로 바꿀 수 없으니 작게 둔다
constexpr std::size_t kWriteBatch = 256;
constexpr std::size_t kWriteTurn = 16u * 1024u;
constexpr auto kProgressEvery = std::chrono::milliseconds(200);  // 큰 RPC 가 가는 동안 기다리는 쪽에 알리는 간격 (rpc_timeout_sec 보다 훨씬 짧게)
constexpr std::size_t kAlwaysFragment = kMaxFrame / 2;           // fragment_threshold 를 꺼도 이보다 크면 조각으로 (프레임 하나의 상한을 넘지 않게)

// 기다리는 latched (KEEP_LAST): 새 것이 옛 것을 대신할 때만 버린다. 한 번 놓치면 다시 오지 않는다 (지도 · 면 · robot_description).
//   큐의 바이트 상한에 넣지 않는다 — 토픽 · 낸 노드마다 depth 개까지라 느린 상대에게도 그만큼만 쌓이고, 본문은 latched 에 둔 것을 같이 가리킨다
bool must_arrive(const Frame& frame) { return queue_keep(frame) > 0 && frame.payload[2] != 0; }

// 큐의 바이트 상한에 세는가. RPC 도 뺀다: 지도 파일 하나 (수십 MB) 가 가는 동안 명령이 "큐가 가득" 으로 버려지지 않게 (부르는 쪽 수만큼만 쌓인다)
bool counts(const Frame& frame) { return !must_arrive(frame) && !is_rpc(frame); }

// KEEP_LAST 를 세는 열쇠 = 토픽 + 낸 App (origin, 헤더는 압축해도 그대로): 중계하는 App 이 여러 로봇의 같은 latched 토픽 (slam_status …) 을
//   한 큐에 넣어도 서로 밀어내지 않게 — 토픽만 보면 나중에 붙은 App 이 로봇 하나 것만 받았다
//   그 App 의 노드마다 센다 (ROS 의 depth 는 발행자마다): 한 App 의 노드가 모두 내는 토픽 (diagnostics · latched) 에서 서로 밀어내지 않게. counts_by_node 와 같은 규칙 —
//   depth 1 인 명령만 App 마다다. 노드 이름 대신 프레임의 번호로 가린다: 이름표가 늦게 와도 넣을 때와 뺄 때의 열쇠가 같다
//   번호는 상대가 주는 것이라 묶는다: 그 뒤의 노드들은 하나로 센다 (latched 는 큐의 상한에 들지 않는다)
std::string keep_key(const Frame& frame) {
  return queue_topic(frame.topic) + '\0' + std::to_string(read_origin(frame).first) + (must_arrive(frame) || queue_keep(frame) > 1 ? ":" + std::to_string(std::min(read_node(frame), kMaxKnownNodes)) : "");
}
// 한 App 의 같은 토픽인가 (노드는 달라도): 도장의 번호를 함께 쓰니 서로 앞지르면 안 된다 — 받는 쪽은 번호가 밀린 것을 잠깐만 기다리고 버린다 (Sessions::verify)
bool same_channel(const Frame& a, const Frame& b) { return is_topic(a) && is_topic(b) && read_origin(a).first == read_origin(b).first && queue_topic(a.topic) == queue_topic(b.topic); }
// 이것이 먼저 닿아야 뒤의 토픽을 읽는다: 노드 이름표 · 새 세션
bool introduces(const Frame& frame) { return frame.type == kFrameSession || (frame.type == kFramePeerControl && frame.topic == "__nodes"); }
// 같은 토픽의 두 프레임이 같은 이름표 · 같은 세션으로 읽히나
bool introduced_alike(const Frame& a, const Frame& b) {
  if (read_node(a) != read_node(b)) return false;
  const auto one = read_address(a.topic), other = read_address(b.topic);
  return !one || !other || std::equal(one->second.begin(), one->second.end(), other->second.begin(), other->second.end(), [](const auto& x, const auto& y) { return x.second.session == y.second.session; });
}

}  // namespace

SendQueue::SendQueue(std::size_t fragment_threshold, std::function<bool(const Frame&)> expired)
    : threshold_(fragment_threshold > 0 ? std::min(fragment_threshold, kAlwaysFragment) : kAlwaysFragment), expired_(std::move(expired)) {}

void SendQueue::count(const Frame& frame, bool in_bulk) {
  if (counts(frame)) bytes_ += frame.payload.size();
  if (frame.type == kFramePeerControl) ++control_, control_bytes_ += frame.payload.size();
  if (queue_keep(frame) > 0) ++per_topic_[keep_key(frame)];
  if (in_bulk) ++bulk_per_topic_[queue_topic(frame.topic)];
}

bool SendQueue::bulky(const Frame& frame) const {
  if (introduces(frame)) return false;  // 커도 앞 줄로: 뒤따르는 작은 토픽이 앞지르지 않게. 세션은 큰 답과 토픽 (빈 글) 이 같아 그 뒤에 섰다
  // RPC 는 저마다 번호가 있어 차례가 없다: 큰 답 하나가 작은 답들을 세우지 않게 작은 것은 늘 앞 줄로
  return frame.payload.size() > threshold_ || (!is_rpc(frame) && bulk_per_topic_.contains(queue_topic(frame.topic)));
}

// 큰 것이 첫 조각을 내면 같은 토픽의 작은 것보다 앞서거나, 조각 사이에 그것이 닿아 받는 쪽이 모으던 것을 버린다 (on_frame). 이름표 · 세션도 먼저 가야 한다
//   줄에 설 때 한 번 본다: 같은 토픽의 새것은 큰 줄에 서고 (bulky), 나중에 온 이름표 · 세션까지 기다리면 끝이 없다 (보안을 켜면 구독 목록이 2 초마다 세션으로 나간다)
std::uint64_t SendQueue::after(const Frame& large) const {
  const auto topic = queue_topic(large.topic);
  const auto last = std::find_if(small_.rbegin(), small_.rend(), [&](const auto& queued) { return introduces(*queued) || (!is_rpc(large) && !is_rpc(*queued) && queue_topic(queued->topic) == topic); });
  return last == small_.rend() ? 0 : last->number;
}

void SendQueue::put(FramePtr frame) {
  const bool in_bulk = bulky(*frame);
  count(*frame, in_bulk);
  const auto number = in_bulk ? after(*frame) : ++last_number_;
  (in_bulk ? bulk_ : small_).push_back({std::move(frame), number});
}

void SendQueue::uncount(const Frame& frame, bool in_bulk) {
  if (counts(frame)) bytes_ -= frame.payload.size();
  if (frame.type == kFramePeerControl) --control_, control_bytes_ -= frame.payload.size();
  if (queue_keep(frame) > 0) {
    if (auto found = per_topic_.find(keep_key(frame)); found != per_topic_.end() && --found->second == 0) per_topic_.erase(found);
  }
  if (!in_bulk) return;
  if (auto found = bulk_per_topic_.find(queue_topic(frame.topic)); found != bulk_per_topic_.end() && --found->second == 0) bulk_per_topic_.erase(found);
}

void SendQueue::erase(Lane& from, Lane::iterator it) {
  uncount(**it, &from == &bulk_);
  from.erase(it);
}

// KEEP_LAST 의 가장 옛것 (oldest) 이 빠지고, 줄에서의 그 자리는 다음 것이 잇는다. 새것이 늘 맨 뒤로만 가면, 줄이 빠지는 것보다 자주 내는 토픽은 제 차례가 오기 전에 매번 다시 맨 뒤라 영영 가지 못한다.
//   잇는 자리는 토픽마다 하나 (맨 앞의 것) 뿐이다: 기다리는 것이 다 제자리를 지키면 그 뒤에 선 서비스 (E-STOP …) 가 depth 배만큼 더 기다린다
bool SendQueue::replace(Lane& lane, Lane::iterator oldest, const FramePtr& frame) {
  const bool state = must_arrive(*frame) && &lane == &small_;
  const auto origin = read_origin(*frame).first;
  const auto same_node = [&](const auto& queued) { return must_arrive(*queued) && read_origin(*queued).first == origin && read_node(*queued) == read_node(*frame); };
  // 앞의 자리로 갈 것: 토픽의 다음 것. 다른 노드가 낸 것이라도 그것이 먼저다. 없으면 frame
  const auto next = state ? lane.end() : std::find_if(oldest + 1, lane.end(), [&](const auto& queued) { return same_channel(*queued, *frame); });
  const bool alike = introduced_alike(**oldest, next == lane.end() ? *frame : **next);
  bool stays = (state || !alike) && std::any_of(oldest, lane.end(), [](const auto& queued) { return introduces(*queued); });  // 이름표 · 세션보다 앞에 서면 받는 쪽이 읽지 못한다
  if (state) {  // 당기는 것마다, 다른 노드가 낸 같은 토픽을 앞지르나
    const Frame* moving = frame.get();
    for (auto it = lane.end() - 1; !stays && it != oldest; --it) {
      if (same_node(*it)) moving = it->frame.get();
      else stays = same_channel(**it, *moving);
    }
  }
  if (stays) {
    erase(lane, oldest);
    return false;
  }
  uncount(**oldest, &lane == &bulk_);
  if (state) {
    // 한 노드의 작은 latched 들은 낸 차례를 지킨다 (E-STOP 의 세기는 누른 이름보다 먼저다): 뒤의 것들이 한 자리씩 당기고 새것이 그 마지막 자리에
    for (auto it = std::find_if(oldest + 1, lane.end(), same_node); it != lane.end(); it = std::find_if(it + 1, lane.end(), same_node)) oldest->frame = std::move(it->frame), oldest = it;
  } else if (next != lane.end()) {
    // 큰 줄의 자리는 처음 적은 번호를 지킨다: 갈릴 때마다 새로 적으면, 자주 내는 큰 토픽은 그 사이 줄 선 세션을 끝없이 기다린다. 노드나 세션이 다를 때만 제 것을 기다린다
    if (&lane == &bulk_ && !alike) oldest->number = next->number;
    oldest->frame = std::move(next->frame);
    lane.erase(next);
    return false;
  }
  if (bulky(*frame) != (&lane == &bulk_)) {
    lane.erase(oldest);
    return false;
  }
  if (&lane == &bulk_ && !alike) oldest->number = after(*frame);
  oldest->frame = frame;
  return true;
}

SendQueue::Offered SendQueue::offer(const FramePtr& frame, WhenFull when_full) {
  if (must_arrive(*frame) && (sending_ == frame || std::any_of(bulk_.begin(), bulk_.end(), [&](const auto& queued) { return queued.frame == frame; }))) return {Answer::repeated};  // 구독과 발행이 겹쳐 같은 것이 두 길로 왔다
  const std::size_t keep = queue_keep(*frame);
  // 남긴 것을 다시 주는 사이 새것이 먼저 줄을 섰다: 옛것이 새것을 밀어내지 않고 둘 다 간다 (2 × depth 개까지). 옛것은 받는 App 이 버린다 (first_latched) —
  //   여기서 버리면, 남의 이름으로 큰 순번을 지어 보낸 것이 진짜를 막는다 (중계는 도장을 확인하지 못한다)
  const auto passed = [&](const Frame& waiting) { return must_arrive(*frame) && newer(read_origin(waiting).second, read_origin(*frame).second); };
  // 보내고 있던 옛 지도: 새 것이 왔으면 나머지를 보내지 않는다 (받는 쪽은 새 것이 오면 모으던 것을 버린다)
  if (sending_ != nullptr && must_arrive(*frame) && queue_keep(*sending_) > 0 && keep_key(*sending_) == keep_key(*frame) && !passed(*sending_) &&
      per_topic_[keep_key(*frame)] >= keep && replaced_.insert(keep_key(*frame)).second) {
    uncount(*sending_, true);
    sending_.reset();
    ++dropped_;
  }
  // KEEP_LAST: 아직 안 나간 같은 토픽 프레임이 발행자 depth만큼 있으면 가장 오래된 것을 버린다.
  bool placed = false;
  auto* lane = &small_;  // 한 토픽이 두 줄에 있으면 (다른 노드가 큰 것을 냈다) 앞 줄의 것이 더 오래됐다
  if (keep > 0) {
    const auto key = keep_key(*frame);
    const auto waiting = per_topic_.find(key);
    if (waiting != per_topic_.end() && waiting->second >= keep) {
      const auto same = [&](const auto& queued) { return queue_keep(*queued) > 0 && keep_key(*queued) == key; };
      auto oldest = std::find_if(small_.begin(), small_.end(), same);
      if (oldest == small_.end()) lane = &bulk_, oldest = std::find_if(bulk_.begin(), bulk_.end(), same);
      if (oldest != lane->end() && (!passed(**oldest) || waiting->second >= 2 * keep)) {
        placed = replace(*lane, oldest, frame);
        ++dropped_;
      }
    }
  }
  // 제어 프레임 (구독 · 서비스 · 이름 광고) 은 버리지 않는다: 바뀔 때만 한 번 가므로 하나를 잃으면 상대는 끝내 모른다.
  //   끝없이 밀리면 끊는다: 읽지 않고 묻기만 하는 상대 (__ping → __pong) 가 메모리를 채우지 못하게. 다시 붙으면 광고를 새로 준다
  if (frame->type == kFramePeerControl && (control_ >= kMaxQueue || control_bytes_ >= kMaxControlBytes)) return {Answer::unread};
  Offered offered{placed ? Answer::placed : Answer::room};
  // WhenFull::queue 는 한도의 두 배까지 선다: 읽지 않는 상대가 메모리를 채우지 못하게
  const std::size_t times = when_full == WhenFull::queue ? 2 : 1;
  if ((placed ? bytes_ >= times * kMaxQueueBytes : full(times)) && !must_arrive(*frame) && frame->type != kFramePeerControl) {
    // 버릴 수 있는 프레임(KEEP_LAST 토픽, latched 는 빼고)을 오래된 것부터 버린다.
    const auto droppable = [&](const auto& queued) { return queued.frame != frame && queue_keep(*queued) > 0 && !must_arrive(*queued); };
    auto victim = std::find_if(bulk_.begin(), bulk_.end(), droppable);  // 큰 것부터 버린다
    auto* from = &bulk_;
    if (victim == bulk_.end()) {
      victim = std::find_if(small_.begin(), small_.end(), droppable);
      from = &small_;
    }
    if (victim != from->end()) {
      offered.lost = victim->frame;
      lose(**victim);
      erase(*from, victim);
    } else if (placed) {  // 옛것의 자리에 섰다: 줄이 길어지지 않는다
    } else if (keep > 0 || when_full != WhenFull::wait) {
      lose(*frame);  // 큐가 버릴 수 없는 프레임으로만 찼다: 새 KEEP_LAST 프레임 · 기다리지 않는 (중계) 프레임을 버린다
      return {Answer::refused, frame};
    } else {
      return {Answer::wait};
    }
  }
  if (placed) count(*frame, lane == &bulk_);
  return offered;
}

void SendQueue::lose(const Frame& frame) { ++dropped_, ++lost_, events_lost_ += tells_calls(frame) ? 1 : 0; }

bool SendQueue::late(const Frame& frame) {
  if (queue_keep(frame) == 0 || !expired_(frame)) return false;
  ++dropped_;
  return true;
}

SendQueue::Turn SendQueue::next() {
  Turn turn;
  for (std::size_t bytes = 0; !small_.empty() && turn.small.size() < kWriteBatch && bytes < kWriteTurn;) {
    auto frame = std::move(small_.front().frame);
    small_.pop_front();
    uncount(*frame, false);
    if (late(*frame)) continue;
    bytes += frame->payload.size(), small_bytes_ += frame->payload.size(), ++small_sent_;
    turn.small.push_back(std::move(frame));
  }
  while (sending_ == nullptr && !bulk_.empty()) {
    if (late(*bulk_.front())) {
      erase(bulk_, bulk_.begin());
      continue;
    }
    if (!small_.empty() && small_.front().number <= bulk_.front().number) break;
    sending_ = std::move(bulk_.front().frame);
    bulk_.pop_front();
    sending_offset_ = 0;
    sending_id_ = next_id_++;
  }
  if (const auto now = std::chrono::steady_clock::now(); (sending_ != nullptr || !bulk_.empty()) && now - told_progress_ > kProgressEvery) {
    told_progress_ = now;
    if (sending_ != nullptr && is_rpc(*sending_)) turn.moving.push_back(sending_);
    for (const auto& waiting : bulk_) if (is_rpc(*waiting)) turn.moving.push_back(waiting.frame);
  }
  // 큰 프레임은 작은 줄이 빌 때, 아니면 작은 것이 정한 만큼 나갈 때마다 조각 하나.
  if (sending_ != nullptr && (small_.empty() || small_sent_ >= kSmallPerFragment || small_bytes_ >= kSmallBytesPerFragment)) {
    small_sent_ = small_bytes_ = 0;
    turn.fragment = {sending_, sending_id_, sending_offset_, std::min(kFragmentSize, sending_->payload.size() - sending_offset_)};
    sending_offset_ += turn.fragment.size;
    if (sending_offset_ >= sending_->payload.size()) {
      if (!replaced_.empty() && queue_keep(*sending_) > 0) replaced_.erase(keep_key(*sending_));
      uncount(*sending_, true);
      sending_.reset();
    }
  }
  return turn;
}

}  // namespace srf_engine::net
