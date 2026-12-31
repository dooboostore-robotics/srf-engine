#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "session.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine::net {

// 피어 토픽 프레임. payload = [u16 depth (0 = KEEP_ALL)][u8 durability][u64 origin][u32 seq][f64 sent][f64 lifespan][f64 deadline][메시지].
//   sent: 처음 발행한 App 의 시각 (Context::now — 받는 쪽이 시계 차이로 고쳐 나이를 잰다). lifespan · deadline: 발행자의 QoS (초, 0 = 없음)
//   depth·durability: 발행자의 QoS를 그대로 실어 보내, 받는 쪽이 토픽 이름으로 QoS를 추측하지 않게 한다.
//   origin·seq: 처음 발행한 프로세스(PeerNetwork)의 무작위 ID와 그 안의 순번. 받은 토픽은 다른 피어에게
//     중계되므로(사슬·별 구성에서 전체로 퍼진다) 고리(A–B–C–A)에서 같은 메시지가 계속 돌 수 있다 →
//     이미 본 (origin, seq)와 자기 origin 이 되돌아온 것은 버린다. 중계할 때는 원래 origin·seq 를 그대로.
//   크기는 kQosHeaderSize (pack.hpp). 읽는 함수는 is_topic 인 프레임에만 부른다
void write_qos(RpcWriter& writer, QoS qos, std::uint64_t origin, std::uint32_t seq, double sent, std::uint32_t node);
[[nodiscard]] QoS read_qos(const Frame& frame);
[[nodiscard]] std::pair<std::uint64_t, std::uint32_t> read_origin(const Frame& frame);  // origin · seq
[[nodiscard]] inline bool newer(std::uint32_t a, std::uint32_t b) { return static_cast<std::int32_t>(a - b) > 0; }  // seq 가 한 바퀴 돌아도
[[nodiscard]] double read_sent(const Frame& frame);
[[nodiscard]] std::uint32_t read_node(const Frame& frame);  // 낸 노드의 번호 (보낸 App 이 붙인 것 — __nodes). 0 = 노드 없이 냈다
constexpr std::uint32_t kMaxKnownNodes = 16384;             // 번호는 상대가 주는 것이라 묶는다

[[nodiscard]] bool is_topic(const Frame& frame);
[[nodiscard]] bool is_rpc(const Frame& frame);
// 서비스 · 액션이 불린 것을 알리는 프레임인가
[[nodiscard]] bool tells_calls(const Frame& frame);
// 보내기 큐에 같은 토픽을 몇 개까지 둘지 = 발행자 depth (KEEP_LAST). 0이면 제한 없음.
[[nodiscard]] std::size_t queue_keep(const Frame& frame);

// 받는 App 을 적은 토픽 프레임: topic = "토픽\0" + App 마다 id (8 바이트) + App 마다 도장 (kSealSize). 가운데 App 은 적힌 App 쪽으로만 넘긴다 (받을 수 없는 App 에게 새지 않게).
//   본문 밖에 두므로 압축과 상관없다. 도장의 번호가 0 이면 도장 없이 받는 App 만 적은 것이다
//   노드까지 골랐으면 토픽 뒤에 고른 글이 붙는다: "토픽\1글" (detail::wire_text). 도장이 덮고 큐의 열쇠에도 들며, 가운데 App 은 그대로 넘기고 받는 App 이 자기 노드의 구독에만 준다
using Address = std::vector<std::pair<std::uint64_t, Seal>>;
[[nodiscard]] std::string addressed_topic(const std::string& topic, const Address& to);
[[nodiscard]] std::optional<std::pair<std::string, Address>> read_address(const std::string& text);
// 토픽의 맨이름: 고른 노드 · 받는 App 을 뗀 것
[[nodiscard]] std::string bare_topic(const std::string& topic);
// 보내기 큐에서 같은 토픽인가를 볼 때의 이름: 받는 App 까지 (App 마다 다른 명령이 서로 밀어내지 않게), 매번 다른 도장은 빼고
[[nodiscard]] std::string queue_topic(const std::string& topic);

}  // namespace srf_engine::net
