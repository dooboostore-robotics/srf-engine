#pragma once

// App 사이 토픽 본문의 압축 (무손실): 앞손질 + zstd. 형식은 docs/peer-network.md 6.2b
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "srf_engine/net/net_protocol.hpp"

namespace srf_engine::net {

constexpr std::size_t kQosHeaderSize = 43;  // 피어 토픽 본문 앞의 머리 (frame_header.hpp). 압축해도 그대로 둔다: 보내기 큐 · 중계가 풀지 않고 읽는다

// kFramePeerTopic → kFramePeerTopicPacked. 본문이 min_size 보다 작거나, 이미 눌린 것 (JPEG) 이거나, 작아지지 않으면 받은 프레임 그대로
[[nodiscard]] std::shared_ptr<const Frame> pack_frame(const std::shared_ptr<const Frame>& frame, int level, std::size_t min_size);
// 반대로. max_size: 푼 본문의 상한 (머리에 적힌 크기를 믿고 잡기 전에 본다). 남이 보낸 바이트다: 크기 · 앞손질 값 · zstd 체크섬이 하나라도 맞지 않으면 nullopt (깨진 본문을 구독자에게 주지 않는다)
[[nodiscard]] std::optional<Frame> unpack_frame(const Frame& frame, std::size_t max_size = kMaxMessage);
// 서비스의 요청 · 답 본문: 같은 zstd, 앞손질 없이 (RPC 봉투의 packed 칸). 그 자리에서 바꾸고 true — 작거나 작아지지 않으면 / 깨졌거나 max_size 를 넘으면 그대로 두고 false
[[nodiscard]] bool pack_body(std::vector<std::uint8_t>& body, int level, std::size_t min_size);
[[nodiscard]] bool unpack_body(std::vector<std::uint8_t>& body, std::size_t max_size);

}  // namespace srf_engine::net
