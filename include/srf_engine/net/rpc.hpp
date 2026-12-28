#pragma once

#include "srf_engine/net/net_protocol.hpp"  // 프레임 타입 번호

// srf RPC: PeerNetwork 위에서 서비스/액션을 타입 소거로 주고받는 코덱.
//
// - 서비스 요청/응답은 msgs 타입 이름과 바이트 payload로 오간다.
// - 액션은 기존 로컬 API(ActionServer/ActionClient)를 그대로 쓰고,
//   send_goal/cancel_goal 서비스 + /_action/event 토픽만 여기서 인코딩한다.
// - 등록되지 않은 타입은 원격 전송하지 않는다 (로컬에서는 그대로 동작).

#include <any>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <typeindex>
#include <vector>

#include "srf_engine/action_types.hpp"
#include "srf_engine/net/rpc_codec.hpp"

namespace srf_engine::net {


constexpr std::uint8_t kRpcRequest = 0;
constexpr std::uint8_t kRpcOk = 1;
constexpr std::uint8_t kRpcError = 2;
constexpr std::uint8_t kRpcProgress = 3;  // 답이 아니다: 이 부름의 큰 요청이나 답이 아직 오가는 중이니 더 기다린다

struct RpcEnvelope {
  std::uint32_t request_id = 0;
  std::uint8_t status = kRpcRequest;
  std::string request_type;
  std::string response_type;
  bool packed = false;  // payload 가 zstd 로 눌렸다 (토픽과 같은 설정). 도장은 푼 본문의 것이고, 가운데 App 은 풀지 않고 넘긴다
  std::vector<std::uint8_t> payload;
  std::string error;
  std::uint8_t hops = 0;     // 중계한 수 (고리에서 도는 요청을 끊는다)
  std::uint64_t target = 0;  // 요청: 이 App (id) 의 서비스만 (0 = 닿는 아무 주인)
  std::uint64_t caller = 0;  // 요청: 처음 부른 App (중계를 거쳐도 그대로 — relay · message_origin)
  std::string caller_node{};  // 요청: 부른 노드 ("" = 노드 없이) — message_origin().node
  std::uint64_t caller_node_id = 0;
  std::string to{};  // 요청: 노드까지 고른 글 (detail::wire_text). 주인이 자기 노드와 견준다 ("" = App 만 골랐다)
  std::vector<std::uint8_t> seal{};  // 끝에서 끝까지의 도장 (session.hpp, 28 바이트. 비면 없음) — 가운데 App 은 그대로 넘긴다
};

[[nodiscard]] std::vector<std::uint8_t> encode_rpc_envelope(const RpcEnvelope& envelope);
[[nodiscard]] std::optional<RpcEnvelope> decode_rpc_envelope(
    const std::vector<std::uint8_t>& payload);

// ---- 타입 코덱 레지스트리 (도메인 코덱은 각 도메인 파일에서 등록) ----
[[nodiscard]] std::optional<std::string> rpc_type_name(std::type_index type);
[[nodiscard]] std::vector<std::uint8_t> encode_rpc_value(std::type_index type, const void* value);
// 서비스 응답 타입이 코덱에 등록됐는지.
[[nodiscard]] bool rpc_type_registered(std::type_index type);
[[nodiscard]] std::any decode_rpc_value(const std::string& type_name, const std::uint8_t* data,
                                        std::size_t size);

// send_goal/cancel_goal처럼 액션 이름에 따라 payload가 달라지는 서비스.
[[nodiscard]] std::vector<std::uint8_t> encode_rpc_request(const std::string& service,
                                                          std::type_index type,
                                                          const void* request);
[[nodiscard]] std::any decode_rpc_request(const std::string& service,
                                          const std::string& type_name, const std::uint8_t* data,
                                          std::size_t size);
[[nodiscard]] std::vector<std::uint8_t> encode_rpc_response(const std::string& service,
                                                           std::type_index type,
                                                           const void* response);
[[nodiscard]] std::any decode_rpc_response(const std::string& service,
                                           const std::string& type_name,
                                           const std::uint8_t* data, std::size_t size);

// ---- 액션 코덱 레지스트리 (도메인 액션은 각 도메인 파일에서 등록) ----
struct ActionCodec {
  std::string name;
  std::function<std::vector<std::uint8_t>(const std::any&)> encode_goal;
  std::function<std::any(const std::uint8_t*, std::size_t)> decode_goal;
  std::function<std::vector<std::uint8_t>(const std::any&)> encode_feedback;
  std::function<std::any(const std::uint8_t*, std::size_t)> decode_feedback;
  std::function<std::vector<std::uint8_t>(const std::any&)> encode_result;
  std::function<std::any(const std::uint8_t*, std::size_t)> decode_result;
};

void register_action_codec(ActionCodec codec);
[[nodiscard]] const ActionCodec* find_action_codec(const std::string& action_name);
[[nodiscard]] std::string action_name_from_service(const std::string& service);
[[nodiscard]] std::string action_name_from_event_topic(const std::string& topic);

[[nodiscard]] std::vector<std::uint8_t> encode_action_event(const std::string& topic,
                                                            const ActionEvent& event);
[[nodiscard]] std::optional<ActionEvent> decode_action_event(const std::string& topic,
                                                             const std::uint8_t* data,
                                                             std::size_t size);

}  // namespace srf_engine::net
