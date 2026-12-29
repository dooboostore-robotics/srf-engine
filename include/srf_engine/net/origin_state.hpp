#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"

namespace srf_engine::net::detail {

// 다시 발행하는 동안의 처음 낸 노드 (receiving_origin 과 짝) · 콜백이 도는 동안의 것 (handling_origin 과 짝). nullptr = 모른다
const NodeName*& receiving_node();
const NodeName*& handling_node();

// 다시 발행하는 동안: 보낸 쪽이 고른 노드 (receiving_origin 과 짝)
AppFilter& receiving_to();

// 피어에서 받은 토픽을 로컬로 다시 발행하는 동안의 처음 발행자 (thread_local). 구독 큐가 메시지와 같이 담는다.
std::uint64_t& receiving_origin();

// 콜백 · 핸들러가 도는 동안 message_origin() 이 돌려줄 값 (thread_local)
std::uint64_t& handling_origin();

// 지금 서비스를 부르는 노드 (thread_local). Node::call_service 가 걸고, 부르는 쪽이 꺼내 가며 비운다 — 그 핸들러 안에서 다시 부르는 것까지 이 노드의 것이 되지 않게
const NodeName*& calling_node();

// id 의 이름을 적는다. confirmed: 키로 확인한 이름 — 소문 (hello · __apps) 은 이것을 못 바꾼다 (그 App 이 사라진 뒤에도: 큐에 남은 메시지의 이름이 바뀌지 않게). 이름이 바뀌었으면 true
bool remember_app(std::uint64_t id, std::string name, bool confirmed = false);

// publish(..., to) 가 발행하는 동안만 거는 대상 (thread_local). PeerNetwork 의 발행 훅이 읽어 맞는 peer 에게만 보낸다.
// 원격 서비스 · 액션 호출도 대상을 따로 안 주면 이 값의 App 부분을 쓴다 (웹 viz 가 "보는 로봇" 에게만 부를 때)
AppFilter& publish_target();

// 이 스레드의 원격 서비스 · 액션 호출이 답 기다리기를 그만둘지 (thread_local, nullptr = 끝까지 기다린다). true 가 되면 기다리던 호출은 0.05 초 안에,
//   그 뒤의 호출은 보내지 않고 std::runtime_error 로 끝난다. 이미 보낸 요청은 서버가 그대로 한다 — 화면을 닫을 때 (srf_viz::qt::run_in_background)
const std::atomic<bool>*& call_stop();
std::vector<std::pair<std::uint64_t, std::string>> known_apps();

}  // namespace srf_engine::net::detail
