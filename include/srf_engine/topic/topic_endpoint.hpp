#pragma once

#include <cstdint>
#include <string>

#include "srf_engine/qos.hpp"
#include "srf_engine/topic/subscription_stats.hpp"

namespace srf_engine {

// 이 App 의 토픽 끝 하나 = 발행자 하나 · 구독 하나 (rclcpp::TopicEndpointInfo)
struct TopicEndpoint {
  std::string topic;
  std::string type;
  std::string node;        // 노드를 거치지 않고 context().topics() 로 바로 내거나 받으면 "" (어느 노드인지 모른다)
  std::string node_class;  // 그 노드의 C++ 클래스, 이름공간까지 (모르면 "")
  bool publisher = false;  // 아니면 구독
  QoS qos;                 // 발행자는 마지막으로 낸 것의 QoS
  SubscriptionStats stats{};  // 구독만
  std::string parameter;      // 발행자: 이 토픽을 켜고 끄는 노드의 파라미터 (Node::switch_topic). 비면 스위치가 없다
  bool on = true;             // 발행자: 지금 켜져 있나
  std::uint64_t node_id = 0;  // Node::id() (0 = 모른다). 맨 끝에: 앞의 칸을 차례로 채우는 앱이 있다
};

}  // namespace srf_engine
