#pragma once

#include <string>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/topic/topic_endpoint.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine {
class Context;
}

namespace srf_engine::net {

// 어느 App 의 발행자 · 구독 하나
struct AppEndpoint : TopicEndpoint {
  std::string app;     // App 이름
  std::string app_id;  // 16 진수 16 자리 (이름은 겹칠 수 있다)
};

// 토픽 하나의 발행자 · 구독 전부 (ros2 topic info -v 와 같은 내용)
struct TopicDetail {
  std::string topic;
  std::string type;  // 아는 App 이 없으면 ""
  std::vector<AppEndpoint> publishers, subscriptions;  // App 이름 · 노드 이름 순
  std::vector<std::string> unknown;                    // 물었지만 답하지 않은 App "이름#id" — 그 App 의 것은 모른다
};

// 이 App 과 닿는 App 모두에게 그때 묻는다 (각 App 의 서비스 srf/apps/<id> — 늘 흘려보내지 않는다). 답을 기다리느라 막힌다: 화면 스레드에서 부르지 않는다
[[nodiscard]] TopicDetail topic_detail(Context& context, const std::string& topic);

// srf/apps/<id> 답의 "endpoints" 배열 (PeerNetwork 가 싣고 topic_detail 이 읽는다)
[[nodiscard]] Json endpoints_json(const std::vector<TopicEndpoint>& endpoints);

}  // namespace srf_engine::net
