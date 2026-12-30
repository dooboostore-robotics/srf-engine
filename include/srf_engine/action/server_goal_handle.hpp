#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>

#include "srf_engine/net/node_name.hpp"

namespace srf_engine {

template <class Goal, class Feedback>
class ServerGoalHandle {
 public:
  using FeedbackPublisher = std::function<void(const std::string&, const Feedback&)>;

  ServerGoalHandle(std::string goal_id, Goal goal, FeedbackPublisher publish, std::uint64_t origin = 0, const net::detail::NodeName* node = nullptr, std::uint64_t order = 0)
      : goal_id_(std::move(goal_id)), goal_(std::move(goal)), publish_(std::move(publish)), origin_(origin), node_(node), order_(order) {}

  [[nodiscard]] const std::string& goal_id() const { return goal_id_; }
  [[nodiscard]] const Goal& goal() const { return goal_; }
  // 이 goal 을 처음 보낸 App 의 id (중계를 거쳐도 처음 보낸 App). 0 = 이 App 안에서 보냈다. 실행 (execute) 중에는 net::message_origin() 이 이름과 노드까지 준다
  //   message_origin 과 같은 규칙이라, 다른 App 의 메시지를 받은 콜백 안에서 이 App 이 보낸 goal 도 그 App 이 된다
  [[nodiscard]] std::uint64_t origin() const { return origin_; }
  [[nodiscard]] const net::detail::NodeName* node() const { return node_; }  // 보낸 노드 (nullptr = 모른다)
  [[nodiscard]] std::uint64_t order() const { return order_; }  // 이 서버가 몇 번째로 받은 goal 인가 (1 부터). workers 가 여럿이면 execute 가 이 차례로 시작한다는 보장이 없다
  [[nodiscard]] bool is_cancel_requested() const { return cancel_.load(std::memory_order_acquire); }
  void request_cancel() { cancel_.store(true, std::memory_order_release); }
  // execute 가 돌려줄 결과를 담아 실패로 끝낸다: 보낸 쪽은 Aborted 와 결과 (error_code · 까닭) 를 함께 받는다 (rclcpp_action 의 abort(result)). 취소를 부탁받은 뒤여도 Aborted 다
  void abort() { aborted_.store(true, std::memory_order_release); }
  [[nodiscard]] bool is_aborted() const { return aborted_.load(std::memory_order_acquire); }
  void publish_feedback(const Feedback& feedback) {
    if (publish_) {
      publish_(goal_id_, feedback);
    }
  }

 private:
  std::string goal_id_;
  Goal goal_;
  FeedbackPublisher publish_;
  std::uint64_t origin_ = 0;
  const net::detail::NodeName* node_ = nullptr;
  std::uint64_t order_ = 0;
  std::atomic<bool> cancel_{false};
  std::atomic<bool> aborted_{false};
};

}  // namespace srf_engine
