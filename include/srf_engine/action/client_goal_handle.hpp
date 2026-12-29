#pragma once

#include <any>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "srf_engine/action/action_result.hpp"
#include "srf_engine/action/action_types.hpp"
#include "srf_engine/net/app_filter.hpp"

namespace srf_engine {

template <class Goal, class Feedback, class Result>
class ActionClient;

template <class Goal, class Feedback, class Result>
class ClientGoalHandle : public std::enable_shared_from_this<ClientGoalHandle<Goal, Feedback, Result>> {
 public:
  using FeedbackCallback = std::function<void(const Feedback&)>;

  ClientGoalHandle(std::string goal_id, ActionClient<Goal, Feedback, Result>& client,
                   FeedbackCallback feedback, net::AppFilter to = {})
      : goal_id_(std::move(goal_id)), client_(client), feedback_(std::move(feedback)), to_(std::move(to)) {}

  [[nodiscard]] const std::string& goal_id() const { return goal_id_; }
  [[nodiscard]] GoalStatus status() const { return status_.load(); }
  [[nodiscard]] bool accepted() const { return status() != GoalStatus::Rejected; }
  [[nodiscard]] const FeedbackCallback& feedback_callback() const { return feedback_; }

  ActionResult result(std::optional<double> timeout = std::nullopt) {
    if (timeout) {
      return future_.wait_for(std::chrono::duration<double>(*timeout)) == std::future_status::ready
                 ? future_.get()
                 : ActionResult{GoalStatus::Accepted, std::any{}};
    }
    return future_.get();
  }

  bool cancel() { return client_.cancel(goal_id_, server_ != 0 ? net::app_id(server_) : to_); }
  void taken_by(std::uint64_t server) { server_ = server; }  // goal 을 받은 App

  void finish(ActionResult result) {
    status_.store(result.status);
    if (!promise_set_.exchange(true)) {
      promise_.set_value(std::move(result));
    }
  }

 private:
  std::string goal_id_;
  ActionClient<Goal, Feedback, Result>& client_;
  FeedbackCallback feedback_;
  net::AppFilter to_;
  std::atomic<std::uint64_t> server_{0};
  std::atomic<GoalStatus> status_{GoalStatus::Accepted};
  std::promise<ActionResult> promise_;
  std::shared_future<ActionResult> future_ = promise_.get_future();
  std::atomic<bool> promise_set_{false};
};

}  // namespace srf_engine
