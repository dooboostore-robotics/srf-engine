#pragma once

#include <algorithm>
#include <any>
#include <atomic>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/action/action_result.hpp"
#include "srf_engine/action/action_types.hpp"
#include "srf_engine/action/client_goal_handle.hpp"
#include "srf_engine/action/goal_id.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/executor/strand.hpp"
#include "srf_engine/log/log.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/service/service_not_found_error.hpp"
#include "srf_engine/topic/delivery.hpp"
#include "srf_engine/topic/subscription.hpp"
#include "srf_engine/topic/topic_state.hpp"

namespace srf_engine {

// ActionClient: goal을 보내고 결과를 future로 기다린다. 피드백은 콜백으로 받는다.
template <class Goal, class Feedback, class Result>
class ActionClient {
 public:
  using FeedbackCallback = std::function<void(const Feedback&)>;

  ActionClient(Context& context, std::string name) : context_(context), name_(std::move(name)) {
    event_subscription_ = context_.topics().template subscribe<ActionEvent>(
        name_ + "/_action/event", [this](const ActionEvent& event) { on_event(event); }, QOS_KEEP_ALL, events_);
    gone_ = context_.topics().on_origin_gone([open = open_](std::uint64_t app) {  // goal 을 받은 App 과 끊겼거나 이 App 이 닫힌다 (0): 결과가 오지 않으니 기다림을 끝낸다
      std::vector<std::shared_ptr<Handle>> lost;
      {
        std::lock_guard<std::mutex> lock(open->mutex);
        open->closing = open->closing || app == 0;
        for (auto it = open->goals.begin(); it != open->goals.end();) {
          if (it->second.server == 0) it->second.gone.push_back(app);  // 아직 받겠다는 답을 기다린다 — send_goal 이 견준다
          if (app == 0 || it->second.server == app) lost.push_back(it->second.handle), it = open->goals.erase(it);
          else ++it;
        }
      }
      for (const auto& handle : lost) handle->finish(ActionResult{GoalStatus::Unknown, std::any{}});
    });
  }

  // 노드 안에서 만들 때: 그 노드의 diagnostics 에 action_client 로 나오고, 이름 바꾸기 (remappings) 가 액션 이름에 걸린다.
  ActionClient(Node& node, std::string name) : ActionClient(node.context(), node.resolve_name(name)) {
    node.record_interface("action_client", name_, msgs::message_type_name<Goal>());
    event_subscription_.base()->from_every_app = true;  // 노드가 받을 App 을 바꿔도 (receive_from) 보낸 goal 의 결과는 온다. set_node 보다 먼저
    event_subscription_.base()->set_node(node.context().topics().node_cell(node.name()));
  }

  ~ActionClient() { shutdown(); }

  ActionClient(const ActionClient&) = delete;
  ActionClient& operator=(const ActionClient&) = delete;

  [[nodiscard]] const std::string& name() const { return name_; }

  // to: 고른 App 의 서버로만, 노드까지 적었으면 그 서버가 그 노드의 것이 아닐 때 std::runtime_error (로봇 여럿이 같은 액션을 낼 때 — 둘 이상 맞으면 std::invalid_argument). 비면 아무 서버나. 이 goal 의 취소는 goal 을 받은 App 에게 간다
  std::shared_ptr<ClientGoalHandle<Goal, Feedback, Result>> send_goal(const Goal& goal,
                                                                      FeedbackCallback feedback = {},
                                                                      const net::AppFilter& to = {}) {
    auto handle = std::make_shared<ClientGoalHandle<Goal, Feedback, Result>>(make_goal_id(), *this,
                                                                            std::move(feedback), to);
    bool closing = false;
    {
      std::lock_guard<std::mutex> lock(open_->mutex);
      closing = open_->closing;
      if (!closing) open_->goals[handle->goal_id()].handle = handle;
    }
    if (closing) throw ServiceNotFoundError("no server for action '" + name_ + "': this App is closing");  // 결과가 올 길이 없다
    try {
      say_who_calls();
      const SendGoalResponse response =
          context_.services().template call<SendGoalRequest, SendGoalResponse>(
              name_ + "/send_goal", SendGoalRequest{handle->goal_id(), std::any(goal)}, to);
      if (!response.accepted) {
        forget(handle->goal_id());
        handle->finish(ActionResult{GoalStatus::Rejected, std::any{}});
        return handle;
      }
      handle->taken_by(response.server);
      bool lost = false;
      {
        std::lock_guard<std::mutex> lock(open_->mutex);
        if (const auto it = open_->goals.find(handle->goal_id()); it != open_->goals.end()) {  // 없으면 벌써 끝났다
          it->second.server = response.server;
          lost = std::find(it->second.gone.begin(), it->second.gone.end(), response.server) != it->second.gone.end();
          if (lost) open_->goals.erase(it);
        }
      }
      if (lost) handle->finish(ActionResult{GoalStatus::Unknown, std::any{}});
    } catch (...) {
      forget(handle->goal_id());
      throw;
    }
    return handle;
  }

  bool cancel(const std::string& goal_id, const net::AppFilter& to = {}) {
    try {
      say_who_calls();
      const CancelGoalResponse response = context_.services().template call<CancelGoalRequest, CancelGoalResponse>(
          name_ + "/cancel_goal", CancelGoalRequest{goal_id}, to);
      return response.canceled;
    } catch (const ServiceNotFoundError&) {
      return false;
    }
  }

  // 그 서버의 goal 을 모두 취소한다 — 다른 App 이 보낸 것까지 (rclcpp async_cancel_all_goals). 취소한 것이 있으면 true
  //   멈추는 쪽은 막지 않는다: 맞는 App 이 여럿이면 모두에게 한꺼번에 보내고 다 기다린다. 못 받은 App 은 로그에. to 가 비면 (이 스레드에 걸린 대상도 없으면) 가장 가까운 서버 하나
  bool cancel_all_goals(const net::AppFilter& to = {}) {
    const net::AppFilter chosen = to.any() ? net::detail::publish_target().apps() : to;  // 물려받은 대상은 App 만 본다: "이 노드에게 보낸다" 가 다른 노드의 액션을 막지 않게
    const auto apps = chosen.any() ? std::set<std::uint64_t>{} : context_.services().owners(name_ + "/cancel_goal", chosen);
    if (apps.size() < 2) return cancel({}, chosen);
    std::vector<std::future<bool>> answers;
    for (const auto app : apps) {
      answers.push_back(std::async(std::launch::async, [this, app, &chosen, stop = net::detail::call_stop()] {
        net::detail::call_stop() = stop;
        try {
          return cancel({}, chosen.at(app));
        } catch (const std::exception& error) {
          system_log(LogLevel::Warn, "srf.action", "'%s': '%s' did not take the cancel: %s", name_.c_str(), net::app_tag(net::app_name(app), app).c_str(), error.what());
          return false;
        }
      }));
    }
    bool canceled = false;
    for (auto& answer : answers) canceled = answer.get() || canceled;
    return canceled;
  }

  void shutdown() {
    if (stopping_.exchange(true)) {
      return;
    }
    event_subscription_.cancel();
    while (!events_->wait_running(2.0)) system_log(LogLevel::Warn, "srf.action", "'%s': waiting for a running callback before it closes", name_.c_str());  // 콜백이 이 client 와 부른 쪽의 것을 만진다
    gone_.reset();
    std::deque<std::shared_ptr<ClientGoalHandle<Goal, Feedback, Result>>> pending;
    {
      std::lock_guard<std::mutex> lock(open_->mutex);
      for (auto& [id, goal] : open_->goals) {
        (void)id;
        pending.push_back(goal.handle);
      }
      open_->goals.clear();
    }
    for (auto& handle : pending) {
      handle->finish(ActionResult{GoalStatus::Aborted, std::any{}});
    }
  }

 private:
  using Handle = ClientGoalHandle<Goal, Feedback, Result>;
  // 보내고 아직 안 끝난 goal. 끊김 알림이 이 client 보다 늦게 돌아도 되게 따로 든다
  struct Open {
    struct Item {
      std::shared_ptr<Handle> handle;
      std::uint64_t server = 0;         // 받은 App (0 = 아직 답이 없다)
      std::vector<std::uint64_t> gone;  // 답을 기다리는 사이 끊긴 App
    };
    std::mutex mutex;
    std::unordered_map<std::string, Item> goals;
    bool closing = false;  // 이 App 이 닫힌다
  };

  void forget(const std::string& goal_id) {
    std::lock_guard<std::mutex> lock(open_->mutex);
    open_->goals.erase(goal_id);
  }

  void say_who_calls() {  // 부르는 노드 (서비스 이벤트 · message_origin)
    if (const auto subscription = event_subscription_.base()) net::detail::calling_node() = detail::node_of(subscription->node());
  }

  void on_event(const ActionEvent& event) {
    std::shared_ptr<ClientGoalHandle<Goal, Feedback, Result>> handle;
    {
      std::lock_guard<std::mutex> lock(open_->mutex);
      auto it = open_->goals.find(event.goal_id);
      if (it == open_->goals.end()) {
        return;
      }
      const std::uint64_t from = net::message_origin().id;
      if (from != 0 && it->second.server != 0 && from != it->second.server) return;  // goal 을 받은 App 이 아니다
      handle = it->second.handle;
    }
    if (event.has_result) {
      ActionResult result;
      result.status = event.status;
      if (event.result.has_value()) {
        try {
          result.result = std::any_cast<Result>(event.result);
        } catch (const std::bad_any_cast&) {
          result.status = GoalStatus::Aborted;
        }
      }
      forget(event.goal_id);
      handle->finish(std::move(result));
    } else if (event.has_feedback && handle->feedback_callback()) {
      try {
        handle->feedback_callback()(std::any_cast<Feedback>(event.feedback));
      } catch (const std::bad_any_cast&) {
      }
    }
  }

  Context& context_;
  std::string name_;
  std::shared_ptr<Open> open_ = std::make_shared<Open>();
  std::shared_ptr<const detail::OriginGone> gone_;
  std::shared_ptr<Strand> events_ = std::make_shared<Strand>(context_.executor());
  Subscription<ActionEvent> event_subscription_;
  std::atomic<bool> stopping_{false};
};

}  // namespace srf_engine
