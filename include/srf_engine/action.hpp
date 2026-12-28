#pragma once

// srf 액션: ROS 2 action처럼 Goal / Feedback / Result를 가진 장기 실행 작업.
// 로컬에서는 서비스+이벤트 토픽으로, 원격에서는 PeerNetwork RPC가 같은 API를 포워딩한다.
//
// ActionServer: goal을 큐에 넣고 전용 워커 스레드가 하나씩 실행한다 (ROS action server처럼).
//   workers > 1 이면 그만큼의 goal 을 동시에 실행한다 (서로 무관한 goal 을 병렬로 처리할 때). 기본 1.
// ActionClient: goal을 보내고 결과를 future로 기다린다. 피드백은 콜백으로 받는다.

#include <algorithm>
#include <any>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/action_types.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/util/hash.hpp"

namespace srf_engine {

struct ActionResult {
  GoalStatus status = GoalStatus::Accepted;
  std::any result;
};

// 프로세스마다 무작위 접두어 + 순번: 여러 프로세스(viz·CLI·다른 로봇)가 같은 서버에 goal 을 보내도 id 가 겹치지 않는다.
inline std::string make_goal_id() {
  static const std::string prefix = "goal_" + hash::random_hex(3) + "_";
  static std::atomic<std::uint64_t> counter{1};
  return prefix + std::to_string(counter.fetch_add(1));
}

template <class Goal, class Feedback>
class ServerGoalHandle {
 public:
  using FeedbackPublisher = std::function<void(const std::string&, const Feedback&)>;

  ServerGoalHandle(std::string goal_id, Goal goal, FeedbackPublisher publish, std::uint64_t origin = 0, const net::detail::NodeName* node = nullptr)
      : goal_id_(std::move(goal_id)), goal_(std::move(goal)), publish_(std::move(publish)), origin_(origin), node_(node) {}

  [[nodiscard]] const std::string& goal_id() const { return goal_id_; }
  [[nodiscard]] const Goal& goal() const { return goal_; }
  // 이 goal 을 처음 보낸 App 의 id (중계를 거쳐도 처음 보낸 App). 0 = 이 App 안에서 보냈다. 실행 (execute) 중에는 net::message_origin() 이 이름과 노드까지 준다
  //   message_origin 과 같은 규칙이라, 다른 App 의 메시지를 받은 콜백 안에서 이 App 이 보낸 goal 도 그 App 이 된다
  [[nodiscard]] std::uint64_t origin() const { return origin_; }
  [[nodiscard]] const net::detail::NodeName* node() const { return node_; }  // 보낸 노드 (nullptr = 모른다)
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
  std::atomic<bool> cancel_{false};
  std::atomic<bool> aborted_{false};
};

template <class Goal, class Feedback, class Result>
class ActionServer {
 public:
  using Execute = std::function<Result(ServerGoalHandle<Goal, Feedback>&)>;
  using GoalCallback = std::function<bool(const Goal&)>;

  // introspection: Metadata 면 녹화와 <액션>/send_goal/_service_event 에 goal · 피드백 · 결과를 담지 않는다 (누가 언제 보냈고 어떻게 끝났는지만)
  ActionServer(Context& context, std::string name, Execute execute, GoalCallback goal_callback = {},
               std::size_t workers = 1, ServiceIntrospection introspection = ServiceIntrospection::Contents)
      : ActionServer(context, nullptr, std::move(name), std::move(execute), std::move(goal_callback), workers, introspection) {}

  // 노드 안에서 만들 때: 그 노드의 diagnostics 에 action_server 로 나오고, 이름 바꾸기 (remappings) 가 액션 이름에 걸린다.
  ActionServer(Node& node, std::string name, Execute execute, GoalCallback goal_callback = {}, std::size_t workers = 1,
               ServiceIntrospection introspection = ServiceIntrospection::Contents)
      : ActionServer(node.context(), net::detail::node_name(node.name(), {}, node.id()), node.resolve_name(name), std::move(execute), std::move(goal_callback), workers, introspection) {
    node.record_interface("action_server", name_, msgs::message_type_name<Goal>());
  }

  ~ActionServer() { shutdown(); }

  ActionServer(const ActionServer&) = delete;
  ActionServer& operator=(const ActionServer&) = delete;

  [[nodiscard]] const std::string& name() const { return name_; }

  // 받았지만 아직 실행을 시작하지 않은 goal 수 (실행 중인 goal 이 "뒤에 새 goal 이 와 있나" 를 볼 때)
  [[nodiscard]] std::size_t pending() {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  void shutdown() {
    if (stopping_.exchange(true)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto& [id, handle] : handles_) {
        (void)id;
        handle->request_cancel();
      }
      queue_.clear();
    }
    cv_.notify_all();
    for (auto& worker : workers_) {
      if (worker.joinable() && worker.get_id() != std::this_thread::get_id()) {
        worker.join();
      }
    }
    send_service_.destroy();
    cancel_service_.destroy();
  }

 private:
  // node: 이 서버를 만든 노드 (이벤트를 낸 노드로 보이고, to 로 고를 때 견준다. nullptr = 노드 없이)
  ActionServer(Context& context, const net::detail::NodeName* node, std::string name, Execute execute, GoalCallback goal_callback, std::size_t workers, ServiceIntrospection introspection)
      : context_(context),
        node_(node),
        name_(std::move(name)),
        execute_(std::move(execute)),
        goal_callback_(std::move(goal_callback)),
        withheld_(introspection == ServiceIntrospection::Metadata) {
    send_service_ = context_.services().template create_service<SendGoalRequest, SendGoalResponse>(
        name_ + "/send_goal", [this](const SendGoalRequest& request) { return on_send_goal(request); }, introspection, CallbackGroup::MutuallyExclusive, node_);
    cancel_service_ = context_.services().template create_service<CancelGoalRequest, CancelGoalResponse>(
        name_ + "/cancel_goal", [this](const CancelGoalRequest& request) { return on_cancel_goal(request); }, ServiceIntrospection::Contents, CallbackGroup::MutuallyExclusive, node_);
    for (std::size_t i = 0; i < (workers == 0 ? 1 : workers); ++i) {
      workers_.emplace_back([this] { run(); });
    }
  }

  struct Pending {
    std::string goal_id;
    Goal goal;
  };
  using Handle = ServerGoalHandle<Goal, Feedback>;

  SendGoalResponse on_send_goal(const SendGoalRequest& request) {
    Goal goal;
    try {
      goal = std::any_cast<Goal>(request.goal);
    } catch (const std::bad_any_cast&) {
      return SendGoalResponse{false};
    }
    if (goal_callback_ && !goal_callback_(goal)) {
      return SendGoalResponse{false};
    }
    auto handle = std::make_shared<Handle>(
        request.goal_id, goal, [this](const std::string& id, const Feedback& feedback) {
          ActionEvent event;
          event.goal_id = id;
          event.has_feedback = true;
          event.feedback = feedback;
          publish(event);
        },
        net::detail::handling_origin(), net::detail::handling_node());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      handles_[request.goal_id] = handle;
      queue_.push_back(Pending{request.goal_id, goal});
    }
    cv_.notify_one();
    return SendGoalResponse{true, context_.id()};
  }

  CancelGoalResponse on_cancel_goal(const CancelGoalRequest& request) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.goal_id.empty()) {  // 모두 (기다리는 것까지)
      for (const auto& [id, handle] : handles_) handle->request_cancel();
      return CancelGoalResponse{!handles_.empty()};
    }
    const auto it = handles_.find(request.goal_id);
    if (it == handles_.end()) return CancelGoalResponse{false};
    it->second->request_cancel();
    return CancelGoalResponse{true};
  }

  void run() {
    for (;;) {
      Pending pending;
      std::shared_ptr<Handle> handle;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return stopping_.load() || !queue_.empty(); });
        if (stopping_.load()) {
          return;
        }
        pending = std::move(queue_.front());
        queue_.pop_front();
        auto it = handles_.find(pending.goal_id);
        if (it == handles_.end()) {
          continue;
        }
        handle = it->second;
      }
      if (!handle->is_cancel_requested()) {
        try {
          const net::detail::OriginScope scope(handle->origin(), handle->node());  // 실행 스레드에서도 net::message_origin() = goal 을 보낸 App · 노드
          Result result = execute_(*handle);
          {
            std::lock_guard<std::mutex> lock(mutex_);
            handles_.erase(pending.goal_id);
          }
          ActionEvent event;
          event.goal_id = pending.goal_id;
          event.has_result = true;
          event.result = std::any(std::move(result));
          event.status = handle->is_aborted() ? GoalStatus::Aborted : handle->is_cancel_requested() ? GoalStatus::Canceled : GoalStatus::Succeeded;
          publish(event);
          continue;
        } catch (const std::exception& error) {
          std::fprintf(stderr, "[srf/action] %s goal %s aborted: %s\n", name_.c_str(),
                       pending.goal_id.c_str(), error.what());
        } catch (...) {
          std::fprintf(stderr, "[srf/action] %s goal %s aborted\n", name_.c_str(), pending.goal_id.c_str());
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        handles_.erase(pending.goal_id);
      }
      ActionEvent event;
      event.goal_id = pending.goal_id;
      event.has_result = true;
      event.status = handle->is_cancel_requested() ? GoalStatus::Canceled : GoalStatus::Aborted;
      publish(event);
    }
  }

  void publish(ActionEvent event) {
    event.withheld = withheld_;
    // 상태/결과가 이 토픽 하나로 온다. ROS는 결과를 서비스로 받아 잃지 않으므로 여기도 KEEP_ALL.
    context_.topics().publish(name_ + "/_action/event", std::move(event), QOS_KEEP_ALL, node_ ? std::string_view(node_->node) : std::string_view());
  }

  Context& context_;
  const net::detail::NodeName* node_;
  std::string name_;
  Execute execute_;
  GoalCallback goal_callback_;
  const bool withheld_;
  ServiceServer send_service_;
  ServiceServer cancel_service_;
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Pending> queue_;
  std::unordered_map<std::string, std::shared_ptr<Handle>> handles_;
  std::atomic<bool> stopping_{false};
};

template <class Goal, class Feedback, class Result>
class ClientGoalHandle;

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
