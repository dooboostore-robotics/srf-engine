#pragma once

#include <any>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/action/action_types.hpp"
#include "srf_engine/action/server_goal_handle.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/origin_scope.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/service/callback_group.hpp"
#include "srf_engine/service/service_introspection.hpp"
#include "srf_engine/service/service_server.hpp"

namespace srf_engine {

// ActionServer: goal을 큐에 넣고 전용 워커 스레드가 하나씩 실행한다 (ROS action server처럼).
//   workers > 1 이면 그만큼의 goal 을 동시에 실행한다 (서로 무관한 goal 을 병렬로 처리할 때). 기본 1.
// 이 App 안에서는 서비스 + 이벤트 토픽으로, 다른 App 과는 PeerNetwork RPC 가 같은 API 를 잇는다.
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
    if (node_ != nullptr && !context_.topics().node_active(node_->node)) {  // nav2 의 SimpleActionServer 와 같다
      system_log(LogLevel::Warn, node_->node.c_str(), "a goal of '%s' is refused: the node is not active", name_.c_str());
      return SendGoalResponse{false};
    }
    Goal goal;
    try {
      goal = std::any_cast<Goal>(request.goal);
    } catch (const std::bad_any_cast&) {
      return SendGoalResponse{false};
    }
    if (goal_callback_ && !goal_callback_(goal)) {
      return SendGoalResponse{false};
    }
    std::lock_guard<std::mutex> lock(mutex_);  // 번호와 줄의 차례가 같게
    if (stopping_.load()) return SendGoalResponse{false};
    auto handle = std::make_shared<Handle>(
        request.goal_id, goal, [this](const std::string& id, const Feedback& feedback) {
          ActionEvent event;
          event.goal_id = id;
          event.has_feedback = true;
          event.feedback = feedback;
          publish(event);
        },
        net::detail::handling_origin(), net::detail::handling_node(), ++received_);
    handles_[request.goal_id] = handle;
    queue_.push_back(Pending{request.goal_id, goal});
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
        if (queue_.empty()) return;  // 멈출 때도 기다리던 목표는 취소로 끝낸다: 보낸 쪽이 답을 기다린다
        pending = std::move(queue_.front());
        queue_.pop_front();
        auto it = handles_.find(pending.goal_id);
        if (it == handles_.end()) {
          continue;
        }
        handle = it->second;
      }
      if (node_ != nullptr && !context_.topics().node_active(node_->node)) handle->request_cancel();  // 그 사이 노드가 꺼졌다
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
  std::uint64_t received_ = 0;
  std::unordered_map<std::string, std::shared_ptr<Handle>> handles_;
  std::atomic<bool> stopping_{false};
};

}  // namespace srf_engine
