#include "srf_engine/lifecycle/lifecycle_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "srf_engine/context.hpp"
#include "srf_engine/lifecycle/state_machine.hpp"
#include "srf_engine/msgs/lifecycle_msgs.hpp"
#include "srf_engine/net/message_origin.hpp"

namespace srf_engine {

using namespace msgs::lifecycle_msgs;
using lifecycle::StateMachine;

namespace {
constexpr auto kRetry = std::chrono::seconds(1);  // follow_device 가 못 바꿨을 때
}

LifecycleNode::LifecycleNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  context.topics().set_node_active(this->name(), false);
  switch_topic(this->name() + "/transition_event", {.always = true});
  declare_parameter<bool>("autostart_node", true);
  note_lifecycle(0, StateMachine::label_of(machine_.state()), {});
  create_services();
}

LifecycleNode::~LifecycleNode() {
  if (closing_.exchange(true)) return;
  if (machine_.state() == State::PRIMARY_STATE_ACTIVE || machine_.state() == State::PRIMARY_STATE_INACTIVE)  // on_* 는 이제 부를 수 없다
    system_log(LogLevel::Error, name().c_str(), "shutdown() is missing in the destructor: the node ends %s, on_deactivate and on_cleanup were not called", StateMachine::label_of(machine_.state()));
  context().topics().set_node_active(name(), false);
}

State LifecycleNode::get_current_state() const { return StateMachine::describe(machine_.state()); }

std::string LifecycleNode::state_reason() const {
  std::lock_guard<std::mutex> lock(reason_mutex_);
  return reason_;
}

void LifecycleNode::set_reason(std::string reason) {
  std::lock_guard<std::mutex> lock(reason_mutex_);
  reason_ = std::move(reason);
}

LifecycleNode::CallbackReturn LifecycleNode::on_configure(const State&) { return CallbackReturn::SUCCESS; }
LifecycleNode::CallbackReturn LifecycleNode::on_activate(const State&) { return CallbackReturn::SUCCESS; }
LifecycleNode::CallbackReturn LifecycleNode::on_deactivate(const State&) { return CallbackReturn::SUCCESS; }
LifecycleNode::CallbackReturn LifecycleNode::on_cleanup(const State&) { return CallbackReturn::SUCCESS; }
LifecycleNode::CallbackReturn LifecycleNode::on_error(const State&) { return CallbackReturn::FAILURE; }
LifecycleNode::CallbackReturn LifecycleNode::on_shutdown(const State& previous) {
  if (previous.id == State::PRIMARY_STATE_UNCONFIGURED) return CallbackReturn::SUCCESS;
  CallbackReturn stopped = CallbackReturn::SUCCESS;
  if (previous.id == State::PRIMARY_STATE_ACTIVE) stopped = call(State::TRANSITION_STATE_DEACTIVATING, previous);
  const CallbackReturn cleaned = on_cleanup(StateMachine::describe(State::PRIMARY_STATE_INACTIVE));  // 멈추지 못했어도 정리는 한다
  return std::max(stopped, cleaned);  // SUCCESS < FAILURE < ERROR
}

LifecycleNode::CallbackReturn LifecycleNode::call(std::uint8_t state, const State& previous) {
  try {
    switch (state) {
      case State::TRANSITION_STATE_CONFIGURING: return on_configure(previous);
      case State::TRANSITION_STATE_ACTIVATING: return on_activate(previous);
      case State::TRANSITION_STATE_DEACTIVATING: return on_deactivate(previous);
      case State::TRANSITION_STATE_CLEANINGUP: return on_cleanup(previous);
      case State::TRANSITION_STATE_SHUTTINGDOWN: return on_shutdown(previous);
      default: return on_error(previous);
    }
  } catch (const std::exception& error) {
    logger().error("exception while %s: %s", StateMachine::label_of(state), error.what());
    set_reason(error.what());
  } catch (...) {
    logger().error("unknown exception while %s", StateMachine::label_of(state));
  }
  return CallbackReturn::ERROR;
}

void LifecycleNode::take(const StateMachine::Step& step) {
  const std::uint8_t start = machine_.take(step);
  const std::string reason = state_reason();
  const bool failed = step.goal == State::TRANSITION_STATE_ERRORPROCESSING || start == State::TRANSITION_STATE_ERRORPROCESSING;
  note_lifecycle(failed ? 2 : step.goal == State::PRIMARY_STATE_INACTIVE && lost_ ? 1 : 0, StateMachine::label_of(step.goal), reason);
  if (announce_) publish(name() + "/transition_event", TransitionEvent{now(), {step.id, step.label}, StateMachine::describe(start), StateMachine::describe(step.goal), reason}, QOS_LATCHED);
}

bool LifecycleNode::run(std::uint8_t transition_id, const std::string& reason) {
  const State start = get_current_state();
  const auto* step = machine_.find(transition_id);
  if (step == nullptr) {
    logger().warn("transition %d is not possible in the state %s", static_cast<int>(transition_id), start.label.c_str());
    return false;
  }
  set_reason(reason);
  if (start.id == State::PRIMARY_STATE_ACTIVE) context().topics().set_node_leaving(name());  // on_deactivate 가 취소한 뒤에 새 goal 이 들어오지 않게
  take(*step);
  const CallbackReturn result = call(step->goal, start);
  const auto& done = machine_.after(static_cast<std::uint8_t>(result));
  // 상태를 알리기 전에 문부터: active 를 본 쪽이 낸 것이 막히지 않게, inactive 를 본 뒤에 속도가 나가지 않게
  context().topics().set_node_active(name(), done.goal == State::PRIMARY_STATE_ACTIVE);
  take(done);
  if (done.goal == State::TRANSITION_STATE_ERRORPROCESSING) take(machine_.after(static_cast<std::uint8_t>(call(done.goal, start))));
  const std::string why = state_reason();
  const char* now_in = StateMachine::label_of(machine_.state());
  if (result == CallbackReturn::SUCCESS) logger().info("%s: %s -> %s%s%s", step->label, start.label.c_str(), now_in, why.empty() ? "" : ": ", why.c_str());
  else logger().warn("%s did not succeed: %s -> %s%s%s", step->label, start.label.c_str(), now_in, why.empty() ? "" : ": ", why.c_str());
  return result == CallbackReturn::SUCCESS;
}

bool LifecycleNode::begin(std::unique_lock<std::timed_mutex>& lock) {
  if (!built_) {
    logger().warn("the state cannot be changed yet: the node is being created");
    return false;
  }
  if (transitioning_.load() == std::this_thread::get_id()) {
    logger().error("the state cannot be changed inside a transition callback (on_*)");
    return false;
  }
  while (!closing_ && !lock.try_lock_for(std::chrono::milliseconds(100))) {}  // shutdown() 이 콜백을 기다리는 동안 그 콜백이 여기서 갇히지 않게
  return !closing_ && lock.owns_lock();
}

namespace {
// 전이를 하는 동안 이 스레드의 이름을 적어 둔다
struct Mark {
  explicit Mark(std::atomic<std::thread::id>& cell) : cell(cell) { cell = std::this_thread::get_id(); }
  ~Mark() { cell = std::thread::id{}; }
  std::atomic<std::thread::id>& cell;
};
}  // namespace

bool LifecycleNode::change_state(const Transition& transition, const std::string& reason) {
  std::unique_lock<std::timed_mutex> lock(transition_, std::defer_lock);
  if (!begin(lock)) return false;
  const Mark mark(transitioning_);
  const std::uint8_t id = transition.id != 0 ? transition.id : machine_.id_of(transition.label);
  if (id == Transition::TRANSITION_ACTIVATE) wanted_active_ = true;
  else if (id == Transition::TRANSITION_DEACTIVATE || id == Transition::TRANSITION_CLEANUP || (id >= Transition::TRANSITION_UNCONFIGURED_SHUTDOWN && id <= Transition::TRANSITION_ACTIVE_SHUTDOWN)) wanted_active_ = false;
  lost_ = false, retry_at_ = {};
  return run(id, reason);
}

void LifecycleNode::follow_device(bool present, const std::string& reason) {
  const std::uint8_t state = machine_.state();
  const bool settled = state <= State::PRIMARY_STATE_FINALIZED;  // 전이하는 중이면 끝난 뒤에 본다
  if (closing_ || (settled && state != (present ? State::PRIMARY_STATE_INACTIVE : State::PRIMARY_STATE_ACTIVE))) return;  // 늘 불리므로 잠그기 전에
  if (!built_ || transitioning_.load() == std::this_thread::get_id()) return;
  std::unique_lock<std::timed_mutex> lock(transition_, std::defer_lock);
  if (!lock.try_lock_for(std::chrono::milliseconds(100)) || closing_) return;
  const Mark mark(transitioning_);
  if (present ? machine_.state() != State::PRIMARY_STATE_INACTIVE || !wanted_active_ : machine_.state() != State::PRIMARY_STATE_ACTIVE) return;
  if (std::chrono::steady_clock::now() < retry_at_) return;
  lost_ = !present;
  const bool done = run(present ? Transition::TRANSITION_ACTIVATE : Transition::TRANSITION_DEACTIVATE, reason);
  retry_at_ = done ? std::chrono::steady_clock::time_point{} : std::chrono::steady_clock::now() + kRetry;
}

void LifecycleNode::autostart() {
  built_ = true;
  if (!get_parameter_as<bool>("autostart_node")) return;
  std::unique_lock<std::timed_mutex> lock(transition_, std::defer_lock);  // 둘을 한 번에: 사이에 온 장치 (follow_device) 는 기다렸다가 본다
  if (!begin(lock)) return;
  const Mark mark(transitioning_);
  wanted_active_ = true;
  if (run(Transition::TRANSITION_CONFIGURE, {})) run(Transition::TRANSITION_ACTIVATE, {});
}

void LifecycleNode::shutdown() {
  if (transitioning_.load() == std::this_thread::get_id()) {
    logger().error("shutdown() cannot be called inside a transition callback (on_*)");
    return;
  }
  if (closing_.exchange(true)) return;
  {
    std::unique_lock<std::timed_mutex> lock(transition_, std::defer_lock);
    while (!lock.try_lock_for(std::chrono::seconds(2))) logger().warn("shutdown waits for the running transition (%s)", StateMachine::label_of(machine_.state()));
    const Mark mark(transitioning_);
    if (machine_.state() == State::PRIMARY_STATE_ACTIVE) run(Transition::TRANSITION_DEACTIVATE, "shutdown");
    if (machine_.state() == State::PRIMARY_STATE_ACTIVE) {  // on_deactivate 가 FAILURE 였다: 그래도 끝내는 중이니 막고 cleanup 까지 간다
      context().topics().set_node_active(name(), false);
      machine_.take({Transition::TRANSITION_ON_DEACTIVATE_SUCCESS, "transition_success", State::PRIMARY_STATE_ACTIVE, State::PRIMARY_STATE_INACTIVE});
    }
    announce_ = false;  // 아래는 노드의 발행이 정리된 뒤다
  }
  Node::shutdown();
  std::lock_guard<std::timed_mutex> lock(transition_);
  const Mark mark(transitioning_);
  if (machine_.state() == State::PRIMARY_STATE_INACTIVE) run(Transition::TRANSITION_CLEANUP, "shutdown");
  if (machine_.state() == State::PRIMARY_STATE_UNCONFIGURED) run(Transition::TRANSITION_UNCONFIGURED_SHUTDOWN, "shutdown");
}

void LifecycleNode::create_services() {
  create_service<ChangeStateRequest, ChangeStateResponse>(name() + "/change_state", [this](const ChangeStateRequest& request) {
    const auto from = net::message_origin();
    return ChangeStateResponse{change_state(request.transition, "change_state request" + (from.name.empty() ? std::string() : " (" + from.name + ")"))};
  });
  create_service<GetStateRequest, GetStateResponse>(name() + "/get_state", [this](const GetStateRequest&) { return GetStateResponse{get_current_state()}; });
  create_service<GetAvailableStatesRequest, GetAvailableStatesResponse>(name() + "/get_available_states", [](const GetAvailableStatesRequest&) { return GetAvailableStatesResponse{StateMachine::states()}; });
  create_service<GetAvailableTransitionsRequest, GetAvailableTransitionsResponse>(name() + "/get_available_transitions", [this](const GetAvailableTransitionsRequest&) { return GetAvailableTransitionsResponse{machine_.available()}; });
  create_service<GetAvailableTransitionsRequest, GetAvailableTransitionsResponse>(name() + "/get_transition_graph", [](const GetAvailableTransitionsRequest&) { return GetAvailableTransitionsResponse{StateMachine::graph()}; });
}

}  // namespace srf_engine
