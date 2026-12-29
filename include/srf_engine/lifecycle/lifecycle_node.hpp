#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include "srf_engine/lifecycle/state_machine.hpp"
#include "srf_engine/msgs/lifecycle_msgs.hpp"
#include "srf_engine/node.hpp"

namespace srf_engine {

// 상태가 있는 노드 (rclcpp_lifecycle::LifecycleNode): unconfigured → inactive → active, 끝은 finalized. 상태 · 전이 · 서비스 이름은 ROS 2 와 같다.
//   <노드>/change_state · get_state · get_available_states · get_available_transitions · get_transition_graph, 토픽 <노드>/transition_event
//
// inactive 는 "내지 않는다" 이다: 구독 · 타이머 · 서비스는 그대로 돌고, 이 노드의 발행만 막힌다 (rosout · diagnostics · parameter_events · transition_event 는 나간다).
//   active 가 끝날 때 마지막 속도가 0 이 아니었으면 0 을 한 번 낸다. inactive 인 동안 낸 latched 는 active 가 될 때 나간다. ActionServer 는 goal 을 거절한다.
//
// 물려받는 클래스가 지킬 것 둘 — 생성자 · 소멸자 안에서는 아직 (이미) 자기 on_* 가 불리지 않기 때문이다:
//   생성자의 마지막 줄에 autostart();   소멸자의 첫 줄에 shutdown();
class LifecycleNode : public Node {
 public:
  using State = msgs::lifecycle_msgs::State;
  using Transition = msgs::lifecycle_msgs::Transition;
  enum class CallbackReturn : std::uint8_t {
    SUCCESS = Transition::TRANSITION_CALLBACK_SUCCESS,
    FAILURE = Transition::TRANSITION_CALLBACK_FAILURE,  // 하지 못했다: 앞 상태로 돌아간다 (deactivate 면 active 로, shutdown 이면 그래도 finalized)
    ERROR = Transition::TRANSITION_CALLBACK_ERROR,      // 잘못됐다 (던진 것도): on_error 가 정리하면 unconfigured, 못 하면 finalized
  };

  explicit LifecycleNode(Context& context, std::string name = {}, std::map<std::string, ParamValue> parameters = {});
  ~LifecycleNode() override;

  [[nodiscard]] State get_current_state() const;
  [[nodiscard]] std::string state_reason() const;  // 지금 상태가 된 까닭 (없으면 "")

  // 전이 하나를 이 스레드에서 끝까지 한다. 도는 전이가 있으면 기다린다. 콜백이 SUCCESS 일 때만 true.
  //   전이의 콜백 (on_*) 안에서 부르면 하지 않고 false. deactivate · cleanup · shutdown 은 "사람이 껐다" 로 남아 장치가 돌아와도 저절로 켜지지 않는다
  bool change_state(std::uint8_t transition_id, const std::string& reason = {}) { return change_state(Transition{transition_id, {}}, reason); }
  bool change_state(const Transition& transition, const std::string& reason);  // id 가 0 이면 label 로
  bool configure(const std::string& reason = {}) { return change_state(Transition::TRANSITION_CONFIGURE, reason); }
  bool activate(const std::string& reason = {}) { return change_state(Transition::TRANSITION_ACTIVATE, reason); }
  bool deactivate(const std::string& reason = {}) { return change_state(Transition::TRANSITION_DEACTIVATE, reason); }
  bool cleanup(const std::string& reason = {}) { return change_state(Transition::TRANSITION_CLEANUP, reason); }

  // 노드를 끝낸다 (소멸자의 첫 줄에서. 여러 번 불러도 된다): deactivate → 콜백들이 끝나기를 기다림 (Node::shutdown) → cleanup → finalized
  void shutdown() override;

 protected:
  // previous: 전이하기 전의 상태. 기본은 아무 것도 하지 않고 SUCCESS — on_shutdown 만 그 상태에서 할 정리 (on_deactivate · on_cleanup) 를 부른다
  virtual CallbackReturn on_configure(const State& previous);
  virtual CallbackReturn on_activate(const State& previous);
  virtual CallbackReturn on_deactivate(const State& previous);
  virtual CallbackReturn on_cleanup(const State& previous);
  virtual CallbackReturn on_shutdown(const State& previous);
  virtual CallbackReturn on_error(const State& previous);  // 기본은 FAILURE (finalized). 켜 둔 것 (모터 · 연결) 이 있으면 여기서 끄고 SUCCESS: 앞의 콜백이 어디까지 했는지는 모른다

  // 파라미터 autostart_node (nav2 의 이름, 여기서는 기본 true) 가 켜져 있으면 configure → activate. 이것이 불리기 전에는 어떤 전이도 받지 않는다 (아직 다 만들어지지 않았다)
  void autostart();

  // 장치가 있나 없나를 상태로: 빠지면 deactivate, 돌아오면 activate (사람이 끈 것이면 그대로 둔다). 드라이버가 장치를 볼 때마다 부른다 — 바뀐 것이 없으면 아무 일도 하지 않는다.
  //   켜지 못했으면 1 초 뒤에 다시 해 본다. 붙자마자 저절로 켜지면 안 되는 장치 (모터) 는 빠진 것만 (present = false) 알린다
  //   사람이 전이를 하고 있으면 0.1 초만 기다리고 돌아온다 (장치 스레드가 갇히지 않게) — 다음에 볼 때 맞춘다
  void follow_device(bool present, const std::string& reason);

  // on_* 안에서: 이 전이의 까닭 (예: on_activate 가 FAILURE 를 돌려줄 때 "장치를 찾는 중")
  void set_reason(std::string reason);

 private:
  bool begin(std::unique_lock<std::timed_mutex>& lock);
  bool run(std::uint8_t transition_id, const std::string& reason);
  void take(const lifecycle::StateMachine::Step& step);
  CallbackReturn call(std::uint8_t state, const State& previous);
  void create_services();

  std::timed_mutex transition_;                    // 전이는 한 번에 하나
  std::atomic<std::thread::id> transitioning_{};  // 지금 전이를 하는 스레드
  std::atomic<bool> built_{false};                 // autostart() 가 불렸다
  std::atomic<bool> closing_{false};               // shutdown() 이 불렸다: 새 전이를 받지 않는다
  bool wanted_active_ = false;                     // transition_. 마지막에 사람 (또는 autostart) 이 켜 두었다
  std::chrono::steady_clock::time_point retry_at_{};  // transition_. follow_device 가 못 바꿨다: 이때까지 다시 하지 않는다
  bool lost_ = false;                              // transition_. 장치가 빠져서 inactive 다
  bool announce_ = true;                           // transition_. 상태를 알린다 (끝내는 동안은 끈다)
  lifecycle::StateMachine machine_;
  mutable std::mutex reason_mutex_;
  std::string reason_;
};

}  // namespace srf_engine
