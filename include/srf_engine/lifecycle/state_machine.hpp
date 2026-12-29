#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "srf_engine/msgs/lifecycle_msgs.hpp"

namespace srf_engine::lifecycle {

// LifecycleNode 의 상태와 전이의 표 (rcl_lifecycle 의 default_state_machine.c 그대로). 콜백은 모른다: 무엇이 되는지만 안다
class StateMachine {
 public:
  using State = msgs::lifecycle_msgs::State;
  using Transition = msgs::lifecycle_msgs::Transition;

  struct Step {  // 전이 하나
    std::uint8_t id;
    const char* label;
    std::uint8_t start, goal;
  };

  [[nodiscard]] std::uint8_t state() const { return state_.load(); }
  std::uint8_t take(const Step& step) { return state_.exchange(step.goal); }  // 앞 상태를 돌려준다

  [[nodiscard]] const Step* find(std::uint8_t transition_id) const;  // 지금 상태에서 부를 수 있는 전이. 없으면 nullptr
  [[nodiscard]] std::uint8_t id_of(std::string_view label) const;    // 전이의 이름 → 번호 (shutdown 은 지금 상태의 것). 모르는 이름이면 0
  // 콜백이 끝난 뒤의 전이. result: TRANSITION_CALLBACK_SUCCESS · FAILURE, 나머지는 모두 ERROR
  [[nodiscard]] const Step& after(std::uint8_t result) const;

  [[nodiscard]] std::vector<msgs::lifecycle_msgs::TransitionDescription> available() const;  // 지금 상태에서
  [[nodiscard]] static std::vector<msgs::lifecycle_msgs::TransitionDescription> graph();     // 모두
  [[nodiscard]] static std::vector<State> states();
  [[nodiscard]] static const char* label_of(std::uint8_t state);
  [[nodiscard]] static State describe(std::uint8_t state) { return {state, label_of(state)}; }

 private:
  std::atomic<std::uint8_t> state_{State::PRIMARY_STATE_UNCONFIGURED};
};

}  // namespace srf_engine::lifecycle
