#include "srf_engine/lifecycle/state_machine.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

#include "srf_engine/msgs/lifecycle_msgs.hpp"

namespace srf_engine::lifecycle {

using namespace msgs::lifecycle_msgs;

namespace {

constexpr const char* kDone[] = {"transition_success", "transition_failure", "transition_error"};

// rcl_lifecycle default_state_machine.c 의 표 그대로 (차례도)
constexpr std::array<StateMachine::Step, 25> kSteps{{
    {Transition::TRANSITION_CONFIGURE, "configure", State::PRIMARY_STATE_UNCONFIGURED, State::TRANSITION_STATE_CONFIGURING},
    {10, kDone[0], State::TRANSITION_STATE_CONFIGURING, State::PRIMARY_STATE_INACTIVE},
    {11, kDone[1], State::TRANSITION_STATE_CONFIGURING, State::PRIMARY_STATE_UNCONFIGURED},
    {12, kDone[2], State::TRANSITION_STATE_CONFIGURING, State::TRANSITION_STATE_ERRORPROCESSING},
    {Transition::TRANSITION_CLEANUP, "cleanup", State::PRIMARY_STATE_INACTIVE, State::TRANSITION_STATE_CLEANINGUP},
    {20, kDone[0], State::TRANSITION_STATE_CLEANINGUP, State::PRIMARY_STATE_UNCONFIGURED},
    {21, kDone[1], State::TRANSITION_STATE_CLEANINGUP, State::PRIMARY_STATE_INACTIVE},
    {22, kDone[2], State::TRANSITION_STATE_CLEANINGUP, State::TRANSITION_STATE_ERRORPROCESSING},
    {Transition::TRANSITION_ACTIVATE, "activate", State::PRIMARY_STATE_INACTIVE, State::TRANSITION_STATE_ACTIVATING},
    {30, kDone[0], State::TRANSITION_STATE_ACTIVATING, State::PRIMARY_STATE_ACTIVE},
    {31, kDone[1], State::TRANSITION_STATE_ACTIVATING, State::PRIMARY_STATE_INACTIVE},
    {32, kDone[2], State::TRANSITION_STATE_ACTIVATING, State::TRANSITION_STATE_ERRORPROCESSING},
    {Transition::TRANSITION_DEACTIVATE, "deactivate", State::PRIMARY_STATE_ACTIVE, State::TRANSITION_STATE_DEACTIVATING},
    {40, kDone[0], State::TRANSITION_STATE_DEACTIVATING, State::PRIMARY_STATE_INACTIVE},
    {41, kDone[1], State::TRANSITION_STATE_DEACTIVATING, State::PRIMARY_STATE_ACTIVE},
    {42, kDone[2], State::TRANSITION_STATE_DEACTIVATING, State::TRANSITION_STATE_ERRORPROCESSING},
    {Transition::TRANSITION_UNCONFIGURED_SHUTDOWN, "shutdown", State::PRIMARY_STATE_UNCONFIGURED, State::TRANSITION_STATE_SHUTTINGDOWN},
    {Transition::TRANSITION_INACTIVE_SHUTDOWN, "shutdown", State::PRIMARY_STATE_INACTIVE, State::TRANSITION_STATE_SHUTTINGDOWN},
    {Transition::TRANSITION_ACTIVE_SHUTDOWN, "shutdown", State::PRIMARY_STATE_ACTIVE, State::TRANSITION_STATE_SHUTTINGDOWN},
    {50, kDone[0], State::TRANSITION_STATE_SHUTTINGDOWN, State::PRIMARY_STATE_FINALIZED},
    {51, kDone[1], State::TRANSITION_STATE_SHUTTINGDOWN, State::PRIMARY_STATE_FINALIZED},
    {52, kDone[2], State::TRANSITION_STATE_SHUTTINGDOWN, State::TRANSITION_STATE_ERRORPROCESSING},
    {60, kDone[0], State::TRANSITION_STATE_ERRORPROCESSING, State::PRIMARY_STATE_UNCONFIGURED},
    {61, kDone[1], State::TRANSITION_STATE_ERRORPROCESSING, State::PRIMARY_STATE_FINALIZED},
    {62, kDone[2], State::TRANSITION_STATE_ERRORPROCESSING, State::PRIMARY_STATE_FINALIZED},
}};

constexpr std::uint8_t kStates[] = {State::PRIMARY_STATE_UNKNOWN, State::PRIMARY_STATE_UNCONFIGURED, State::PRIMARY_STATE_INACTIVE, State::PRIMARY_STATE_ACTIVE,
                                    State::PRIMARY_STATE_FINALIZED, State::TRANSITION_STATE_CONFIGURING, State::TRANSITION_STATE_CLEANINGUP, State::TRANSITION_STATE_SHUTTINGDOWN,
                                    State::TRANSITION_STATE_ACTIVATING, State::TRANSITION_STATE_DEACTIVATING, State::TRANSITION_STATE_ERRORPROCESSING};

constexpr std::uint8_t kFirstPrivate = 10;  // 이 아래의 번호만 밖에서 부른다

TransitionDescription describe_step(const StateMachine::Step& step) {
  return {{step.id, step.label}, StateMachine::describe(step.start), StateMachine::describe(step.goal)};
}

template <class Match>
const StateMachine::Step* find_step(const Match& match) {
  const auto found = std::find_if(kSteps.begin(), kSteps.end(), match);
  return found == kSteps.end() ? nullptr : &*found;
}

}  // namespace

const StateMachine::Step* StateMachine::find(std::uint8_t transition_id) const {
  return find_step([&, start = state()](const Step& step) { return step.id < kFirstPrivate && step.id == transition_id && step.start == start; });
}

std::uint8_t StateMachine::id_of(std::string_view label) const {
  const auto* here = find_step([&, start = state()](const Step& step) { return step.id < kFirstPrivate && step.label == label && step.start == start; });
  const auto* any = here != nullptr ? here : find_step([&](const Step& step) { return step.id < kFirstPrivate && step.label == label; });
  return any == nullptr ? 0 : any->id;
}

const StateMachine::Step& StateMachine::after(std::uint8_t result) const {
  const int offset = result == Transition::TRANSITION_CALLBACK_SUCCESS ? 0 : result == Transition::TRANSITION_CALLBACK_FAILURE ? 1 : 2;  // 전이마다 +0 SUCCESS · +1 FAILURE · +2 ERROR
  return *find_step([&, start = state()](const Step& step) { return step.id >= kFirstPrivate && step.id % 10 == offset && step.start == start; });
}

std::vector<TransitionDescription> StateMachine::available() const {
  std::vector<TransitionDescription> result;
  const std::uint8_t start = state();
  for (const auto& step : kSteps) if (step.start == start) result.push_back(describe_step(step));
  return result;
}

std::vector<TransitionDescription> StateMachine::graph() {
  std::vector<TransitionDescription> result;
  for (const auto& step : kSteps) result.push_back(describe_step(step));
  return result;
}

std::vector<State> StateMachine::states() {
  std::vector<State> result;
  for (const auto state : kStates) result.push_back(describe(state));
  return result;
}

const char* StateMachine::label_of(std::uint8_t state) {
  switch (state) {
    case State::PRIMARY_STATE_UNCONFIGURED: return "unconfigured";
    case State::PRIMARY_STATE_INACTIVE: return "inactive";
    case State::PRIMARY_STATE_ACTIVE: return "active";
    case State::PRIMARY_STATE_FINALIZED: return "finalized";
    case State::TRANSITION_STATE_CONFIGURING: return "configuring";
    case State::TRANSITION_STATE_CLEANINGUP: return "cleaningup";
    case State::TRANSITION_STATE_SHUTTINGDOWN: return "shuttingdown";
    case State::TRANSITION_STATE_ACTIVATING: return "activating";
    case State::TRANSITION_STATE_DEACTIVATING: return "deactivating";
    case State::TRANSITION_STATE_ERRORPROCESSING: return "errorprocessing";
    default: return "unknown";
  }
}

}  // namespace srf_engine::lifecycle
