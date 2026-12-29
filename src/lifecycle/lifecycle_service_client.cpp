#include "srf_engine/lifecycle/lifecycle_service_client.hpp"

#include <chrono>
#include <exception>
#include <thread>
#include <utility>

#include "srf_engine/context.hpp"

namespace srf_engine {

using namespace msgs::lifecycle_msgs;

namespace {
// 이 전이가 끝난 상태에 이미 있으면 다시 시킬 것이 없다
bool is_there(const std::string& transition, std::uint8_t state) {
  return (transition == "activate" && state == State::PRIMARY_STATE_ACTIVE) || (transition == "deactivate" && state == State::PRIMARY_STATE_INACTIVE);
}
}  // namespace

LifecycleServiceClient::LifecycleServiceClient(Context& context, std::string node) : context_(context), name_(std::move(node)), node_(context, name_ + "_client") {
  node_.subscribe<TransitionEvent>(name_ + "/transition_event", [this](const TransitionEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    reason_ = event.reason;
  });
}

LifecycleServiceClient::~LifecycleServiceClient() { node_.shutdown(); }

State LifecycleServiceClient::get_state(const net::AppFilter& to) { return context_.services().call<GetStateRequest, GetStateResponse>(name_ + "/get_state", {}, to).current_state; }

std::string LifecycleServiceClient::change_state(const std::string& transition, const net::AppFilter& to) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reason_.clear();
  }
  if (context_.services().call<ChangeStateRequest, ChangeStateResponse>(name_ + "/change_state", ChangeStateRequest{{0, transition}}, to).success) return {};
  const auto state = get_state(to);
  if (is_there(transition, state.id)) return {};
  std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 까닭은 다른 길 (transition_event) 로 온다
  std::lock_guard<std::mutex> lock(mutex_);
  return reason_.empty() ? transition + " is not possible: " + name_ + " is " + state.label : reason_;
}

std::string LifecycleServiceClient::activate(const net::AppFilter& to) {
  std::uint64_t before = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    before = offs_;
  }
  if (auto why = change_state("activate", to); !why.empty()) return why;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (offs_ == before) return {};
  }
  const auto why = deactivate(to);
  return why.empty() ? "it was switched off meanwhile" : why;
}

std::string LifecycleServiceClient::deactivate(const net::AppFilter& to) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++offs_;
  }
  return change_state("deactivate", to);
}

std::string LifecycleServiceClient::deactivate_everywhere() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++offs_;  // 아직 붙은 App 이 없어도
  }
  const auto owners = context_.services().owners(name_ + "/change_state");
  if (owners.empty()) return "no " + name_ + " is connected";
  std::string failed;
  for (const auto app : owners) {
    try {
      if (const auto why = deactivate(net::app_id(app)); !why.empty()) failed += (failed.empty() ? "" : "; ") + why;
    } catch (const std::exception& error) {
      failed += (failed.empty() ? "" : "; ") + std::string(error.what());
    }
  }
  return failed;
}

}  // namespace srf_engine
