#pragma once

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/topic.hpp"

namespace srf_engine::nodes {

// 명령 mux (ROS twist_mux 방식, 메시지 종류만 다르다 — TwistMuxNode · JointStateMuxNode):
//   입력 (topics: 이름마다 <이름>.topic · .timeout · .priority) 중 우선순위가 가장 높고 살아 있는 (timeout 안에 받은) 것 하나만 출력으로 낸다.
//   lock (std_msgs/Bool) 이 켜져 있거나 (timeout > 0 인데) 끊기면 그 priority 이하 입력은 막힌다.
template <class Msg>
class MuxNode : public Node {
 public:
  using Defaults = std::map<std::string, std::tuple<std::string, double, std::int64_t>>;  // 이름 → (topic, timeout, priority)

  [[nodiscard]] std::string out_topic() const { return out_.value(); }

  [[nodiscard]] int lock_priority() const {
    const double current = now();
    int level = -1;
    for (const auto& [name, lock] : lock_inputs_) {
      (void)name;
      const double timeout = lock.timeout.value();
      if (lock.state || (timeout > 0.0 && current - lock.last > timeout)) level = std::max(level, static_cast<int>(lock.priority.value()));
    }
    return level;
  }

  [[nodiscard]] std::string active() const {
    const double current = now();
    const int blocked = lock_priority();
    std::optional<std::pair<int, std::string>> winner;
    for (const auto& [name, input] : inputs_) {
      const int priority = static_cast<int>(input.priority.value());  // timeout · priority 는 서비스로 바꾸면 바로 (매번 읽는다)
      if (!input.received || current - input.last > input.timeout.value() || priority <= blocked) continue;
      const std::pair<int, std::string> candidate{priority, name};
      if (!winner || candidate > *winner) winner = candidate;
    }
    return winner ? winner->second : std::string{};
  }

 protected:
  // out_param: 출력 토픽 파라미터 이름 (TwistMuxNode 는 ROS 그대로 cmd_vel_out)
  MuxNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters, const std::string& out_param,
      const std::string& default_out, const std::vector<std::string>& default_topics, const Defaults& defaults)
      : Node(context, std::move(name), std::move(parameters)),
        out_(declare_parameter<std::string>(out_param, default_out)),
        topics_(declare_parameter<std::vector<std::string>>("topics", default_topics, msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
        locks_(declare_parameter<std::vector<std::string>>("locks", std::vector<std::string>{}, msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})) {
    if (!out_.value().empty()) switch_topic(out_.value(), {.parameter = "enable_" + out_param, .warning = "아래쪽이 명령을 받지 못한다"});
    started_ = now();
    for (const auto& input_name : topics_.value()) {
      std::string default_topic = input_name;
      double default_timeout = 0.5;
      std::int64_t default_priority = 50;
      if (auto it = defaults.find(input_name); it != defaults.end()) std::tie(default_topic, default_timeout, default_priority) = it->second;
      Input input;
      input.topic = declare_parameter<std::string>(input_name + ".topic", default_topic, msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
      input.timeout = declare_parameter<double>(input_name + ".timeout", default_timeout, [](double value) { return value > 0.0; });
      input.priority = declare_parameter<std::int64_t>(input_name + ".priority", default_priority, [](std::int64_t value) { return value >= 0 && value <= 255; });
      inputs_[input_name] = input;
      subscriptions_.push_back(subscribe<Msg>(input.topic, [this, input_name](const Msg& message) { on_input(input_name, message); }, QOS_COMMAND));
    }
    for (const auto& lock_name : locks_.value()) {
      Lock lock;
      lock.topic = declare_parameter<std::string>(lock_name + ".topic", lock_name, msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
      lock.timeout = declare_parameter<double>(lock_name + ".timeout", 0.0, [](double value) { return value >= 0.0; });
      lock.priority = declare_parameter<std::int64_t>(lock_name + ".priority", 255, [](std::int64_t value) { return value >= 0 && value <= 255; });
      lock.last = started_;
      lock_inputs_[lock_name] = lock;
      lock_subscriptions_.push_back(subscribe<msgs::Bool>(lock.topic, [this, lock_name](const msgs::Bool& flag) {
        auto it = lock_inputs_.find(lock_name);
        if (it == lock_inputs_.end()) return;
        it->second.state = flag.data;
        it->second.last = now();
      }, QOS_COMMAND));
    }
  }

 private:
  // 토픽 이름은 켤 때 구독을 정해 읽기 전용 (ROS 2 read_only), timeout · priority 는 손잡이 그대로 (쓸 때 읽는다)
  struct Input {
    std::string topic;
    Parameter<double> timeout;
    Parameter<std::int64_t> priority;
    double last = -1e18;
    bool received = false;
  };
  struct Lock {
    std::string topic;
    Parameter<double> timeout;
    Parameter<std::int64_t> priority;
    double last = 0.0;
    bool state = false;
  };

  void on_input(const std::string& name, const Msg& message) {
    auto it = inputs_.find(name);
    if (it == inputs_.end()) return;
    it->second.received = true;
    it->second.last = now();
    if (active() == name && !out_.value().empty()) publish(out_.value(), message);
  }

  Parameter<std::string> out_;
  Parameter<std::vector<std::string>> topics_;
  Parameter<std::vector<std::string>> locks_;
  std::map<std::string, Input> inputs_;
  std::map<std::string, Lock> lock_inputs_;
  double started_ = 0.0;
  std::vector<Subscription<Msg>> subscriptions_;
  std::vector<Subscription<msgs::Bool>> lock_subscriptions_;
};

}  // namespace srf_engine::nodes
