#include "srf_engine/node.hpp"

#include <cxxabi.h>

#include <algorithm>
#include <cstdlib>
#include <exception>
#include <optional>

#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"

#include <atomic>
#include <stdexcept>
#include <utility>

namespace srf_engine {

namespace {
std::atomic<std::uint64_t> next_node_id{1};
}

Node::Node(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : context_(context), name_(name.empty() ? "node_" + std::to_string(next_node_id.fetch_add(1)) : std::move(name)) {
  net::check_node_name(name_);
  context_.register_node(name_);
  context_.topics().set_node(name_, {}, id_);
  if (!parameters.empty()) {
    context_.parameters().set_node_overrides(name_, std::move(parameters));
  }
  log_level_ = context_.parameters().declare<std::string>(
      name_, "log_level", "INFO",
      [](const std::string& level) { return parse_log_level(level).has_value(); });
  logger_ = std::make_unique<NodeLogger>(
      name_, [this](const msgs::Log& log) { publish(ROSOUT_TOPIC_NAME, log); },
      [this] { return context_.now(); },
      [this] {
        const auto level = parse_log_level(log_level_.value());
        return level.value_or(LogLevel::Info);
      });
  create_parameter_services();
  for (const char* topic : {ROSOUT_TOPIC_NAME, DIAGNOSTICS_TOPIC_NAME, "parameter_events"}) switch_topic(topic, {.always = true});
  diagnostics_period_ = context_.parameters().declare<double>(
      name_, "node_diagnostics_period", 5.0, [](const double& period) { return period >= 0.0; },
      [this](const double& period) { restart_diagnostics(period); });
  restart_diagnostics(diagnostics_period_.value());
}

std::vector<Node::Interface> Node::interfaces() const {
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  return interfaces_;
}

namespace {
std::string switch_name(const std::string& node, std::string topic) {
  if (topic == "tf") return "publish_tf";  // ROS 2 의 이름
  if (topic.rfind(node + "/", 0) == 0) topic.erase(0, node.size() + 1);
  std::replace(topic.begin(), topic.end(), '/', '_');
  return "enable_" + topic;
}
}  // namespace

void Node::note_class() {
  const std::type_info& type = typeid(*this);
  const std::type_info* known = class_.load(std::memory_order_acquire);
  if (known != nullptr && (*known == type || type == typeid(Node))) return;  // 소멸 중에는 다시 Node 로 보인다
  int status = 0;
  const std::unique_ptr<char, decltype(&std::free)> name(abi::__cxa_demangle(type.name(), nullptr, nullptr, &status), &std::free);
  context_.topics().set_node(name_, status == 0 && name ? name.get() : type.name(), id_);
  class_.store(&type, std::memory_order_release);
}

void Node::record_publisher(const std::string& topic, const std::string& resolved, std::string_view type) {
  note_class();
  {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    for (const auto& known : interfaces_) if (known.name == resolved && known.kind == "publisher") return;
  }
  switch_topic(topic);
  record_interface("publisher", resolved, type);
}

void Node::switch_topic(const std::string& topic, TopicSwitch options) {
  const std::string resolved = context_.resolve_name(name_, topic);
  std::lock_guard<std::recursive_mutex> lock(switches_mutex_);
  for (const auto& known : switches_) if (known.topic == resolved) return;
  if (options.parameter.empty()) options.parameter = switch_name(name_, topic);
  const std::string parameter = options.parameter;
  const bool shared = std::any_of(switches_.begin(), switches_.end(), [&](const Switch& known) { return known.options.parameter == parameter; });
  bool on = options.on;
  try {
    if (!shared) {
      const auto changed = [this, parameter](const auto&) { apply_switch(parameter); };
      msgs::rcl_interfaces::ParameterDescriptor description;
      description.description = "'" + topic + "' 토픽을 낸다 (끄면 내지 않는다)";
      if (context_.parameters().declared(name_).count(parameter) != 0) context_.parameters().add_on_change(name_, parameter, changed);  // 노드가 이미 선언한 bool
      else declare_parameter<bool>(parameter, on, description, {}, changed);
    }
    on = get_parameter_as<bool>(parameter);
  } catch (const std::exception& error) {  // 발행 중에 던지지 않는다
    system_log(LogLevel::Error, name_.c_str(), "'%s' 의 스위치 %s 를 만들지 못했다 — 늘 켜져 있다: %s", topic.c_str(), parameter.c_str(), error.what());
    return;
  }
  context_.topics().add_switch(resolved, name_, parameter, on, options.clear, options.always);
  switches_.push_back({resolved, std::move(options)});
}

void Node::apply_switch(const std::string& parameter) {
  std::vector<Switch> mine;
  {
    std::lock_guard<std::recursive_mutex> lock(switches_mutex_);
    for (const auto& entry : switches_) if (entry.options.parameter == parameter) mine.push_back(entry);
  }
  for (const auto& entry : mine) {
    // 두 곳에서 한꺼번에 바꿔도 마지막에는 파라미터의 지금 값과 같게 (인자를 믿지 않고 다시 읽는다)
    for (bool on = get_parameter_as<bool>(parameter); context_.topics().set_publishing(entry.topic, name_, on); on = get_parameter_as<bool>(parameter)) {
      if (on) logger().info("'%s' 를 켰다 (%s)", entry.topic.c_str(), parameter.c_str());
      else if (entry.options.warning.empty()) logger().info("'%s' 를 껐다 (%s)", entry.topic.c_str(), parameter.c_str());
      else logger().warn("'%s' 를 껐다 (%s) — %s", entry.topic.c_str(), parameter.c_str(), entry.options.warning.c_str());
      if (entry.options.on_change) entry.options.on_change(on);
    }
  }
}

void Node::record_interface(std::string_view kind, const std::string& name, std::string_view type) {
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  // publish 마다 불리므로 짧은 선형 탐색 (노드 하나가 쓰는 토픽은 보통 몇 개다)
  for (const auto& known : interfaces_) {
    if (known.name == name && known.kind == kind) {
      return;
    }
  }
  interfaces_.push_back({std::string(kind), name, std::string(type)});
}

msgs::DiagnosticStatus Node::diagnostic_status() const {
  msgs::DiagnosticStatus status;
  status.level = 0;
  status.name = "node/" + name_;
  status.hardware_id = context_.name();
  std::map<std::string, int> counts;
  for (const auto& entry : interfaces()) {
    ++counts[entry.kind];
    status.values.push_back({entry.kind + "/" + entry.name, entry.type});
  }
  for (const auto& [kind, count] : counts) {
    status.message += (status.message.empty() ? "" : " · ") + kind + " " + std::to_string(count);
  }
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscriptions;
  std::vector<std::pair<std::string, std::weak_ptr<detail::DeadlineWatch>>> watches;
  {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    subscriptions = subscriptions_;
    watches = watches_;
    if (!lifecycle_state_.empty()) {
      status.level = lifecycle_level_;
      status.message = lifecycle_state_ + (lifecycle_reason_.empty() ? "" : " (" + lifecycle_reason_ + ")") + (status.message.empty() ? "" : " · " + status.message);
      status.values.push_back({"lifecycle/state", lifecycle_state_});
      status.values.push_back({"lifecycle/reason", lifecycle_reason_});
    }
  }
  const auto warn = [&status](const std::string& topic, const char* why) {
    status.level = std::max<std::uint8_t>(status.level, 1);
    status.message += " · " + topic + " " + why;
  };
  for (const auto& subscription : subscriptions) {
    if (subscription->closed()) continue;
    const SubscriptionStats stats = subscription->stats();
    status.values.push_back({"qos/" + subscription->topic(), to_string(stats)});
    if (stats.late && !context_.topics().silenced(subscription->topic())) warn(subscription->topic(), "deadline 안에 안 온다");
    if (stats.incompatible > 0) warn(subscription->topic(), "deadline 이 안 맞는다");
    if (stats.age_unknown && subscription->last_had_lifespan()) warn(subscription->topic(), "나이를 못 재 lifespan 을 못 지킨다");
  }
  for (const auto& [topic, weak] : watches) {
    const auto watch = weak.lock();
    if (!watch) continue;
    status.values.push_back({"qos/publish/" + topic, "deadline 어김 " + std::to_string(watch->missed()) + (watch->late() ? " (지금 못 낸다)" : "")});
    if (watch->late()) warn(topic, "deadline 안에 못 낸다");
  }
  for (const auto& [parameter, value] : context_.parameters().declared(name_)) {
    status.values.push_back({"param/" + parameter, param_shown(parameter, value)});
  }
  return status;
}

void Node::keep_subscription(std::shared_ptr<detail::SubscriptionBase> subscription) {
  note_class();
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  subscriptions_.push_back(std::move(subscription));
}

void Node::keep_watch(const std::string& topic, const std::shared_ptr<detail::DeadlineWatch>& watch) {
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  watches_.emplace_back(topic, watch);
}

void Node::note_lifecycle(std::uint8_t level, const std::string& state, const std::string& reason) {
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  lifecycle_level_ = level;
  lifecycle_state_ = state;
  lifecycle_reason_ = reason;
}

void Node::restart_diagnostics(double period) {
  diagnostics_timer_.cancel();
  if (period > 0.0) {
    // 타이머 통계에서 노드 자기 타이머와 구분되게 이름을 따로 준다
    diagnostics_timer_ = context_.timers().create(period, [this] { publish_diagnostics(); }, name_ + "/diagnostics", strand_);
    timers_.push_back(diagnostics_timer_);
  }
}

void Node::publish_diagnostics() {
  if (!publishes(DIAGNOSTICS_TOPIC_NAME)) return;
  msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(diagnostic_status());
  publish(DIAGNOSTICS_TOPIC_NAME, std::move(array), QOS_DIAGNOSTICS);
}

void Node::create_parameter_services() {
  using namespace msgs::rcl_interfaces;

  // 값은 서비스 이벤트에 싣지 않는다 (비밀이 든 파라미터일 수 있다): 바뀐 것은 parameter_events 가 알린다
  create_service<GetParametersRequest, GetParametersResponse>(
      name_ + "/get_parameters", [this](const GetParametersRequest& request) {
        GetParametersResponse response;
        response.values.reserve(request.names.size());
        for (const auto& name : request.names) {
          try {
            response.values.push_back(parameter_value_message(context_.parameters().get(name_, name)));
          } catch (const std::exception&) {
            response.values.push_back(ParameterValue{});
          }
        }
        return response;
      }, ServiceIntrospection::Metadata);

  create_service<SetParametersRequest, SetParametersResponse>(
      name_ + "/set_parameters", [this](const SetParametersRequest& request) {
        SetParametersResponse response;
        response.results.reserve(request.parameters.size());
        for (const auto& parameter : request.parameters) {
          SetParametersResult result;
          try {
            context_.parameters().set(name_, parameter.name,
                                      param_value_from_message(parameter.value));
            result.successful = true;
          } catch (const std::exception& error) {
            result.reason = error.what();
          }
          response.results.push_back(std::move(result));
        }
        return response;
      }, ServiceIntrospection::Metadata);

  create_service<SetParametersRequest, SetParametersResponse>(
      name_ + "/set_parameters_atomically", [this](const SetParametersRequest& request) {
        SetParametersResponse response;
        std::vector<std::optional<ParamValue>> previous;
        previous.reserve(request.parameters.size());
        for (const auto& parameter : request.parameters) {
          try {
            previous.push_back(context_.parameters().get(name_, parameter.name));
          } catch (const std::exception&) {
            previous.push_back(std::nullopt);
          }
        }
        std::size_t applied = 0;
        std::string failure;
        for (const auto& parameter : request.parameters) {
          try {
            context_.parameters().set(name_, parameter.name,
                                      param_value_from_message(parameter.value));
            ++applied;
          } catch (const std::exception& error) {
            failure = error.what();
            break;
          }
        }
        if (!failure.empty()) {
          // 실패하면 앞서 적용한 값을 되돌린다 (on_change가 다시 불릴 수 있다).
          for (std::size_t i = 0; i < applied; ++i) {
            if (!previous[i]) {
              continue;
            }
            try {
              context_.parameters().set(name_, request.parameters[i].name, *previous[i]);
            } catch (const std::exception&) {
            }
          }
          for (const auto& parameter : request.parameters) {
            (void)parameter;
            SetParametersResult result;
            result.reason = failure;
            response.results.push_back(std::move(result));
          }
          return response;
        }
        for (const auto& parameter : request.parameters) {
          (void)parameter;
          SetParametersResult result;
          result.successful = true;
          response.results.push_back(std::move(result));
        }
        return response;
      }, ServiceIntrospection::Metadata);

  create_service<ListParametersRequest, ListParametersResponse>(
      name_ + "/list_parameters", [this](const ListParametersRequest& request) {
        ListParametersResponse response;
        const auto declared = context_.parameters().declared(name_);
        for (const auto& [name, value] : declared) {
          (void)value;
          bool matches = request.prefixes.empty();
          std::size_t depth = 0;
          for (const auto& prefix : request.prefixes) {
            if (prefix.empty() || name.compare(0, prefix.size(), prefix) == 0) {
              matches = true;
              std::size_t start = prefix.empty() ? 0 : prefix.size();
              if (start < name.size() && name[start] == '.') {
                ++start;
              }
              depth = 1;
              for (std::size_t i = start; i < name.size(); ++i) {
                if (name[i] == '.') {
                  ++depth;
                }
              }
              break;
            }
          }
          if (matches && (request.depth == 0 || depth <= request.depth)) {
            response.result.push_back(name);
          }
        }
        return response;
      });

  create_service<DescribeParametersRequest, DescribeParametersResponse>(
      name_ + "/describe_parameters", [this](const DescribeParametersRequest& request) {
        DescribeParametersResponse response;
        response.descriptors.reserve(request.names.size());
        for (const auto& name : request.names) {
          ParameterDescriptor descriptor;
          descriptor.name = name;
          try {
            descriptor.type = parameter_type_id(context_.parameters().get(name_, name));
            descriptor.read_only = context_.parameters().read_only(name_, name);
            descriptor.description = context_.parameters().description(name_, name);
          } catch (const std::exception&) {
          }
          response.descriptors.push_back(std::move(descriptor));
        }
        return response;
      });
}

Node::~Node() { shutdown(); }

void Node::shutdown() {
  for (auto& timer : timers_) {
    timer.cancel();
  }
  timers_.clear();
  std::vector<std::shared_ptr<detail::SubscriptionBase>> subscriptions;
  {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    subscriptions.swap(subscriptions_);
  }
  for (auto& subscription : subscriptions) {  // 먼저 끊는다: 기다린 뒤에 끊으면 그 사이에 온 메시지의 콜백이 또 줄을 선다
    subscription->cancel();
  }
  {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    for (const auto& entry : watches_)
      if (const auto live = entry.second.lock()) live->stop();  // 발행자의 on_deadline_missed 도 이 줄에서 돈다
  }
  context_.topics().forget_publisher(name_);
  // 도는 콜백이 노드 멤버를 만지고 있을 수 있다: 끝날 때까지 기다린다. 한도를 두고 지우면 그 콜백이 없어진 노드를 만진다. 자기 콜백 안에서 부르면 기다리지 않는다
  while (!strand_->wait_running(2.0)) system_log(LogLevel::Warn, name_.c_str(), "노드를 끝내려고 콜백 '%s' 이 끝나기를 기다린다", strand_->running_what().c_str());
  context_.topics().set_publishing(context_.resolve_name(name_, DIAGNOSTICS_TOPIC_NAME), name_, false);  // 정상으로 끝났다 (DIAGNOSTIC_OFF): STALE 로 남지 않게
  for (auto& service : services_) {
    service.destroy();
  }
  services_.clear();
}

}  // namespace srf_engine
