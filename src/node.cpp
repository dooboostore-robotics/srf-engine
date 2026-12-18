#include "srf_engine/node.hpp"

#include <algorithm>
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
  context_.register_node(name_);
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
  diagnostics_period_ = context_.parameters().declare<double>(
      name_, "node_diagnostics_period", 5.0, [](const double& period) { return period >= 0.0; },
      [this](const double& period) { restart_diagnostics(period); });
  restart_diagnostics(diagnostics_period_.value());
}

std::vector<Node::Interface> Node::interfaces() const {
  std::lock_guard<std::mutex> lock(interfaces_mutex_);
  return interfaces_;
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
  for (const auto& [parameter, value] : context_.parameters().declared(name_)) {
    status.values.push_back({"param/" + parameter, param_to_string(value)});
  }
  return status;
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
  msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(diagnostic_status());
  publish(DIAGNOSTICS_TOPIC_NAME, std::move(array));
}

void Node::create_parameter_services() {
  using namespace msgs::rcl_interfaces;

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
      });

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
      });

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
      });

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
  for (auto& subscription : subscriptions_) {  // 먼저 끊는다: 기다린 뒤에 끊으면 그 사이에 온 메시지의 콜백이 또 줄을 선다
    subscription->cancel();
  }
  // 아직 도는 콜백이 노드 멤버를 만지고 있을 수 있다 (소멸자에서 멤버를 지우기 전에 기다린다).
  strand_->wait_idle(2.0);
  subscriptions_.clear();
  for (auto& service : services_) {
    service.destroy();
  }
  services_.clear();
}

}  // namespace srf_engine
