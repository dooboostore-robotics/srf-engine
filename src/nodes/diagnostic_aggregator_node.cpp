#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"

#include <algorithm>
#include <utility>

namespace srf_engine::nodes {

namespace {

constexpr std::int8_t kStale = 3;

const char* level_text(std::int8_t level) {
  switch (level) {
    case 0:
      return "OK";
    case 1:
      return "Warning";
    case 2:
      return "Error";
    default:
      return "Stale";
  }
}

}  // namespace

DiagnosticAggregatorNode::DiagnosticAggregatorNode(Context& context, std::string name,
                                           std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  switch_topic(DIAGNOSTICS_AGG_TOPIC_NAME);
  switch_topic(DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME);
  period_ = declare_parameter<double>("period", 1.0, [](const double& value) { return value > 0.0; }, [this](const double& period) {
    timer_.cancel();  // 서비스로 바꾸면 그 주기로 다시
    timer_ = create_timer(period, [this] { publish_aggregate(); });
  });
  stale_timeout_ = declare_parameter<double>("stale_timeout", 15.0, [](const double& value) { return value > 0.0; });
  analyzers_ = declare_parameter<std::vector<std::string>>(
      "analyzers", std::vector<std::string>{"Nodes=node/"}, [](const std::vector<std::string>& entries) {
        return std::all_of(entries.begin(), entries.end(), [](const std::string& entry) {
          const auto equals = entry.find('=');
          return equals != std::string::npos && equals > 0;
        });
      });
  subscription_ = subscribe<msgs::DiagnosticArray>(
      DIAGNOSTICS_TOPIC_NAME, [this](const msgs::DiagnosticArray& array) { on_diagnostics(array); }, QOS_DIAGNOSTICS);
  timer_ = create_timer(period_.value(), [this] { publish_aggregate(); });
}

void DiagnosticAggregatorNode::on_diagnostics(const msgs::DiagnosticArray& array) {
  const double received = now();
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& status : array.status) {
    if (status.message == DIAGNOSTIC_OFF) items_.erase(status.name);  // 일부러 껐다: STALE 로 남기지 않는다
    else items_[status.name] = Item{status, received};
  }
}

std::string DiagnosticAggregatorNode::group_of(const std::string& status_name) const {
  for (const auto& entry : analyzers_.value()) {
    const auto equals = entry.find('=');
    if (status_name.rfind(entry.substr(equals + 1), 0) == 0) {
      return entry.substr(0, equals);
    }
  }
  return "Other";
}

msgs::DiagnosticArray DiagnosticAggregatorNode::aggregate() const {
  const double current = now();
  const double timeout = stale_timeout_.value();
  std::map<std::string, std::vector<msgs::DiagnosticStatus>> groups;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [status_name, item] : items_) {
      msgs::DiagnosticStatus status = item.status;
      if (current - item.received > timeout) {
        status.level = kStale;
      }
      const std::string group = group_of(status_name);
      status.name = "/" + group + "/" + status_name;
      groups[group].push_back(std::move(status));
    }
  }
  msgs::DiagnosticArray aggregated;
  aggregated.header.stamp = current;
  for (auto& [group, children] : groups) {
    msgs::DiagnosticStatus summary;
    summary.name = "/" + group;
    for (const auto& child : children) {
      summary.level = std::max(summary.level, child.level);
    }
    summary.message = level_text(summary.level);
    aggregated.status.push_back(std::move(summary));
    for (auto& child : children) {
      aggregated.status.push_back(std::move(child));
    }
  }
  return aggregated;
}

msgs::DiagnosticStatus DiagnosticAggregatorNode::toplevel(const msgs::DiagnosticArray& aggregated) const {
  msgs::DiagnosticStatus state;
  state.name = "toplevel_state";
  for (const auto& status : aggregated.status) {
    state.level = std::max(state.level, status.level);
  }
  state.message = level_text(state.level);
  return state;
}

void DiagnosticAggregatorNode::publish_aggregate() {
  if (!publishes(DIAGNOSTICS_AGG_TOPIC_NAME) && !publishes(DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME)) return;
  msgs::DiagnosticArray aggregated = aggregate();
  msgs::DiagnosticStatus state = toplevel(aggregated);
  publish(DIAGNOSTICS_AGG_TOPIC_NAME, std::move(aggregated));
  publish(DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME, std::move(state));
}

}  // namespace srf_engine::nodes
