#pragma once

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/node.hpp"

namespace srf_engine::nodes {

// ROS diagnostic_aggregator: diagnostics 로 들어오는 status 들을 모아 묶는다.
//   diagnostics_agg            (DiagnosticArray)  그룹마다 요약 "/<그룹>" + 그 안의 항목 "/<그룹>/<원래 이름>"
//   diagnostics_toplevel_state (DiagnosticStatus) 전체에서 가장 나쁜 level 하나
// stale_timeout 동안 새 값이 없는 항목은 STALE(3)이 된다 (지우지 않는다: 멈춘 노드·장치가 보이게. 진단을 껐거나 정상으로 끝난 노드는 스스로 알리고 지워진다).
// 파라미터: period 1.0 s, stale_timeout 15.0 s (노드 status 는 5 s 마다라 3번 놓치면 stale),
//   analyzers ["Nodes=node/"] — "<그룹>=<이름 접두어>". 어느 접두어에도 안 맞으면 "Other".
class DiagnosticAggregatorNode final : public Node {
 public:
  explicit DiagnosticAggregatorNode(Context& context, std::string name = "diagnostic_aggregator",
                                std::map<std::string, ParamValue> parameters = {});
  ~DiagnosticAggregatorNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  // 지금 묶은 결과 (테스트·화면용). publish 하는 것과 같다.
  [[nodiscard]] msgs::DiagnosticArray aggregate() const;
  [[nodiscard]] msgs::DiagnosticStatus toplevel(const msgs::DiagnosticArray& aggregated) const;

 private:
  struct Item {
    msgs::DiagnosticStatus status;
    double received = 0.0;
  };
  void on_diagnostics(const msgs::DiagnosticArray& array);
  void publish_aggregate();
  [[nodiscard]] std::string group_of(const std::string& status_name) const;

  Parameter<double> period_;
  Parameter<double> stale_timeout_;
  Parameter<std::vector<std::string>> analyzers_;
  mutable std::mutex mutex_;
  std::map<std::string, Item> items_;
  Subscription<msgs::DiagnosticArray> subscription_;
  Timer timer_;
};

}  // namespace srf_engine::nodes
