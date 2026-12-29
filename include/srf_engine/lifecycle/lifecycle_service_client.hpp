#pragma once
// 다른 노드의 상태를 바꾸고 묻는 쪽 (nav2_util::LifecycleServiceClient). 안 바뀌었으면 그 노드가 말한 까닭을 준다
#include <mutex>
#include <string>

#include "srf_engine/msgs/lifecycle_msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/node.hpp"

namespace srf_engine {

class Context;

class LifecycleServiceClient {
 public:
  LifecycleServiceClient(Context& context, std::string node);  // node: 상태를 가진 노드의 이름
  ~LifecycleServiceClient();

  // transition: configure · activate · deactivate · cleanup · shutdown. 빈 글: 되었거나 이미 그 상태다. 아니면 까닭 (다른 길로 와서 0.3 초 기다린다).
  // to: 어느 App 의 노드인가. 비면 늘 쓰는 대상. 답이 없으면 던진다
  [[nodiscard]] std::string change_state(const std::string& transition, const net::AppFilter& to = {});
  [[nodiscard]] msgs::lifecycle_msgs::State get_state(const net::AppFilter& to = {});
  // activate 와 deactivate. 켜지는 동안 (activate 가 도는 동안) 끄면 켜지자마자 다시 끈다: 끄기가 늘 이긴다
  [[nodiscard]] std::string activate(const net::AppFilter& to = {});
  [[nodiscard]] std::string deactivate(const net::AppFilter& to = {});
  [[nodiscard]] bool connected() const;                // 이 노드가 있는 App 이 하나라도 붙어 있나
  [[nodiscard]] std::string deactivate_everywhere();  // 이 노드가 있는 App 모두에서. 하나가 안 되어도 나머지는 끈다

 private:
  Context& context_;
  const std::string name_;
  Node node_;
  std::mutex mutex_;
  std::string reason_;       // 마지막으로 상태가 바뀐 (안 바뀐) 까닭
  std::uint64_t offs_ = 0;   // 켜는 동안 누가 껐나
};

}  // namespace srf_engine
