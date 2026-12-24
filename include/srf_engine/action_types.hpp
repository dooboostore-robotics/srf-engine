#pragma once

// 액션의 전송 타입. action.hpp(로컬 API)와 net RPC 코덱이 함께 쓴다.
// 여기에는 Context/Node 의존성이 없어야 한다 (net 계층에서 include 가능).

#include <any>
#include <cstdint>
#include <string>

namespace srf_engine {

enum class GoalStatus {
  Accepted,
  Succeeded,
  Canceled,
  Aborted,
  Rejected,
  Unknown,  // 받은 App 과 끊겼다: 어떻게 됐는지 모른다 (goal 은 그쪽에서 계속될 수 있다). 다시 붙으면 새 goal 을 보낸다 (ROS 2 STATUS_UNKNOWN)
};

struct SendGoalRequest {
  std::string goal_id;
  std::any goal;
};
struct SendGoalResponse {
  bool accepted = false;
  std::uint64_t server = 0;  // goal 을 받은 App 의 id — 끊기면 보낸 쪽이 안다
};
struct CancelGoalRequest {
  std::string goal_id;  // 비면 그 서버의 goal 모두 (누가 보냈든) — ROS 2 와 같다
};
struct CancelGoalResponse {
  bool canceled = false;
};

struct ActionEvent {
  std::string goal_id;
  bool has_feedback = false;
  bool has_result = false;
  std::any feedback;
  std::any result;
  GoalStatus status = GoalStatus::Accepted;
  bool withheld = false;  // 서버가 내용을 빼라고 했다 (ServiceIntrospection::Metadata): 클라이언트에는 다 가지만 녹화기는 내용을 담지 않는다
};

}  // namespace srf_engine
