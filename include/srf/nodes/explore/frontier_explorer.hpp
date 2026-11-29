#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf::nodes {

// 프론티어: 아는 빈 칸 중 모르는 칸과 맞닿은 칸들의 덩어리 (그 너머가 아직 안 본 곳).
struct Frontier {
  double x = 0.0;  // 목표로 쓸 칸 (덩어리 무게중심에서 가장 가까운 프론티어 칸, map 좌표)
  double y = 0.0;
  std::size_t size = 0;  // 칸 수
  double distance = 0.0;  // 로봇에서 직선 거리
};

// grid 에서 프론티어를 찾아 비용(가까움·큼) 순으로. min_size 칸보다 작은 덩어리는 버린다.
std::vector<Frontier> find_frontiers(const msgs::OccupancyGrid& grid, double robot_x, double robot_y,
                                     std::size_t min_size = 5);

// explore_lite(m-explore) 흉내: SLAM 이 만드는 map 에서 프론티어를 골라 navigate_to_pose 로 보내고,
// 프론티어가 없어질 때까지(또는 시간이 다 될 때까지) 반복한다. 못 간 목표는 블랙리스트에 넣는다.
// action: explore (goal String JSON {"max_seconds":300,"min_frontier":5} → feedback {"goal":[x,y],"frontiers":n,
//         "goals":k,"elapsed":s} → result {"ok":true,"reason":"complete|time|no_map","goals":k,"failed":f})
class FrontierExplorer final : public Node {
 public:
  explicit FrontierExplorer(Context& context, std::string name = "explore",
                            std::map<std::string, ParamValue> parameters = {});
  ~FrontierExplorer() override;

  FrontierExplorer(const FrontierExplorer&) = delete;
  FrontierExplorer& operator=(const FrontierExplorer&) = delete;

 private:
  using Server = ActionServer<msgs::String, msgs::String, msgs::String>;
  using Handle = ServerGoalHandle<msgs::String, msgs::String>;
  using NavClient = ActionClient<msgs::nav2::NavigateToPoseGoal, msgs::nav2::NavigateToPoseFeedback,
                                 msgs::nav2::NavigateToPoseResult>;

  msgs::String execute(Handle& handle);
  std::optional<std::pair<double, double>> robot_xy();
  [[nodiscard]] bool blacklisted(double x, double y) const;

  Parameter<std::string> map_topic_;
  Parameter<std::string> global_frame_;
  Parameter<std::string> robot_frame_;
  Parameter<double> blacklist_radius_;
  Parameter<double> replan_period_;
  Parameter<double> goal_timeout_;

  Buffer tf_buffer_;
  std::unique_ptr<TransformListener> tf_listener_;
  std::unique_ptr<NavClient> nav_;
  std::unique_ptr<Server> server_;
  std::mutex mutex_;
  msgs::OccupancyGrid map_;
  bool map_seen_ = false;
  std::vector<std::pair<double, double>> blacklist_;
};

}  // namespace srf::nodes
