#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

#include "srf/context.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/nodes/explore/frontier_explorer.hpp"
#include "srf/util/json.hpp"
#include "test_framework.hpp"

namespace {

// 10 x 10 m, 0.1 m 칸. 왼쪽 known 칸 수만큼 빈 칸, 나머지 모름 (-1). 가장자리는 벽.
srf::msgs::OccupancyGrid room(int known_columns) {
  srf::msgs::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = 0.1;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, -1);
  for (int y = 0; y < 100; ++y)
    for (int x = 0; x < known_columns && x < 100; ++x)
      grid.data[static_cast<std::size_t>(y) * 100 + x] = (x == 0 || y == 0 || y == 99 || x == 99) ? 100 : 0;
  return grid;
}

}  // namespace

SRF_TEST(explore_finds_frontier_between_known_and_unknown) {
  const auto frontiers = srf::nodes::find_frontiers(room(30), 1.0, 5.0);
  CHECK_EQ(std::size_t{1}, frontiers.size());
  CHECK_NEAR(2.95, frontiers[0].x, 0.11);  // 30번째 열 = 2.9~3.0 m
  CHECK_NEAR(5.0, frontiers[0].y, 0.6);
  CHECK(frontiers[0].size > 80);
  CHECK(srf::nodes::find_frontiers(room(100), 1.0, 5.0).empty());  // 다 아는 방
  CHECK(srf::nodes::find_frontiers(room(30), 1.0, 5.0, 1000).empty());  // 너무 작게 걸러짐
}

SRF_TEST(explore_drives_to_frontiers_until_complete) {
  srf::Context context;
  srf::Node world(context, "world");
  // 로봇 위치 TF (map → base_footprint)
  srf::msgs::TFMessage tf;
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {1.0, 5.0, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  world.publish("tf_static", tf, srf::QOS_LATCHED);
  world.publish("map", room(30), srf::QOS_LATCHED);
  // bt_navigator 대역: 목표에 가면 그 근처가 보인 것으로 지도를 넓힌다
  std::mutex mutex;
  std::vector<double> goals_x;
  int known = 30;
  srf::ActionServer<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                    srf::msgs::nav2::NavigateToPoseResult>
      nav(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION, [&](auto& handle) {
        std::lock_guard<std::mutex> lock(mutex);
        goals_x.push_back(handle.goal().pose.pose.position.x);
        known = std::min(100, known + 35);
        world.publish("map", room(known), srf::QOS_LATCHED);
        return srf::msgs::nav2::NavigateToPoseResult{};
      });
  srf::nodes::FrontierExplorer explorer(context, "explore", {{"replan_period", 0.2}});
  srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String> client(context, "explore");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto handle = client.send_goal(srf::msgs::String{R"({"max_seconds":20})"});
  const auto outcome = handle->result(20.0);
  CHECK((outcome.status == srf::GoalStatus::Succeeded));
  const auto* data = std::any_cast<srf::msgs::String>(&outcome.result);
  const auto result = srf::Json::parse(data ? data->data : "").value_or(srf::Json());
  CHECK_EQ(std::string("complete"), result["reason"].as_string());
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(goals_x.size() >= 2);  // 30 → 65 → 100 열
  CHECK(goals_x.front() < goals_x.back());  // 점점 오른쪽(모르는 쪽)으로
}
