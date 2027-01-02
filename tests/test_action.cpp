#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <chrono>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "test_framework.hpp"

namespace {

using StringServer = srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;
using StringClient = srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;

// goal 두 개를 보내 둘 다 실행 중인 순간이 있었는지 (동시에 돌아야만 서로를 기다리다 끝난다)
int max_running_with(std::size_t workers) {
  srf_engine::Context context;
  std::atomic<int> running{0}, peak{0};
  StringServer server(
      context, "concurrent_test",
      [&](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>&) {
        const int now = ++running;
        int seen = peak.load();
        while (now > seen && !peak.compare_exchange_weak(seen, now)) {
        }
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
        while (running.load() < 2 && std::chrono::steady_clock::now() < until) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        --running;
        return srf_engine::msgs::String{"ok"};
      },
      {}, workers);
  StringClient client(context, "concurrent_test");
  auto a = client.send_goal(srf_engine::msgs::String{"a"});
  auto b = client.send_goal(srf_engine::msgs::String{"b"});
  const auto ra = a->result(5.0);
  const auto rb = b->result(5.0);
  CHECK(ra.status == srf_engine::GoalStatus::Succeeded);
  CHECK(rb.status == srf_engine::GoalStatus::Succeeded);
  return peak.load();
}

}  // namespace

SRF_TEST(action_server_runs_one_goal_at_a_time_by_default) { CHECK_EQ(1, max_running_with(1)); }

SRF_TEST(action_server_with_workers_runs_goals_concurrently) { CHECK_EQ(2, max_running_with(2)); }

SRF_TEST(action_cancel_all_goals_stops_goals_of_other_clients_and_queued_ones) {
  srf_engine::Context context;
  std::atomic<int> ran{0};
  StringServer server(context, "cancel_all_test", [&](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>& handle) {
    ++ran;
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return srf_engine::msgs::String{"stopped"};
  });
  StringClient mine(context, "cancel_all_test"), other(context, "cancel_all_test");
  CHECK(!mine.cancel_all_goals());  // 아무것도 없다
  auto running = other.send_goal(srf_engine::msgs::String{"a"});
  auto queued = other.send_goal(srf_engine::msgs::String{"b"});
  CHECK(mine.cancel_all_goals());
  CHECK(running->result(5.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(queued->result(5.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(ran.load() <= 1);  // 기다리던 것은 시작하지 않는다
}

// App 이 끝날 때 Context 가 먼저 닫힌다: 결과도 취소도 더는 안 간다 — 기다리는 쪽이 풀려야 노드가 없어진다
SRF_TEST(action_waiting_ends_when_the_context_shuts_down) {
  srf_engine::Context context;
  StringServer server(context, "shutdown_test", [](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>& handle) {
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return srf_engine::msgs::String{"stopped"};
  });
  StringClient client(context, "shutdown_test");
  const auto running = client.send_goal(srf_engine::msgs::String{"a"});
  CHECK(running->result(0.05).status == srf_engine::GoalStatus::Accepted);
  context.shutdown();
  CHECK(running->result(1.0).status == srf_engine::GoalStatus::Unknown);
}

// 닫는 것과 겹쳐 보낸 goal: 답을 기다리던 것 · 받아들여진 것은 풀리고, 닫힌 뒤에 보낸 것은 보낼 때 예외다. 매달리는 것은 없다
SRF_TEST(action_goals_sent_while_the_context_shuts_down_do_not_hang) {
  for (int round = 0; round < 50; ++round) {
    srf_engine::Context context;
    StringServer server(context, "shutdown_race", [](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>& handle) {
      while (!handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      return srf_engine::msgs::String{"stopped"};
    }, [&](const srf_engine::msgs::String&) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));  // 답을 기다리는 사이에 닫히는 때도
      return true;
    });
    StringClient client(context, "shutdown_race");
    std::atomic<int> sent{0}, stuck{0}, refused{0};
    std::vector<std::thread> senders;
    for (int i = 0; i < 4; ++i) {
      senders.emplace_back([&] {
        try {
          for (;;) {
            const auto goal = client.send_goal(srf_engine::msgs::String{"a"});
            ++sent;
            if (goal->result(5.0).status == srf_engine::GoalStatus::Accepted) ++stuck;
          }
        } catch (const srf_engine::ServiceNotFoundError&) {
          ++refused;
        }
      });
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100 * (round % 10)));
    context.shutdown();
    for (auto& sender : senders) sender.join();
    CHECK_EQ(0, stuck.load());
    CHECK_EQ(4, refused.load());
  }
}

SRF_TEST(action_client_sends_goal_only_to_the_chosen_app) {
  srf_engine::Context context;
  StringServer server(context, "targeted_test",
                      [](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>&) {
                        return srf_engine::msgs::String{"ok"};
                      });
  StringClient client(context, "targeted_test");
  auto mine = client.send_goal(srf_engine::msgs::String{"a"}, {}, srf_engine::net::app_id(context.id()));
  CHECK(mine->result(5.0).status == srf_engine::GoalStatus::Succeeded);
  bool not_found = false;
  try {
    (void)client.send_goal(srf_engine::msgs::String{"b"}, {}, srf_engine::net::app_named("nobody"));
  } catch (const srf_engine::ServiceNotFoundError&) {
    not_found = true;
  }
  CHECK(not_found);
}

// 실패로 끝내며 까닭을 돌려준다: 보낸 쪽은 Aborted 와 결과를 함께 받는다. 다른 App 에서도, 취소를 부탁받은 뒤에도
SRF_TEST(action_aborted_goal_brings_its_result) {
  using namespace srf_engine::msgs::control;
  srf_engine::Context::Options server_options, client_options;
  server_options.name = "arm", server_options.network.host = "127.0.0.1", server_options.network.announce = false;
  srf_engine::Context arm(server_options);
  std::atomic<bool> started{false};
  srf_engine::ActionServer<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult> server(
      arm, "left/follow_joint_trajectory", [&started](srf_engine::ServerGoalHandle<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback>& handle) {
        started = true;
        const bool wait = handle.goal().goal_time_tolerance > 0.0;
        while (wait && !handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        handle.abort();
        return FollowJointTrajectoryResult{FollowJointTrajectoryResult::GOAL_TOLERANCE_VIOLATED, "joint2 is 0.1 off"};
      });
  client_options.name = "viz", client_options.network.add_server("127.0.0.1", arm.peer_network()->port());
  srf_engine::Context viz(client_options);
  for (auto* context : {&arm, &viz}) {
    srf_engine::ActionClient<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult> client(*context, "left/follow_joint_trajectory");
    for (int i = 0; i < 500 && context == &viz && viz.peer_network()->remote_services().empty(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    for (const bool cancel : {false, true}) {
      FollowJointTrajectoryGoal goal;
      goal.goal_time_tolerance = cancel ? 1.0 : 0.0;
      started = false;
      const auto handle = client.send_goal(goal);
      while (!started) std::this_thread::sleep_for(std::chrono::milliseconds(1));  // 시작 전에 취소하면 돌리지 않고 Canceled 다
      if (cancel) CHECK(handle->cancel());
      const auto outcome = handle->result(5.0);
      CHECK(outcome.status == srf_engine::GoalStatus::Aborted);
      const auto* result = std::any_cast<FollowJointTrajectoryResult>(&outcome.result);
      CHECK(result != nullptr && result->error_code == FollowJointTrajectoryResult::GOAL_TOLERANCE_VIOLATED && result->error_string == "joint2 is 0.1 off");
    }
  }
}

// workers 가 여럿이어도 어느 goal 이 나중에 왔는지는 order() 가 안다
SRF_TEST(action_goals_know_the_order_they_came_in) {
  srf_engine::Context context;
  std::mutex mutex;
  std::map<std::string, std::uint64_t> orders;
  StringServer server(
      context, "order_test",
      [&](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>& handle) {
        std::lock_guard<std::mutex> lock(mutex);
        orders[handle.goal().data] = handle.order();
        return srf_engine::msgs::String{"ok"};
      },
      {}, 4);
  StringClient client(context, "order_test");
  std::vector<decltype(client.send_goal(srf_engine::msgs::String{}))> sent;
  for (int i = 0; i < 50; ++i) sent.push_back(client.send_goal(srf_engine::msgs::String{std::to_string(i)}));
  for (auto& handle : sent) CHECK(handle->result(5.0).status == srf_engine::GoalStatus::Succeeded);
  for (int i = 0; i < 50; ++i) CHECK_EQ(static_cast<std::uint64_t>(i + 1), orders[std::to_string(i)]);
}

// 서버가 없어질 때: 도는 goal 도, 줄에서 기다리던 goal 도 취소로 끝난다 (예전에는 기다리던 것이 답을 못 받았다)
SRF_TEST(action_goals_that_wait_are_canceled_when_the_server_goes_away) {
  srf_engine::Context context;
  auto server = std::make_unique<StringServer>(context, "away_test", [&](srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>& handle) {
    while (!handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return srf_engine::msgs::String{"stopped"};
  });
  StringClient client(context, "away_test");
  const auto running = client.send_goal(srf_engine::msgs::String{"1"}), waiting = client.send_goal(srf_engine::msgs::String{"2"});
  server.reset();
  CHECK(running->result(2.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(waiting->result(2.0).status == srf_engine::GoalStatus::Canceled);
}
