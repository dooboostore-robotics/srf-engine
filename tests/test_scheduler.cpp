#include <atomic>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/nodes/scheduler/cron.hpp"
#include "srf_engine/nodes/scheduler/scheduler.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

namespace {

std::time_t at(int year, int month, int day, int hour, int minute) {
  std::tm tm{};
  tm.tm_year = year - 1900;
  tm.tm_mon = month - 1;
  tm.tm_mday = day;
  tm.tm_hour = hour;
  tm.tm_min = minute;
  tm.tm_isdst = -1;
  return std::mktime(&tm);
}

using StringServer = srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;

// 일을 받는 쪽 대역: goal 을 기록하고 ticks×50ms 뒤 끝 (취소되면 cancelled)
struct Worker : srf_engine::Node {
  std::mutex mutex;
  std::vector<std::string> goals;
  std::atomic<int> ticks{2};
  std::unique_ptr<StringServer> server;
  explicit Worker(srf_engine::Context& c) : Node(c, "worker") {
    server = std::make_unique<StringServer>(c, "worker/task", [this](auto& handle) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(handle.goal().data);
      }
      for (int i = 0; i < ticks.load(); ++i) {
        if (handle.is_cancel_requested()) return srf_engine::msgs::String{R"({"stage":"cancelled"})"};
        handle.publish_feedback(srf_engine::msgs::String{R"({"stage":"working"})"});
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      return srf_engine::msgs::String{R"({"stage":"done"})"};
    });
  }
};

std::string last_state(srf_engine::nodes::Scheduler& s, const std::string& name) {
  srf_engine::Json request = srf_engine::Json::object();
  request["name"] = name;
  const auto runs = s.call("history", request)["runs"].as_array();
  return runs.empty() ? std::string{} : runs.front()["state"].as_string();
}

}  // namespace

SRF_TEST(cron_parse_and_next) {
  std::string error;
  const auto work = srf_engine::nodes::Cron::parse("*/15 9-17 * * 1-5", error);  // 평일 9~17시 15분마다
  CHECK(work.has_value());
  CHECK(work->matches(at(2026, 11, 30, 9, 45)));   // 월요일
  CHECK(!work->matches(at(2026, 11, 30, 9, 50)));
  CHECK(!work->matches(at(2026, 11, 29, 10, 0)));  // 일요일
  const auto next = work->next_after(at(2026, 11, 27, 17, 45));  // 금 17:45 다음 → 월 09:00
  CHECK(next.has_value() && *next == at(2026, 11, 30, 9, 0));
  const auto daily = srf_engine::nodes::Cron::parse("@daily", error);
  CHECK(daily && daily->matches(at(2026, 1, 2, 0, 0)) && !daily->matches(at(2026, 1, 2, 0, 1)));
  const auto either = srf_engine::nodes::Cron::parse("0 8 1 * 0", error);  // 1일 또는 일요일 (crontab OR)
  CHECK(either && either->matches(at(2026, 12, 1, 8, 0)) && either->matches(at(2026, 11, 29, 8, 0)));
  const auto sunday7 = srf_engine::nodes::Cron::parse("0 8 * * 7", error);
  CHECK(sunday7 && sunday7->matches(at(2026, 11, 29, 8, 0)));
  const auto once = srf_engine::nodes::Cron::parse("@at 2026-12-01 07:30", error);
  CHECK(once && once->once() && once->matches(at(2026, 12, 1, 7, 30)));
  CHECK(!once->next_after(at(2026, 12, 1, 8, 0)).has_value());
  for (const char* bad : {"* * * *", "60 * * * *", "* 24 * * *", "*/0 * * * *", "a * * * *", "@at tomorrow"}) {
    CHECK(!srf_engine::nodes::Cron::parse(bad, error).has_value());
  }
}

SRF_TEST(scheduler_runs_records_skips_cancels_and_persists) {
  const auto dir = std::filesystem::temp_directory_path() / "srf_test_schedule";
  std::filesystem::remove_all(dir);
  srf_engine::Context context;
  Worker worker(context);
  {
    srf_engine::nodes::Scheduler scheduler(context, "scheduler",
                                    {{"tick_period", 0.0}, {"directory", dir.string()}, {"default_action", std::string("worker/task")}});
    srf_engine::Json job = srf_engine::Json::object();
    job["name"] = "sort";
    job["cron"] = "0 9 * * *";
    job["goal"] = "분리수거해";
    job["timeout"] = 200000.0;  // 시험이 하루를 건너뛰어도 시간 초과로 끝나지 않게
    CHECK(scheduler.call("add", job)["ok"].as_bool());
    CHECK(!scheduler.call("add", job)["ok"].as_bool());  // 같은 이름
    srf_engine::Json bad = job;
    bad["name"] = "bad";
    bad["cron"] = "nope";
    CHECK(!scheduler.call("add", bad)["ok"].as_bool());
    bad["cron"] = "@daily";
    bad["name"] = "../escape";  // 이름이 파일 이름이 된다
    CHECK(!scheduler.call("add", bad)["ok"].as_bool());
    CHECK(std::filesystem::exists(dir / "schedule.yaml"));  // 추가하자마자 저장

    scheduler.tick(at(2026, 11, 30, 8, 59));  // 아직
    CHECK(worker.goals.empty());
    worker.ticks = 40;  // 2 초짜리 일
    scheduler.tick(at(2026, 11, 30, 9, 0));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    {
      std::lock_guard<std::mutex> lock(worker.mutex);
      CHECK_EQ(std::size_t{1}, worker.goals.size());
      CHECK_EQ(std::string("분리수거해"), worker.goals.front());
    }
    scheduler.tick(at(2026, 11, 30, 9, 0));  // 같은 분 → 또 보내지 않는다
    CHECK_EQ(std::string("running"), last_state(scheduler, "sort"));
    CHECK(!scheduler.call("run", job)["ok"].as_bool());  // 이미 돌고 있다
    // 다음 날 9시인데 아직 돌고 있으면 skipped
    scheduler.tick(at(2026, 12, 1, 9, 0));
    srf_engine::Json query = srf_engine::Json::object();
    query["name"] = "sort";
    const auto runs = scheduler.call("history", query)["runs"].as_array();
    CHECK(runs.size() >= 2 && runs[1]["state"].as_string() == "skipped");
    // 강제 취소
    CHECK(scheduler.call("cancel", query)["ok"].as_bool());
    CHECK_EQ(std::string("cancelled"), last_state(scheduler, "sort"));
    // 강제 실행 → 끝나면 done
    worker.ticks = 2;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(scheduler.call("run", query)["ok"].as_bool());
    for (int i = 0; i < 40 && last_state(scheduler, "sort") == "running"; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      scheduler.tick(std::time(nullptr));
    }
    CHECK_EQ(std::string("done"), last_state(scheduler, "sort"));
    // 수정
    srf_engine::Json change = srf_engine::Json::object();
    change["name"] = "sort";
    change["cron"] = "30 18 * * 1-5";
    change["enabled"] = false;
    const auto updated = scheduler.call("update", change);
    CHECK(updated["ok"].as_bool() && updated["job"]["cron"].as_string() == "30 18 * * 1-5" &&
          updated["job"]["next_run"].as_string().empty());  // 꺼짐 → 다음 실행 없음
    const auto list = scheduler.call("list", srf_engine::Json::object());
    CHECK_EQ(std::size_t{1}, list["jobs"].as_array().size());
  }
  // 다시 켜도 작업·기록이 남는다
  // 로그: 회차마다 start · (진행 단계) · end
  {
    std::ifstream log(dir / "sort.log");
    std::string text((std::istreambuf_iterator<char>(log)), std::istreambuf_iterator<char>());
    CHECK(text.find(" start ") != std::string::npos && text.find(" end ") != std::string::npos);
    CHECK(text.find("\"state\":\"skipped\"") != std::string::npos && text.find("\"state\":\"done\"") != std::string::npos);
    CHECK(text.find(" progress ") != std::string::npos && text.find("\"stage\":\"working\"") != std::string::npos);
  }
  srf_engine::nodes::Scheduler again(context, "scheduler2", {{"tick_period", 0.0}, {"directory", dir.string()}});
  const auto jobs = again.call("list", srf_engine::Json::object())["jobs"].as_array();
  CHECK(jobs.size() == 1 && jobs.front()["cron"].as_string() == "30 18 * * 1-5" && !jobs.front()["enabled"].as_bool());
  CHECK_EQ(std::string("done"), last_state(again, "sort"));
  srf_engine::Json gone = srf_engine::Json::object();
  gone["name"] = "sort";
  CHECK(again.call("remove", gone)["ok"].as_bool());
  CHECK(again.call("list", srf_engine::Json::object())["jobs"].as_array().empty());
  CHECK(std::filesystem::exists(dir / "sort.log"));  // 지워도 기록은 남는다
  std::filesystem::remove_all(dir);
}
