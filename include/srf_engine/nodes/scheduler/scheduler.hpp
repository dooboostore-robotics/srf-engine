#pragma once

#include <cstdint>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/nodes/scheduler/cron.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine::nodes {

// srf scheduler: crontab 처럼 정해진 시각에 String action 에 goal 을 보낸다 (로봇에게 "매일 9시에 분리수거해").
//   작업(job) = {이름, cron, action(기본 default_action 파라미터 = coordinator/task), goal(String), 켜짐, 시간 제한}
//   회차(run) = 한 번 실행: 시작·끝 시각, 계기(schedule|manual), 상태(running|done|failed|cancelled|timeout|skipped),
//               마지막 진행(feedback), 결과(result). 같은 작업이 아직 돌고 있으면 그 회차는 skipped.
//   action 으로 보내므로 진행·결과·취소를 그대로 받는다.
// 영속 (directory 파라미터, 다시 켜도 이어진다):
//   <directory>/schedule.yaml   작업 목록 — 추가·수정·삭제하면 바로 저장 (임시 파일 → 이름 바꾸기)
//   <directory>/<이름>.log       회차 기록 — 시작 · 진행 단계가 바뀔 때 · 끝(상태·걸린 시간·결과)을 한 줄씩 덧붙인다.
//                               다시 켜면 끝 줄들로 기록을 되살린다. 작업을 지워도 로그는 남는다.
//   작업 이름은 파일 이름이라 영문·숫자·_·- 만.
//
// service (String JSON → String JSON {"ok", ...} | {"ok":false,"error"}):
//   <name>/add     {"name","cron","goal","action"?,"enabled"?,"timeout"?}   → {"job"}
//   <name>/update  {"name", 바꿀 칸...}                                     → {"job"}
//   <name>/remove  {"name"}
//   <name>/list    {}                                                     → {"jobs":[... "next_run","running"]}
//   <name>/history {"name"?,"limit"?}                                     → {"runs":[...]} (최근 것부터)
//   <name>/run     {"name"}  지금 강제 실행                                → {"run_id"}
//   <name>/cancel  {"name"}  돌고 있는 회차 강제 취소
// topic: <name>/status (String JSON, 래치) — 작업 목록·돌고 있는 회차·최근 기록. 바뀔 때마다.
// param: directory (빈 문자열 = 저장 안 함), default_action, history_limit (200), tick_period (1 s, 0 = 시험용으로 직접 tick)
class Scheduler final : public Node {
 public:
  explicit Scheduler(Context& context, std::string name = "scheduler",
                     std::map<std::string, ParamValue> parameters = {});
  ~Scheduler() override;

  Scheduler(const Scheduler&) = delete;
  Scheduler& operator=(const Scheduler&) = delete;

  // now(로컬 벽시계 초) 기준으로 때가 된 작업을 보내고, 돌고 있는 회차를 정리한다. 타이머가 부른다 (시험은 직접).
  void tick(std::time_t now);
  // 서비스와 같은 일 (시험·다른 노드가 같은 프로세스에서 직접 부를 때)
  srf_engine::Json call(const std::string& method, const srf_engine::Json& request);

 private:
  using Client = ActionClient<msgs::String, msgs::String, msgs::String>;
  using Handle = ClientGoalHandle<msgs::String, msgs::String, msgs::String>;

  struct Job {
    std::string name;
    std::string cron;
    std::string action;
    std::string goal;
    bool enabled = true;
    double timeout = 3600.0;
    std::time_t created = 0;
    std::time_t last_fired = 0;  // 같은 분에 두 번 보내지 않게
  };
  struct Run {
    std::uint64_t id = 0;
    std::string job;
    std::string trigger;
    std::time_t started = 0;
    std::time_t finished = 0;
    std::string state;
    std::string feedback;
    std::string result;
    std::string last_stage;  // 로그에 진행 단계가 바뀔 때만 적는다
    std::shared_ptr<Handle> handle;
  };

  srf_engine::Json add(const srf_engine::Json& request);
  srf_engine::Json update(const srf_engine::Json& request);
  srf_engine::Json remove(const srf_engine::Json& request);
  srf_engine::Json list() const;
  srf_engine::Json history(const srf_engine::Json& request) const;
  srf_engine::Json run_now(const srf_engine::Json& request);
  srf_engine::Json cancel(const srf_engine::Json& request);
  // 잠금 안에서 부른다
  srf_engine::Json start(Job& job, const std::string& trigger, std::time_t now);
  void finish(Run& run, const std::string& state, std::time_t now);
  srf_engine::Json job_json(const Job& job) const;
  static srf_engine::Json run_json(const Run& run);
  void changed();  // 저장 + status 발행 (잠금 밖에서)
  void load();
  // <directory>/<job>.log 에 한 줄: "YYYY-MM-DD HH:MM:SS <event> <json>"
  void append_log(const std::string& job, const std::string& event, const srf_engine::Json& data) const;
  Client& client(const std::string& action);

  Parameter<std::string> directory_;
  Parameter<std::string> default_action_;
  Parameter<std::int64_t> history_limit_;
  Parameter<double> tick_period_;
  std::string prefix_;

  mutable std::mutex mutex_;
  std::vector<Job> jobs_;
  std::map<std::string, Run> running_;  // job 이름 → 돌고 있는 회차
  std::deque<Run> history_;             // 끝난 회차, 최근 것이 앞
  std::uint64_t next_run_ = 1;
  std::map<std::string, std::unique_ptr<Client>> clients_;
  Timer timer_;
};

}  // namespace srf_engine::nodes
