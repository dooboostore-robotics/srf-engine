#include "srf_engine/nodes/scheduler/scheduler.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf_engine/util/yaml.hpp"

namespace srf_engine::nodes {
namespace {

srf_engine::Json fail(const std::string& error) {
  srf_engine::Json out = srf_engine::Json::object();
  out["ok"] = false;
  out["error"] = error;
  return out;
}

srf_engine::Json ok() {
  srf_engine::Json out = srf_engine::Json::object();
  out["ok"] = true;
  return out;
}

bool finished_status(GoalStatus status) { return status != GoalStatus::Accepted; }

}  // namespace

Scheduler::Scheduler(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  directory_ = declare_parameter<std::string>("directory", std::string(""));
  default_action_ = declare_parameter<std::string>("default_action", std::string("coordinator/task"));
  history_limit_ = declare_parameter("history_limit", 200, [](const std::int64_t& v) { return v > 0; });
  tick_period_ = declare_parameter<double>("tick_period", 1.0, [](const double& v) { return v >= 0.0; });
  prefix_ = this->name() + "/";
  load();
  for (const char* method : {"add", "update", "remove", "list", "history", "run", "cancel"}) {
    create_service<msgs::String, msgs::String>(prefix_ + method, [this, m = std::string(method)](const msgs::String& request) {
      return msgs::String{call(m, srf_engine::Json::parse(request.data).value_or(srf_engine::Json::object())).dump()};
    });
  }
  if (tick_period_.value() > 0.0) {
    timer_ = create_timer(tick_period_.value(), [this] { tick(std::time(nullptr)); });
  }
  changed();
  logger().info("Scheduler: ready jobs=%zu history=%zu directory=%s service=%s{add,update,remove,list,history,run,cancel}",
                jobs_.size(), history_.size(), directory_.value().c_str(), prefix_.c_str());
}

Scheduler::~Scheduler() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
  timer_ = Timer{};
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [name, run] : running_) {
    if (run.handle) (void)run.handle->cancel();
  }
}

srf_engine::Json Scheduler::call(const std::string& method, const srf_engine::Json& request) {
  srf_engine::Json out;
  if (method == "add") out = add(request);
  else if (method == "update") out = update(request);
  else if (method == "remove") out = remove(request);
  else if (method == "list") return list();
  else if (method == "history") return history(request);
  else if (method == "run") out = run_now(request);
  else if (method == "cancel") out = cancel(request);
  else return fail("모르는 요청: " + method);
  if (out["ok"].as_bool()) changed();
  return out;
}

Scheduler::Client& Scheduler::client(const std::string& action) {
  auto& slot = clients_[action];
  if (!slot) slot = std::make_unique<Client>(context(), action);
  return *slot;
}

srf_engine::Json Scheduler::job_json(const Job& job) const {
  srf_engine::Json out = srf_engine::Json::object();
  out["name"] = job.name;
  out["cron"] = job.cron;
  out["action"] = job.action;
  out["goal"] = job.goal;
  out["enabled"] = job.enabled;
  out["timeout"] = job.timeout;
  out["created"] = local_minute(job.created);
  std::string error;
  const auto cron = Cron::parse(job.cron, error);
  const auto next = cron && job.enabled ? cron->next_after(std::time(nullptr)) : std::nullopt;
  out["next_run"] = next ? local_minute(*next) : std::string{};
  out["running"] = running_.count(job.name) != 0;
  for (const auto& run : history_) {
    if (run.job != job.name) continue;
    out["last_state"] = run.state;
    out["last_run"] = local_minute(run.started);
    break;
  }
  return out;
}

srf_engine::Json Scheduler::run_json(const Run& run) {
  srf_engine::Json out = srf_engine::Json::object();
  out["run_id"] = static_cast<std::int64_t>(run.id);
  out["job"] = run.job;
  out["trigger"] = run.trigger;
  out["state"] = run.state;
  out["started"] = local_minute(run.started);
  out["finished"] = local_minute(run.finished);
  out["seconds"] = static_cast<std::int64_t>((run.finished != 0 ? run.finished : std::time(nullptr)) - run.started);
  out["feedback"] = srf_engine::Json::parse(run.feedback).value_or(srf_engine::Json(run.feedback));
  out["result"] = srf_engine::Json::parse(run.result).value_or(srf_engine::Json(run.result));
  return out;
}

srf_engine::Json Scheduler::add(const srf_engine::Json& request) {
  Job job;
  job.name = request["name"].as_string();
  job.cron = request["cron"].as_string();
  job.goal = request["goal"].as_string();
  job.action = request["action"].as_string(default_action_.value());
  job.enabled = request["enabled"].as_bool(true);
  job.timeout = request["timeout"].as_double(3600.0);
  job.created = std::time(nullptr);
  if (job.name.empty()) return fail("name 이 없다");
  if (!std::all_of(job.name.begin(), job.name.end(),
                   [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-'; })) {
    return fail("name 은 영문·숫자·_·- 만 (로그 파일 이름이 된다): " + job.name);
  }
  if (job.goal.empty()) return fail("goal 이 없다");
  std::string error;
  if (!Cron::parse(job.cron, error)) return fail("cron: " + error);
  std::lock_guard<std::mutex> lock(mutex_);
  if (std::any_of(jobs_.begin(), jobs_.end(), [&](const Job& j) { return j.name == job.name; })) {
    return fail("같은 이름이 있다: " + job.name);
  }
  jobs_.push_back(job);
  srf_engine::Json out = ok();
  out["job"] = job_json(job);
  return out;
}

srf_engine::Json Scheduler::update(const srf_engine::Json& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string name = request["name"].as_string();
  auto it = std::find_if(jobs_.begin(), jobs_.end(), [&](const Job& j) { return j.name == name; });
  if (it == jobs_.end()) return fail("없는 작업: " + name);
  Job job = *it;
  if (request.contains("cron")) {
    std::string error;
    if (!Cron::parse(request["cron"].as_string(), error)) return fail("cron: " + error);
    job.cron = request["cron"].as_string();
  }
  if (request.contains("goal")) job.goal = request["goal"].as_string();
  if (request.contains("action")) job.action = request["action"].as_string();
  if (request.contains("enabled")) job.enabled = request["enabled"].as_bool();
  if (request.contains("timeout")) job.timeout = request["timeout"].as_double(job.timeout);
  if (job.goal.empty()) return fail("goal 이 없다");
  *it = job;
  srf_engine::Json out = ok();
  out["job"] = job_json(job);
  return out;
}

srf_engine::Json Scheduler::remove(const srf_engine::Json& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string name = request["name"].as_string();
  auto it = std::find_if(jobs_.begin(), jobs_.end(), [&](const Job& j) { return j.name == name; });
  if (it == jobs_.end()) return fail("없는 작업: " + name);
  if (auto run = running_.find(name); run != running_.end()) {
    if (run->second.handle) (void)run->second.handle->cancel();
    finish(run->second, "cancelled", std::time(nullptr));
    running_.erase(run);
  }
  jobs_.erase(it);
  return ok();
}

srf_engine::Json Scheduler::list() const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json out = ok();
  out["now"] = local_minute(std::time(nullptr));
  out["jobs"] = srf_engine::Json::array();
  for (const auto& job : jobs_) out["jobs"].push(job_json(job));
  out["running"] = srf_engine::Json::array();
  for (const auto& [name, run] : running_) out["running"].push(run_json(run));
  return out;
}

srf_engine::Json Scheduler::history(const srf_engine::Json& request) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string name = request["name"].as_string();
  const auto limit = static_cast<std::size_t>(std::max<std::int64_t>(1, request["limit"].as_int(20)));
  srf_engine::Json out = ok();
  out["runs"] = srf_engine::Json::array();
  for (const auto& [job, run] : running_) {
    if (name.empty() || job == name) out["runs"].push(run_json(run));
  }
  for (const auto& run : history_) {
    if (out["runs"].as_array().size() >= limit) break;
    if (name.empty() || run.job == name) out["runs"].push(run_json(run));
  }
  return out;
}

srf_engine::Json Scheduler::run_now(const srf_engine::Json& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string name = request["name"].as_string();
  auto it = std::find_if(jobs_.begin(), jobs_.end(), [&](const Job& j) { return j.name == name; });
  if (it == jobs_.end()) return fail("없는 작업: " + name);
  if (running_.count(name) != 0) return fail("이미 돌고 있다: " + name);
  return start(*it, "manual", std::time(nullptr));
}

srf_engine::Json Scheduler::cancel(const srf_engine::Json& request) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string name = request["name"].as_string();
  auto it = running_.find(name);
  if (it == running_.end()) return fail("돌고 있지 않다: " + name);
  if (it->second.handle) (void)it->second.handle->cancel();
  // 결과(cancelled)는 tick 이 받는다. 서버가 응답이 없을 수도 있으니 여기서 끝낸다.
  finish(it->second, "cancelled", std::time(nullptr));
  running_.erase(it);
  return ok();
}

// 잠금 안에서
srf_engine::Json Scheduler::start(Job& job, const std::string& trigger, std::time_t now) {
  Run run;
  run.id = next_run_++;
  run.job = job.name;
  run.trigger = trigger;
  run.started = now;
  run.state = "running";
  try {
    const std::string name = job.name;
    run.handle = client(job.action).send_goal(msgs::String{job.goal}, [this, name](const msgs::String& feedback) {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = running_.find(name);
      if (it == running_.end()) return;
      it->second.feedback = feedback.data;
      const srf_engine::Json progress = srf_engine::Json::parse(feedback.data).value_or(srf_engine::Json());
      const std::string stage = progress["stage"].as_string();
      if (!stage.empty() && stage != it->second.last_stage) {  // 진행 단계가 바뀔 때만 (피드백은 수십 Hz 일 수 있다)
        it->second.last_stage = stage;
        srf_engine::Json line = srf_engine::Json::object();
        line["run_id"] = static_cast<std::int64_t>(it->second.id);
        line["stage"] = stage;
        line["feedback"] = progress;
        append_log(name, "progress", line);
      }
    });
  } catch (const std::exception& error) {
    run.result = std::string("action 없음: ") + error.what();
    finish(run, "failed", now);
    return fail(run.result);
  }
  if (!run.handle->accepted()) {
    run.result = job.action + " 가 goal 을 받지 않았다";
    finish(run, "failed", now);
    return fail(run.result);
  }
  srf_engine::Json started = srf_engine::Json::object();
  started["run_id"] = static_cast<std::int64_t>(run.id);
  started["trigger"] = trigger;
  started["action"] = job.action;
  started["goal"] = job.goal;
  append_log(job.name, "start", started);
  srf_engine::Json out = ok();
  out["run_id"] = static_cast<std::int64_t>(run.id);
  logger().info("Scheduler: %s 시작 (%s) → %s \"%s\"", job.name.c_str(), trigger.c_str(), job.action.c_str(),
                job.goal.c_str());
  running_[job.name] = std::move(run);
  return out;
}

// 잠금 안에서: 기록으로 옮긴다
void Scheduler::finish(Run& run, const std::string& state, std::time_t now) {
  run.state = state;
  run.finished = now;
  run.handle.reset();
  Run done = run;
  srf_engine::Json line = run_json(done);
  line["started_epoch"] = static_cast<std::int64_t>(done.started);
  line["finished_epoch"] = static_cast<std::int64_t>(done.finished);
  append_log(done.job, "end", line);
  history_.push_front(std::move(done));
  while (history_.size() > static_cast<std::size_t>(history_limit_.value())) history_.pop_back();
  logger().info("Scheduler: %s 끝 (%s)", run.job.c_str(), state.c_str());
}

void Scheduler::tick(std::time_t now) {
  bool dirty = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 1) 돌고 있는 회차: 끝났나, 시간 초과인가
    for (auto it = running_.begin(); it != running_.end();) {
      Run& run = it->second;
      const auto job = std::find_if(jobs_.begin(), jobs_.end(), [&](const Job& j) { return j.name == run.job; });
      const double timeout = job != jobs_.end() ? job->timeout : 3600.0;
      if (run.handle && finished_status(run.handle->status())) {
        const auto result = run.handle->result(0.0);
        const auto* data = std::any_cast<msgs::String>(&result.result);
        run.result = data != nullptr ? data->data : std::string{};
        const srf_engine::Json reply = srf_engine::Json::parse(run.result).value_or(srf_engine::Json());
        // 결과가 JSON {"stage":...} 또는 {"ok":...} 면 그걸로 성공·실패를 가른다 (coordinator 는 stage)
        std::string state = result.status == GoalStatus::Succeeded ? "done"
                            : result.status == GoalStatus::Canceled ? "cancelled"
                                                                     : "failed";
        if (state == "done" && reply.is_object()) {
          const std::string stage = reply["stage"].as_string();
          if (stage == "error" || stage == "hold" || (reply.contains("ok") && !reply["ok"].as_bool())) state = "failed";
          if (stage == "cancelled") state = "cancelled";
        }
        finish(run, state, now);
        it = running_.erase(it);
        dirty = true;
      } else if (static_cast<double>(now - run.started) > timeout) {
        if (run.handle) (void)run.handle->cancel();
        run.result = "시간 제한 " + std::to_string(static_cast<int>(timeout)) + " s 초과";
        finish(run, "timeout", now);
        it = running_.erase(it);
        dirty = true;
      } else {
        ++it;
      }
    }
    // 2) 때가 된 작업 (분마다 한 번)
    for (auto& job : jobs_) {
      std::string error;
      const auto cron = Cron::parse(job.cron, error);
      if (!job.enabled || !cron || !cron->matches(now) || job.last_fired / 60 == now / 60) continue;
      job.last_fired = now;
      dirty = true;
      if (running_.count(job.name) != 0) {
        Run skipped;
        skipped.id = next_run_++;
        skipped.job = job.name;
        skipped.trigger = "schedule";
        skipped.started = now;
        skipped.result = "앞 회차가 아직 돌고 있다";
        finish(skipped, "skipped", now);
        continue;
      }
      (void)start(job, "schedule", now);
      if (cron->once()) job.enabled = false;  // @at 은 한 번만
    }
  }
  if (dirty) changed();
}

void Scheduler::changed() {
  srf_engine::Json status = list();
  status["history"] = history(srf_engine::Json::object())["runs"];
  publish<msgs::String>(prefix_ + "status", msgs::String{status.dump()}, QOS_LATCHED);
  if (directory_.value().empty()) return;
  srf_engine::Json saved = srf_engine::Json::object();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    saved["next_run_id"] = static_cast<std::int64_t>(next_run_);
    saved["jobs"] = srf_engine::Json::array();
    for (const auto& job : jobs_) {
      srf_engine::Json j = srf_engine::Json::object();
      j["name"] = job.name;
      j["cron"] = job.cron;
      j["action"] = job.action;
      j["goal"] = job.goal;
      j["enabled"] = job.enabled;
      j["timeout"] = job.timeout;
      j["created"] = local_minute(job.created);
      j["created_epoch"] = static_cast<std::int64_t>(job.created);
      saved["jobs"].push(std::move(j));
    }
  }
  try {
    srf_engine::yaml::save(saved, (std::filesystem::path(directory_.value()) / "schedule.yaml").string(),
                    "srf scheduler 작업 목록 — 추가·수정·삭제하면 바로 저장된다. 회차 기록은 같은 폴더의 <이름>.log");
  } catch (const std::exception& error) {
    logger().warn("Scheduler: 저장 실패: %s", error.what());
  }
}

void Scheduler::append_log(const std::string& job, const std::string& event, const srf_engine::Json& data) const {
  if (directory_.value().empty()) return;
  std::error_code ec;
  std::filesystem::create_directories(directory_.value(), ec);
  std::ofstream file(std::filesystem::path(directory_.value()) / (job + ".log"), std::ios::app);
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tm);
  file << stamp << " " << event << " " << data.dump() << "\n";
}

void Scheduler::load() {
  if (directory_.value().empty()) return;
  const std::filesystem::path dir(directory_.value());
  // 작업 목록
  if (std::filesystem::exists(dir / "schedule.yaml")) {
    try {
      const srf_engine::Json saved = srf_engine::yaml::load((dir / "schedule.yaml").string());
      next_run_ = std::max<std::uint64_t>(next_run_, static_cast<std::uint64_t>(saved["next_run_id"].as_int(1)));
      for (const auto& j : saved["jobs"].as_array()) {
        Job job;
        job.name = j["name"].as_string();
        job.cron = j["cron"].as_string();
        job.action = j["action"].as_string(default_action_.value());
        job.goal = j["goal"].as_string();
        job.enabled = j["enabled"].as_bool(true);
        job.timeout = j["timeout"].as_double(3600.0);
        job.created = static_cast<std::time_t>(j["created_epoch"].as_int(0));
        std::string error;
        if (job.name.empty() || !Cron::parse(job.cron, error)) {
          logger().warn("Scheduler: schedule.yaml 의 작업을 건너뜀 (%s): %s", job.name.c_str(), error.c_str());
          continue;
        }
        jobs_.push_back(std::move(job));
      }
    } catch (const std::exception& error) {
      logger().warn("Scheduler: schedule.yaml 을 못 읽었다 — 비우고 시작: %s", error.what());
    }
  }
  // 회차 기록: 로그의 end 줄들 (지운 작업의 로그도)
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
    if (entry.path().extension() != ".log") continue;
    std::ifstream file(entry.path());
    for (std::string line; std::getline(file, line);) {
      const auto at = line.find(" end ");
      if (at == std::string::npos) continue;
      const auto r = srf_engine::Json::parse(line.substr(at + 5));
      if (!r) continue;
      Run run;
      run.id = static_cast<std::uint64_t>((*r)["run_id"].as_int(0));
      run.job = (*r)["job"].as_string(entry.path().stem().string());
      run.trigger = (*r)["trigger"].as_string();
      run.state = (*r)["state"].as_string();
      run.started = static_cast<std::time_t>((*r)["started_epoch"].as_int(0));
      run.finished = static_cast<std::time_t>((*r)["finished_epoch"].as_int(0));
      run.feedback = (*r)["feedback"].is_string() ? (*r)["feedback"].as_string() : (*r)["feedback"].dump();
      run.result = (*r)["result"].is_string() ? (*r)["result"].as_string() : (*r)["result"].dump();
      next_run_ = std::max(next_run_, run.id + 1);
      history_.push_back(std::move(run));
    }
  }
  // 회차 번호는 생긴 순서대로 늘어난다 → 최근 것이 앞 (시계가 바뀌어도 순서가 같다)
  std::sort(history_.begin(), history_.end(), [](const Run& a, const Run& b) { return a.id > b.id; });
  while (history_.size() > static_cast<std::size_t>(history_limit_.value())) history_.pop_back();
}

}  // namespace srf_engine::nodes
