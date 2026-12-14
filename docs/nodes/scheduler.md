# scheduler — have the robot do work at set times (cron)

> **Summary**: Like crontab, **sends a goal to a String action** at times such as "every day at 9", "every 30 minutes on weekdays", or "once at 2026-12-01 14:00" (e.g. "sort the recycling"). Because it uses an action, it receives progress, results, and cancellation directly and keeps them as run records; it saves the job list (`schedule.yaml`) and the run logs (`<name>.log`) to files so everything carries over across restarts.

## When to use

- When you want the robot to do recurring work (patrol, cleaning, recycling, charging) **at set times without a human**.
- When you want an LLM or web UI to register, update, delete, and list "do X every day at 9" — every service takes JSON strings, so it's easy to hook up.
- When you need **execution history**, such as "how many times did it fail last week?".

## Flow diagram

```mermaid
flowchart LR
    UI["LLM · web · other nodes"] -- "scheduler/add · update · remove<br/>list · history · run · cancel<br/>(String JSON)" --> S[scheduler]
    S -- "goal (String)<br/>action = the job's action<br/>(default coordinator/task)" --> A[task action server]
    A -- "feedback · result" --> S
    S -- "scheduler/status<br/>(String JSON, latched)" --> UI
    S <--> F[("directory/<br/>schedule.yaml<br/>job_name.log")]
```

States of a single run:

```mermaid
stateDiagram-v2
    [*] --> running: time is due (schedule) / run service (manual)
    [*] --> skipped: time is due but the job's previous run is still running
    [*] --> failed: no action server / goal rejected
    running --> done: Succeeded (unless the result JSON indicates failure)
    running --> failed: Aborted·Rejected, or result stage error·hold, ok=false
    running --> cancelled: Canceled, result stage=cancelled, cancel·remove service
    running --> timeout: exceeded timeout seconds (goal canceled)
    done --> [*]
    failed --> [*]
    cancelled --> [*]
    timeout --> [*]
    skipped --> [*]
```

One 1-second tick:

```mermaid
flowchart TD
    T["tick(current wall clock)"] --> R[for each running run]
    R --> R1{has the action finished?}
    R1 -- yes --> R2[decide done/failed/cancelled from the result and record it]
    R1 -- no --> R3{"exceeded timeout seconds?"}
    R3 -- yes --> R4[cancel goal · record as timeout]
    R --> J[for each enabled job]
    J --> J1{"does cron match this minute<br/>and hasn't fired yet this minute?"}
    J1 -- yes --> J2{is the previous run still going?}
    J2 -- yes --> SK[record skipped]
    J2 -- no --> ST["send goal · start log<br/>disable the job if @at"]
    R2 & R4 & SK & ST --> C["if anything changed, publish status + save schedule.yaml"]
```

## How it works

### 1. cron syntax

Local time, **minute resolution**.

```
┌ minute       (0-59)
│ ┌ hour       (0-23)
│ │ ┌ day      (1-31)
│ │ │ ┌ month  (1-12)
│ │ │ │ ┌ weekday (0-7, 0 and 7 = Sunday)
* * * * *
```

| Field syntax | Meaning | Example |
|---|---|---|
| `*` | all | `* * * * *` every minute |
| `5` | that value | `0 9 * * *` every day at 09:00 |
| `1-5` | range | `0 9 * * 1-5` weekdays at 09:00 |
| `*/15` | step | `*/15 * * * *` every 15 minutes |
| `1-30/5` | step within a range | `1-30/5 * * * *` minutes 1, 6, 11, … 26 |
| `5/15` | step from that value to the end | `5/15 * * * *` minutes 5, 20, 35, 50 |
| `1,15,30` | list | `0 12 1,15 * *` noon on the 1st and 15th |

- **If neither day nor weekday is `*`**, it runs when "either one matches", as in crontab. If one is `*`, only the other is checked.
- Aliases: `@hourly` (`0 * * * *`), `@daily`·`@midnight` (`0 0 * * *`), `@weekly` (`0 0 * * 0`), `@monthly` (`0 0 1 * *`), `@yearly`·`@annually` (`0 0 1 1 *`).
- **Once only**: `@at YYYY-MM-DD HH:MM` — fires once in that minute, then sets the job to `enabled=false`.
- If there aren't exactly 5 fields or a value is out of range, `add`/`update` rejects it with a `"cron: …"` error.
- `next_run` is searched from the next minute up to one year ahead (empty string if none).

### 2. Jobs and runs

- **Job** = `{name, cron, action, goal, enabled, timeout}`.
  - `name`: becomes the log file name, so **letters, digits, `_`, and `-` only** (`[A-Za-z0-9_-]`).
  - `action`: the action to send the goal to (default: the `default_action` parameter = `coordinator/task`). The action type must use **`std_msgs/String` for Goal, Feedback, and Result**.
  - `goal`: the string to send (rejected if empty). Usually a natural-language command or JSON.
  - `timeout`: seconds, default 3600.
- **Run** = one execution: `run_id` (ever-increasing number), `job`, `trigger` (`schedule`|`manual`), `state`, `started`, `finished`, `seconds`, `feedback` (latest progress), `result`.
- A given job runs **only one at a time**. If the time comes while the previous run is still going, the new run is recorded as `skipped` immediately. Forcing a run with the `run` service while one is running is an error.
- Result evaluation: even if the action status is `Succeeded`, a result that is a JSON object with `stage` set to `error` or `hold`, or with `ok` set to `false`, counts as `failed`, and `stage` = `cancelled` counts as `cancelled` (matching how the coordinator reports results via `stage`).

### 3. Persistence — the `directory` parameter

If empty, nothing is saved. If set:

```
<directory>/
├── schedule.yaml      ← job list (written immediately on every change: add, update, delete, @at disable, …)
├── morning_patrol.log ← per-job run log (appended)
└── recycle.log
```

`schedule.yaml` (temporary file → rename, via [`srf_engine::yaml::save`](../README.md#srfutil-helpers)):

```yaml
# srf scheduler 작업 목록 — 추가·수정·삭제하면 바로 저장된다. 회차 기록은 같은 폴더의 <이름>.log
next_run_id: 13
jobs:
  - name: "recycle"
    cron: "0 9 * * *"
    action: "coordinator/task"
    goal: "sort the recycling"
    enabled: true
    timeout: 3600
    created: "2026-11-29 10:00"
    created_epoch: 1795928400
```

The first line is the header comment the node writes (in Korean: "srf scheduler job list — saved immediately on add, update, or delete. Run records are in `<name>.log` in the same folder").

`<name>.log` — one line = `"YYYY-MM-DD HH:MM:SS <event> <json>"`:

| Event | When | Contents |
|---|---|---|
| `start` | When the goal is sent | `run_id`, `trigger`, `action`, `goal` |
| `progress` | **Only when** the feedback JSON's `stage` **changes** (feedback can be tens of Hz) | `run_id`, `stage`, `feedback` |
| `end` | When the run ends (including `skipped`, `failed`, `timeout`) | The full run + `started_epoch`, `finished_epoch` |

```
2026-11-29 09:00:00 start {"run_id":12,"trigger":"schedule","action":"coordinator/task","goal":"sort the recycling"}
2026-11-29 09:00:04 progress {"run_id":12,"stage":"navigating","feedback":{"stage":"navigating"}}
2026-11-29 09:07:31 end {"run_id":12,"job":"recycle","trigger":"schedule","state":"done",...}
```

**On restart**: reads the jobs from `schedule.yaml` (jobs with invalid cron are skipped with a warning) and reads the `end` lines from every `.log` in the folder to **restore history** — logs of deleted jobs are included if they still exist. Higher `run_id`s (most recent) come first, and only `history_limit` entries are kept.

### 4. Status topic

Publishes the `list` result + `history` (latest 20) as JSON on `<node_name>/status` (latched) whenever anything changes.

## Interface

### Services (all `std_msgs/String` JSON → `std_msgs/String` JSON)

On success `{"ok": true, …}`, on failure `{"ok": false, "error": "…"}`.

| Service | Request | Response (on success) |
|---|---|---|
| `<node_name>/add` | `{"name","cron","goal","action"?,"enabled"?,"timeout"?}` | `{"job": {...}}` |
| `<node_name>/update` | `{"name", fields to change: "cron"·"goal"·"action"·"enabled"·"timeout"}` | `{"job": {...}}` |
| `<node_name>/remove` | `{"name"}` (cancels first if running, then deletes; the log remains) | `{}` |
| `<node_name>/list` | `{}` | `{"now", "jobs": [...], "running": [runs...]}` |
| `<node_name>/history` | `{"name"?, "limit"? (default 20)}` | `{"runs": [...]}` (running ones first, then most recent first) |
| `<node_name>/run` | `{"name"}` force-run now | `{"run_id"}` |
| `<node_name>/cancel` | `{"name"}` cancel the running run | `{}` |

Job JSON: `name, cron, action, goal, enabled, timeout, created, next_run, running, last_state?, last_run?`.

### Topics

| Direction | Name | Type | QoS |
|---|---|---|---|
| Out | `<node_name>/status` | `std_msgs/String` (JSON) | `QOS_LATCHED` |

### Actions called

An `ActionClient<String, String, String>` named by each job's `action`.

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `directory` | string | `""` | | Save folder (`""` = don't save; read at construction) |
| `default_action` | string | `"coordinator/task"` | | Action used when `action` is not given |
| `history_limit` | int | `200` | > 0 | Number of runs kept in memory |
| `tick_period` | double | `1.0` | ≥ 0 | Tick period (s). `0` means no timer — tests call `tick(t)` directly |

## Example

```cpp
#include "srf_engine/nodes/scheduler/scheduler.hpp"

nodes.push_back(std::make_unique<srf_engine::nodes::Scheduler>(
    context, "scheduler",
    std::map<std::string, srf_engine::ParamValue>{{"directory", std::string("artifacts/schedule")}}));
```

Registering from another node:

```cpp
const auto reply = call_service<srf_engine::msgs::String, srf_engine::msgs::String>(
    "scheduler/add",
    srf_engine::msgs::String{R"({"name":"recycle","cron":"0 9 * * 1-5","goal":"sort the recycling","timeout":1800})"});
auto json = srf_engine::Json::parse(reply.data).value_or(srf_engine::Json());
if (!json["ok"].as_bool()) logger().warn("add failed: %s", json["error"].as_string().c_str());
```

Directly in the same process: `scheduler.call("list", srf_engine::Json::object())`.

Example of the receiving side (task action server):

```cpp
srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> task(
    context, "coordinator/task", [](auto& handle) {
      handle.publish_feedback(srf_engine::msgs::String{R"({"stage":"navigating"})"});
      // ... do the work, check handle.is_cancel_requested() ...
      return srf_engine::msgs::String{R"({"stage":"done"})"};
    });
```

## Differences from ROS 2

- ROS 2 has no standard scheduler node (people usually call `ros2 action send_goal` from OS `cron`). SRF manages action results, progress, cancellation, time limits, skips, and history inside a node.

## Caveats and limitations

- Times are the **local wall clock** (`std::time`). They are independent of simulation time (`Context::now()`) and follow the computer's time zone and clock.
- Ticks run every second, so a job fires on the first tick of its minute (up to about 1 s late). Times missed while the program was off are not run later.
- "Already fired this minute" (`last_fired`) is not saved to file, so restarting within the same minute can fire once more.
- `cancel` and `remove` record `cancelled` immediately without waiting for the action server's response. Whether the server actually stopped is up to the server.
- `goal` is saved to the file verbatim, so don't put secrets in it.

## Related docs

- [Engine guide: actions](../README.md#actions) — Goal/Feedback/Result, cancellation, result timeout
- [map_catalog](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/map_catalog.md) — another node with the same file persistence approach

## Source locations

- [`include/srf_engine/nodes/scheduler/scheduler.hpp`](../../include/srf_engine/nodes/scheduler/scheduler.hpp)
- [`src/nodes/scheduler/scheduler.cpp`](../../src/nodes/scheduler/scheduler.cpp)
- [`include/srf_engine/nodes/scheduler/cron.hpp`](../../include/srf_engine/nodes/scheduler/cron.hpp) · [`cron.cpp`](../../src/nodes/scheduler/cron.cpp)
- Tests: [`tests/test_scheduler.cpp`](../../tests/test_scheduler.cpp)
