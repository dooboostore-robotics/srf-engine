#pragma once

#include <sys/types.h>

#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/timer.hpp"

namespace srf_engine::nodes {

// /proc/stat 의 cpu 줄 하나 (jiffies)
struct CpuTimes {
  std::uint64_t busy = 0;
  std::uint64_t total = 0;
};

struct MemInfo {
  double total_mb = 0;
  double available_mb = 0;
  double swap_total_mb = 0;
  double swap_free_mb = 0;
};

// "cpu  user nice system idle iowait irq softirq steal ..." 줄과 "cpuN ..." 줄들을 읽는다. [0] = 전체, [1..] = 코어.
[[nodiscard]] std::vector<CpuTimes> parse_proc_stat(const std::string& text);
// 두 시점 사이의 사용률 % (total 이 늘지 않았으면 0)
[[nodiscard]] double cpu_percent(const CpuTimes& before, const CpuTimes& after);
[[nodiscard]] MemInfo parse_meminfo(const std::string& text);

// diagnostics 의 "Resources" 항목을 읽은 값. 노드가 내는 키를 viz(web 은 JS 로 따로, TUI · Qt 는 이것)가 같이 쓴다.
// 없는 값은 음수(또는 빈 문자열)다. 퍼센트는 0~100, 메모리는 MB, 온도는 °C.
struct ResourceSample {
  std::string host;
  std::string message;
  int level = 0;  // 0 OK, 1 WARN, 2 ERROR, 3 STALE
  double cpu = -1;
  std::vector<double> cores;
  double process_cpu = -1;  // 코어 1개 = 100 (스레드가 여럿이면 100 을 넘는다)
  double process_rss_mb = -1;
  double mem_percent = -1, mem_used_mb = -1, mem_total_mb = -1;
  double swap_used_mb = -1, swap_total_mb = -1;
  double temperature = -1;
  std::string load_avg;
  bool has_gpu = false;
  std::string gpu_name;
  double gpu_percent = -1, gpu_mem_used_mb = -1, gpu_mem_total_mb = -1, gpu_temperature = -1;
};
// DiagnosticArray 안의 "Resources" 항목. 없으면 nullopt.
[[nodiscard]] std::optional<ResourceSample> parse_resources(const msgs::DiagnosticArray& array);

// 셸 명령 한 번의 결과 (system/command 서비스)
struct CommandResult {
  int exit_code = -1;  // 시그널로 끝나면 128 + 시그널
  std::string output;  // stdout + stderr 앞 max_bytes
  bool timed_out = false;
  bool truncated = false;
  double ms = 0;
};
// /bin/sh -c command. timeout_s 를 넘으면 프로세스 그룹째 SIGKILL. sh 가 끝나면 뒤로 돌린 자식 (… &) 이 출력을 쥐고 있어도 기다리지 않는다.
[[nodiscard]] CommandResult run_command(const std::string& command, double timeout_s, std::size_t max_bytes = 64 * 1024);

// 이 장비(그리고 이 프로세스)의 CPU · RAM · swap · 온도 · load · (NVIDIA 가 있으면) GPU 를 주기적으로 diagnostics 로 낸다.
// Linux 는 /proc · /sys, macOS 는 mach · sysctl 로 읽는다 (macOS 온도는 비공개 API 라 비어 나온다). 장비 하나에 상태 하나("Resources"). 센서·로봇 상태가 같은 diagnostics 토픽에 내는 것과 같은 방식이라 viz 는 그대로 보여 준다.
// 이 장비에 명령을 내리는 서비스도 둔다 (인증은 연결 토큰 --token / SRF_TOKEN 뿐 — 붙을 수 있으면 셸을 쓸 수 있다):
//   system/command {cmd, timeout_s=30} → {ok, exit_code, output(앞 64 KB), ms, timed_out?, truncated?}
//   system/terminal/open {cols, rows} → {ok, id}  PTY 셸 ($SHELL -l, 작업 폴더 $HOME)
//   system/terminal/in {id, data} · resize {id, cols, rows} · close {id}. 입력은 토픽 system/terminal/in ({id, data}, 응답 없음) 으로도 — viz 는 이쪽
//   (문자열은 선 위에서 65535 바이트까지라 응답 · 출력 조각은 그 안으로 자른다)
//   토픽 system/terminal/out: {id, data} (40 ms 마다 모아서) · 셸이 끝나면 {id, exit, reason?}. terminal_idle_s 동안 입력이 없으면 닫는다 (파라미터 terminal_idle_s — 실행 중에도 바꾼다).
class ResourceMonitor final : public srf_engine::Node {
 public:
  ResourceMonitor(srf_engine::Context& context, std::string topic = "diagnostics", double period = 1.0, double terminal_idle_s = 600.0);
  ~ResourceMonitor();

 private:
  struct Terminal {
    pid_t pid = -1;
    int fd = -1;  // PTY master (non-blocking)
    std::chrono::steady_clock::time_point last_input;
    std::string pending;  // 끝이 잘린 UTF-8 글자 — 다음 읽기와 이어 보낸다
    bool closing = false;
  };
  void sample();
  msgs::String terminal_call(const std::string& method, const msgs::String& request);
  void pump_terminals();

  std::string topic_;
  std::string hostname_;
  srf_engine::Timer timer_;
  std::vector<CpuTimes> last_cpu_;
  std::chrono::steady_clock::time_point last_time_{};
  std::uint64_t last_process_ticks_ = 0;
  std::uint64_t samples_ = 0;
  bool gpu_available_ = true;  // shortcut: nvidia-smi 가 한 번 실패하면 다시 시도하지 않는다 (GPU 를 나중에 꽂는 경우는 재시작)
  std::vector<std::pair<std::string, std::string>> gpu_values_;
  srf_engine::Parameter<double> terminal_idle_s_;  // parameter terminal_idle_s (constructor value is the default)
  std::mutex terminals_mutex_;
  std::map<int, Terminal> terminals_;
  int next_terminal_ = 1;
  srf_engine::Timer terminal_timer_;
};

}  // namespace srf_engine::nodes
