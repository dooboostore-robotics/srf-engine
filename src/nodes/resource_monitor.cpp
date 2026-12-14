#include "srf_engine/nodes/resource_monitor.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#ifdef __APPLE__
#include <mach/mach.h>
#include <sys/resource.h>
#include <sys/sysctl.h>
#include <util.h>
#else
#include <pty.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/json.hpp"

extern char** environ;

namespace srf_engine::nodes {

namespace {

constexpr int kMaxTerminals = 8;
constexpr std::size_t kTerminalRead = 64 * 1024;  // 한 번 (40 ms) 에 읽는 최대 — 남으면 다음 번에
// 메시지 하나에 담는 출력. 선 위 문자열은 65535 바이트까지라 (rpc_codec Writer::str) JSON 이스케이프 (최악 6 배) 를 쳐도 넘지 않게
constexpr std::size_t kTerminalChunk = 8 * 1024;
constexpr std::size_t kReplyMax = 60000;

// 끝에 잘린 UTF-8 글자의 바이트 수 (0 = 온전). 웹은 문자열을 UTF-8 로 풀기 때문에 글자 중간에서 자르지 않는다
std::size_t utf8_incomplete_tail(const std::string& text) {
  for (std::size_t back = 1; back <= 3 && back <= text.size(); ++back) {
    const auto c = static_cast<unsigned char>(text[text.size() - back]);
    if ((c & 0xC0) == 0x80) continue;  // 이어지는 바이트
    const std::size_t need = c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : c >= 0xC0 ? 2 : 1;
    return need > back ? back : 0;
  }
  return 0;
}

// fork 뒤 자식에서: 엔진이 막아 둔 시그널 · 무시하는 SIGPIPE 를 셸에 물려주지 않는다 (exec 를 건너 이어지므로)
void reset_child_signals() {
  sigset_t none;
  sigemptyset(&none);
  sigprocmask(SIG_SETMASK, &none, nullptr);
  signal(SIGPIPE, SIG_DFL);
}

// fork 뒤 자식에서: 엔진의 소켓 · 파일 (CLOEXEC 아닌 것) 을 셸에 물려주지 않는다 — 물려주면 엔진을 다시 켤 때 포트가 아직 잡혀 있다
void close_inherited_fds() {
#ifdef SYS_close_range
  if (syscall(SYS_close_range, 3U, ~0U, 0U) == 0) return;
#endif
  for (int fd = 3; fd < 4096; ++fd) close(fd);
}

int exit_code_of(int status) {
  if (WIFEXITED(status)) return WEXITSTATUS(status);
  if (WIFSIGNALED(status)) return 128 + WTERMSIG(status);
  return -1;
}

msgs::String reply_error(const std::string& error) {
  Json reply = Json::object();
  reply["ok"] = false;
  reply["error"] = error;
  return msgs::String{reply.dump()};
}

constexpr int kGpuEvery = 5;  // nvidia-smi 는 프로세스를 띄우므로 샘플 5번에 한 번

std::string read_file(const char* path) {
  std::ifstream in(path);
  std::ostringstream out;
  out << in.rdbuf();
  return out.str();
}

std::string fixed(double value, int digits = 1) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

// 센서 온도 중 가장 높은 것 (°C). 없으면 -1.
double max_temperature() {
  double best = -1;
  for (int zone = 0; zone < 16; ++zone) {
    const std::string text = read_file(("/sys/class/thermal/thermal_zone" + std::to_string(zone) + "/temp").c_str());
    if (!text.empty()) best = std::max(best, std::atof(text.c_str()) / 1000.0);
  }
  return best;
}

// /proc/self/stat 의 utime + stime (jiffies). comm 에 공백이 있을 수 있어 마지막 ')' 뒤부터 센다. macOS 는 getrusage 를 같은 단위로
std::uint64_t process_ticks() {
#ifdef __APPLE__
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) return 0;
  const double seconds = static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
                         static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) / 1e6;
  return static_cast<std::uint64_t>(seconds * static_cast<double>(sysconf(_SC_CLK_TCK)));
#endif
  const std::string text = read_file("/proc/self/stat");
  const auto close = text.rfind(')');
  if (close == std::string::npos) return 0;
  std::istringstream in(text.substr(close + 2));
  std::string field;
  std::uint64_t utime = 0, stime = 0;
  for (int index = 3; in >> field; ++index) {  // close 뒤 첫 필드가 3번(state)
    if (index == 14) utime = std::strtoull(field.c_str(), nullptr, 10);
    if (index == 15) stime = std::strtoull(field.c_str(), nullptr, 10);
  }
  return utime + stime;
}

double process_rss_mb() {
#ifdef __APPLE__
  mach_task_basic_info_data_t info{};
  mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
  if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO, reinterpret_cast<task_info_t>(&info), &count) != KERN_SUCCESS) return 0.0;
  return static_cast<double>(info.resident_size) / (1024.0 * 1024.0);
#endif
  std::istringstream in(read_file("/proc/self/statm"));
  std::uint64_t pages = 0, resident = 0;
  in >> pages >> resident;
  return static_cast<double>(resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
}

// [0] = 전체, [1..] = 코어 (틱). Linux 는 /proc/stat, macOS 는 host_processor_info
std::vector<CpuTimes> read_cpu_times() {
#ifdef __APPLE__
  natural_t cores = 0;
  processor_info_array_t info = nullptr;
  mach_msg_type_number_t count = 0;
  if (host_processor_info(mach_host_self(), PROCESSOR_CPU_LOAD_INFO, &cores, &info, &count) != KERN_SUCCESS) return {};
  std::vector<CpuTimes> out(cores + 1);
  for (natural_t i = 0; i < cores; ++i) {
    const auto* t = reinterpret_cast<const processor_cpu_load_info*>(info) + i;
    const std::uint64_t busy = t->cpu_ticks[CPU_STATE_USER] + t->cpu_ticks[CPU_STATE_SYSTEM] + t->cpu_ticks[CPU_STATE_NICE];
    out[i + 1] = {busy, busy + t->cpu_ticks[CPU_STATE_IDLE]};
    out[0].busy += out[i + 1].busy;
    out[0].total += out[i + 1].total;
  }
  vm_deallocate(mach_task_self(), reinterpret_cast<vm_address_t>(info), count * sizeof(integer_t));
  return out;
#else
  return parse_proc_stat(read_file("/proc/stat"));
#endif
}

// Linux 는 /proc/meminfo, macOS 는 vm_statistics64 (Activity Monitor 의 "사용 중" = 앱 + wired + 압축) · vm.swapusage
MemInfo read_mem_info() {
#ifdef __APPLE__
  MemInfo mem;
  std::uint64_t total = 0;
  std::size_t size = sizeof(total);
  if (sysctlbyname("hw.memsize", &total, &size, nullptr, 0) != 0) return mem;
  vm_statistics64_data_t vm{};
  mach_msg_type_number_t count = HOST_VM_INFO64_COUNT;
  if (host_statistics64(mach_host_self(), HOST_VM_INFO64, reinterpret_cast<host_info64_t>(&vm), &count) != KERN_SUCCESS) return mem;
  const double page = static_cast<double>(sysconf(_SC_PAGESIZE));
  const double used = (static_cast<double>(vm.internal_page_count) - static_cast<double>(vm.purgeable_count) +
                       static_cast<double>(vm.wire_count) + static_cast<double>(vm.compressor_page_count)) * page;
  mem.total_mb = static_cast<double>(total) / (1024.0 * 1024.0);
  mem.available_mb = mem.total_mb - used / (1024.0 * 1024.0);
  xsw_usage swap{};
  size = sizeof(swap);
  if (sysctlbyname("vm.swapusage", &swap, &size, nullptr, 0) == 0) {
    mem.swap_total_mb = static_cast<double>(swap.xsu_total) / (1024.0 * 1024.0);
    mem.swap_free_mb = static_cast<double>(swap.xsu_avail) / (1024.0 * 1024.0);
  }
  return mem;
#else
  return parse_meminfo(read_file("/proc/meminfo"));
#endif
}

}  // namespace

std::vector<CpuTimes> parse_proc_stat(const std::string& text) {
  std::vector<CpuTimes> out;
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    if (line.rfind("cpu", 0) != 0) break;  // cpu 줄들은 파일 맨 앞에 붙어 있다
    std::istringstream in(line);
    std::string label;
    in >> label;
    std::uint64_t v[8] = {0, 0, 0, 0, 0, 0, 0, 0};  // user nice system idle iowait irq softirq steal
    for (auto& value : v) in >> value;
    CpuTimes times;
    for (const auto value : v) times.total += value;
    times.busy = times.total - v[3] - v[4];
    out.push_back(times);
  }
  return out;
}

double cpu_percent(const CpuTimes& before, const CpuTimes& after) {
  if (after.total <= before.total) return 0.0;
  const double busy = static_cast<double>(after.busy - std::min(after.busy, before.busy));
  return std::clamp(100.0 * busy / static_cast<double>(after.total - before.total), 0.0, 100.0);
}

MemInfo parse_meminfo(const std::string& text) {
  MemInfo info;
  std::istringstream lines(text);
  std::string key;
  double kb = 0;
  std::string unit;
  while (lines >> key >> kb) {
    std::getline(lines, unit);  // 줄 나머지 (" kB")
    if (key == "MemTotal:") info.total_mb = kb / 1024.0;
    if (key == "MemAvailable:") info.available_mb = kb / 1024.0;
    if (key == "SwapTotal:") info.swap_total_mb = kb / 1024.0;
    if (key == "SwapFree:") info.swap_free_mb = kb / 1024.0;
  }
  return info;
}

std::optional<ResourceSample> parse_resources(const msgs::DiagnosticArray& array) {
  for (const auto& status : array.status) {
    if (status.name != "Resources") continue;
    std::map<std::string, std::string> v;
    for (const auto& kv : status.values) v[kv.key] = kv.value;
    const auto number = [&](const char* key) {
      const auto found = v.find(key);
      return found == v.end() || found->second.empty() ? -1.0 : std::atof(found->second.c_str());
    };
    const auto text = [&](const char* key) {
      const auto found = v.find(key);
      return found == v.end() ? std::string{} : found->second;
    };
    ResourceSample s;
    s.host = status.hardware_id;
    s.message = status.message;
    s.level = status.level;
    s.cpu = number("cpu_percent");
    std::stringstream cores(text("cpu_cores_percent"));
    for (std::string part; std::getline(cores, part, ',');) {
      if (!part.empty()) s.cores.push_back(std::atof(part.c_str()));
    }
    s.process_cpu = number("process_cpu_percent");
    s.process_rss_mb = number("process_rss_mb");
    s.mem_percent = number("mem_percent");
    s.mem_used_mb = number("mem_used_mb");
    s.mem_total_mb = number("mem_total_mb");
    s.swap_used_mb = number("swap_used_mb");
    s.swap_total_mb = number("swap_total_mb");
    s.temperature = number("temperature_c");
    s.load_avg = text("load_avg");
    s.gpu_name = text("gpu_name");
    s.has_gpu = !s.gpu_name.empty();
    s.gpu_percent = number("gpu_percent");
    s.gpu_mem_used_mb = number("gpu_mem_used_mb");
    s.gpu_mem_total_mb = number("gpu_mem_total_mb");
    s.gpu_temperature = number("gpu_temperature_c");
    return s;
  }
  return std::nullopt;
}

CommandResult run_command(const std::string& command, double timeout_s, std::size_t max_bytes) {
  CommandResult result;
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout_s));
  int fds[2];
  if (pipe(fds) != 0) {
    result.output = std::string("pipe: ") + std::strerror(errno);
    return result;
  }
  const pid_t pid = fork();
  if (pid < 0) {
    result.output = std::string("fork: ") + std::strerror(errno);
    close(fds[0]);
    close(fds[1]);
    return result;
  }
  if (pid == 0) {  // 자식: async-signal-safe 만
    setpgid(0, 0);
    reset_child_signals();
    const int null = open("/dev/null", O_RDONLY);
    if (null >= 0) dup2(null, 0);
    dup2(fds[1], 1);
    dup2(fds[1], 2);
    close_inherited_fds();
    execl("/bin/sh", "sh", "-c", command.c_str(), static_cast<char*>(nullptr));
    _exit(127);
  }
  setpgid(pid, pid);  // 자식이 아직 안 했어도 kill(-pid) 가 그룹을 찾게
  close(fds[1]);
  fcntl(fds[0], F_SETFL, fcntl(fds[0], F_GETFL) | O_NONBLOCK);
  const auto drain = [&] {
    char buffer[4096];
    ssize_t count = 0;
    while ((count = read(fds[0], buffer, sizeof(buffer))) > 0) {
      const std::size_t room = max_bytes - std::min(max_bytes, result.output.size());
      result.output.append(buffer, std::min(room, static_cast<std::size_t>(count)));
      if (static_cast<std::size_t>(count) > room) result.truncated = true;  // 넘친 것은 버리며 계속 읽는다 (자식이 쓰다 막히지 않게)
    }
    return count == 0;  // EOF
  };
  int status = 0;
  bool eof = false;
  for (;;) {
    pollfd item{fds[0], POLLIN, 0};
    poll(eof ? nullptr : &item, eof ? 0 : 1, 50);
    if (!eof) eof = drain();
    if (waitpid(pid, &status, WNOHANG) == pid) {
      drain();
      result.exit_code = exit_code_of(status);
      break;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      kill(-pid, SIGKILL);
      waitpid(pid, &status, 0);
      drain();
      result.timed_out = true;
      result.exit_code = exit_code_of(status);
      break;
    }
  }
  close(fds[0]);
  if (result.truncated) result.output.resize(result.output.size() - utf8_incomplete_tail(result.output));
  result.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return result;
}

ResourceMonitor::ResourceMonitor(srf_engine::Context& context, std::string topic, double period, double terminal_idle_s)
    : srf_engine::Node(context, "resource_monitor"), topic_(std::move(topic)) {
  terminal_idle_s_ = declare_parameter<double>("terminal_idle_s", terminal_idle_s, [](const double& v) { return v > 0.0; });
  char host[256] = {0};
  if (gethostname(host, sizeof(host) - 1) == 0) hostname_ = host;
  timer_ = create_timer(period > 0.0 ? period : 1.0, [this] { sample(); });
  create_service<msgs::String, msgs::String>("system/command", [this](const msgs::String& request) {
    const auto json = Json::parse(request.data);
    const std::string command = json && json->is_object() ? (*json)["cmd"].as_string() : "";
    if (command.empty()) return reply_error(R"(요청은 {"cmd":"셸 명령", "timeout_s":30})");
    const double timeout = std::clamp((*json)["timeout_s"].as_double(30.0), 0.1, 3600.0);
    logger().info("system/command: %s", command.c_str());
    const CommandResult result = run_command(command, timeout);
    Json reply = Json::object();
    reply["ok"] = !result.timed_out && result.exit_code == 0;
    reply["exit_code"] = result.exit_code;
    reply["ms"] = std::round(result.ms);
    if (result.timed_out) reply["timed_out"] = true;
    std::string output = result.output;
    bool truncated = result.truncated;
    for (;;) {  // 응답 문자열이 선 위 한계 (65535) 를 넘으면 잘려 JSON 이 깨진다 — 출력을 줄여 맞춘다
      reply["output"] = output;
      if (truncated) reply["truncated"] = true;
      std::string text = reply.dump();
      if (text.size() <= kReplyMax) return msgs::String{std::move(text)};
      output.resize(output.size() * 3 / 4);
      output.resize(output.size() - utf8_incomplete_tail(output));
      truncated = true;
    }
  });
  for (const char* method : {"open", "in", "resize", "close"}) {
    create_service<msgs::String, msgs::String>(std::string("system/terminal/") + method,
                                               [this, method](const msgs::String& request) { return terminal_call(method, request); });
  }
  // 입력은 토픽으로도 받는다 (viz): 서비스는 로봇의 RPC 스레드 하나를 같이 써서 다른 느린 서비스 뒤에 줄을 서고 5 s 에 끊긴다. 토픽은 순서대로, 버리지 않게
  subscribe<msgs::String>("system/terminal/in", [this](const msgs::String& message) { (void)terminal_call("in", message); }, srf_engine::QOS_KEEP_ALL);
  terminal_timer_ = create_timer(0.04, [this] { pump_terminals(); });
}

ResourceMonitor::~ResourceMonitor() {
  std::lock_guard<std::mutex> lock(terminals_mutex_);
  for (auto& [id, terminal] : terminals_) {
    kill(-terminal.pid, SIGKILL);
    close(terminal.fd);
    waitpid(terminal.pid, nullptr, 0);
  }
  terminals_.clear();
}

msgs::String ResourceMonitor::terminal_call(const std::string& method, const msgs::String& request) {
  const auto parsed = Json::parse(request.data);
  if (!parsed || !parsed->is_object()) return reply_error("요청은 JSON 객체");
  const Json& json = *parsed;
  winsize size{};
  size.ws_col = static_cast<unsigned short>(std::clamp<std::int64_t>(json["cols"].as_int(80), 10, 500));
  size.ws_row = static_cast<unsigned short>(std::clamp<std::int64_t>(json["rows"].as_int(24), 4, 200));
  Json reply = Json::object();
  reply["ok"] = true;
  std::lock_guard<std::mutex> lock(terminals_mutex_);
  if (method == "open") {
    if (terminals_.size() >= kMaxTerminals) return reply_error("터미널이 이미 " + std::to_string(kMaxTerminals) + " 개");
    // fork 뒤 자식은 async-signal-safe 만 쓰므로 셸 · 환경은 미리 만든다
    const char* shell_env = std::getenv("SHELL");
    const std::string shell = shell_env != nullptr && access(shell_env, X_OK) == 0 ? shell_env
                              : access("/bin/bash", X_OK) == 0                     ? "/bin/bash"
                                                                                   : "/bin/sh";
    const char* home = std::getenv("HOME");
    std::vector<std::string> env;
    for (char** item = environ; *item != nullptr; ++item) {
      if (std::strncmp(*item, "TERM=", 5) != 0) env.emplace_back(*item);
    }
    env.emplace_back("TERM=xterm-256color");
    std::vector<char*> envp;
    for (auto& item : env) envp.push_back(item.data());
    envp.push_back(nullptr);
    std::string login = "-l";
    char* argv[] = {const_cast<char*>(shell.c_str()), login.data(), nullptr};
    int fd = -1;
    const pid_t pid = forkpty(&fd, nullptr, nullptr, &size);
    if (pid < 0) return reply_error(std::string("forkpty: ") + std::strerror(errno));
    if (pid == 0) {
      reset_child_signals();
      close_inherited_fds();
      if (home != nullptr && chdir(home) != 0) {}
      execve(shell.c_str(), argv, envp.data());
      _exit(127);
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    fcntl(fd, F_SETFD, FD_CLOEXEC);  // 다른 터미널 · 명령의 자식에 새지 않게
    const int id = next_terminal_++;
    terminals_[id] = Terminal{pid, fd, std::chrono::steady_clock::now(), {}, false};
    logger().info("system/terminal: %d 열림 (%s, pid %d)", id, shell.c_str(), static_cast<int>(pid));
    reply["id"] = id;
    return msgs::String{reply.dump()};
  }
  const auto found = terminals_.find(static_cast<int>(json["id"].as_int(-1)));
  if (found == terminals_.end() || found->second.closing) return reply_error("없는 터미널 id");
  Terminal& terminal = found->second;
  terminal.last_input = std::chrono::steady_clock::now();
  if (method == "in") {
    const std::string data = json["data"].as_string();
    std::size_t written = 0;
    for (int tries = 0; written < data.size() && tries < 100; ++tries) {  // 셸이 못 받고 있으면 (EAGAIN) 잠깐씩 기다린다
      const ssize_t count = write(terminal.fd, data.data() + written, data.size() - written);
      if (count > 0) {
        written += static_cast<std::size_t>(count);
      } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
        return reply_error(std::string("write: ") + std::strerror(errno));
      } else {
        usleep(10000);
      }
    }
    reply["written"] = static_cast<std::int64_t>(written);
  } else if (method == "resize") {
    ioctl(terminal.fd, TIOCSWINSZ, &size);
  } else {  // close: 다음 pump 가 죽이고 {id, exit} 를 낸다
    terminal.closing = true;
  }
  return msgs::String{reply.dump()};
}

void ResourceMonitor::pump_terminals() {
  std::vector<msgs::String> out;
  {
    std::lock_guard<std::mutex> lock(terminals_mutex_);
    const auto now_time = std::chrono::steady_clock::now();
    for (auto it = terminals_.begin(); it != terminals_.end();) {
      Terminal& terminal = it->second;
      int status = 0;
      const bool exited = waitpid(terminal.pid, &status, WNOHANG) == terminal.pid;  // 먼저 보고 읽는다 — 끝나기 직전 출력도 남김없이
      char buffer[16384];
      ssize_t count = 0;
      while (terminal.pending.size() < kTerminalRead && (count = read(terminal.fd, buffer, sizeof(buffer))) > 0) {
        terminal.pending.append(buffer, static_cast<std::size_t>(count));
      }
      const std::size_t ready = terminal.pending.size() - utf8_incomplete_tail(terminal.pending);
      for (std::size_t sent = 0; sent < ready;) {
        std::size_t size = std::min(kTerminalChunk, ready - sent);
        if (sent + size < ready) size -= utf8_incomplete_tail(terminal.pending.substr(sent, size));  // 조각도 글자 중간에서 자르지 않는다
        Json message = Json::object();
        message["id"] = it->first;
        message["data"] = terminal.pending.substr(sent, size);
        out.push_back(msgs::String{message.dump()});
        sent += size;
      }
      terminal.pending.erase(0, ready);
      const bool idle = std::chrono::duration<double>(now_time - terminal.last_input).count() > terminal_idle_s_.value();
      if (!exited && !idle && !terminal.closing) {
        ++it;
        continue;
      }
      // Close our side of the pty before waiting: on macOS a dying shell blocks in exit until the pty's unread output
      // drains, so waiting first deadlocks (and stalls every timer and service on this executor) — the destructor does the same.
      close(terminal.fd);
      if (!exited) {
        kill(-terminal.pid, SIGKILL);
        waitpid(terminal.pid, &status, 0);
      }
      Json message = Json::object();
      message["id"] = it->first;
      message["exit"] = exit_code_of(status);
      if (!exited) message["reason"] = terminal.closing ? "close" : "idle";
      out.push_back(msgs::String{message.dump()});
      logger().info("system/terminal: %d 닫힘 (%s)", it->first, exited ? "셸 끝" : terminal.closing ? "close" : "입력 없음");
      it = terminals_.erase(it);
    }
  }
  // 깊게: 선이 잠깐 막혀도 (Wi-Fi · 카메라 영상) 출력 조각을 버리지 않게 (KEEP_LAST 10 이면 오래된 것부터 버린다)
  for (auto& message : out) publish<msgs::String>("system/terminal/out", std::move(message), srf_engine::QoS{200});
}

void ResourceMonitor::sample() {
  const auto now_time = std::chrono::steady_clock::now();
  const auto cpu = read_cpu_times();
  const std::uint64_t ticks = process_ticks();
  const bool have_previous = !last_cpu_.empty() && last_cpu_.size() == cpu.size();
  const double wall = std::chrono::duration<double>(now_time - last_time_).count();

  srf_engine::msgs::DiagnosticStatus status;
  status.name = "Resources";
  status.hardware_id = hostname_;
  double total_cpu = 0, mem_percent = 0;
  if (have_previous && !cpu.empty()) {
    total_cpu = cpu_percent(last_cpu_[0], cpu[0]);
    std::string cores;
    for (std::size_t i = 1; i < cpu.size(); ++i) cores += (i > 1 ? "," : "") + fixed(cpu_percent(last_cpu_[i], cpu[i]), 0);
    status.values.emplace_back("cpu_percent", fixed(total_cpu));
    status.values.emplace_back("cpu_cores_percent", cores);
    // 이 프로세스: top 처럼 코어 하나를 100 으로 (여러 스레드면 100 을 넘는다)
    if (wall > 0.0 && ticks >= last_process_ticks_) {
      const double process = static_cast<double>(ticks - last_process_ticks_) / static_cast<double>(sysconf(_SC_CLK_TCK)) / wall * 100.0;
      status.values.emplace_back("process_cpu_percent", fixed(process));
    }
  }
  last_cpu_ = cpu;
  last_time_ = now_time;
  last_process_ticks_ = ticks;

  const MemInfo mem = read_mem_info();
  const double used = mem.total_mb - mem.available_mb;
  if (mem.total_mb > 0) {
    mem_percent = 100.0 * used / mem.total_mb;
    status.values.emplace_back("mem_percent", fixed(mem_percent));
    status.values.emplace_back("mem_used_mb", fixed(used, 0));
    status.values.emplace_back("mem_total_mb", fixed(mem.total_mb, 0));
  }
  if (mem.swap_total_mb > 0) {
    status.values.emplace_back("swap_used_mb", fixed(mem.swap_total_mb - mem.swap_free_mb, 0));
    status.values.emplace_back("swap_total_mb", fixed(mem.swap_total_mb, 0));
  }
  status.values.emplace_back("process_rss_mb", fixed(process_rss_mb(), 0));
  if (double load[3]; getloadavg(load, 3) == 3) {  // Linux · macOS 둘 다
    status.values.emplace_back("load_avg", fixed(load[0], 2) + " " + fixed(load[1], 2) + " " + fixed(load[2], 2));
  }
  const double temperature = max_temperature();
  if (temperature >= 0) status.values.emplace_back("temperature_c", fixed(temperature));

  if (gpu_available_ && samples_ % kGpuEvery == 0) {
    gpu_values_.clear();
    if (FILE* pipe = popen("nvidia-smi --query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu --format=csv,noheader,nounits 2>/dev/null", "r")) {
      char buffer[256] = {0};
      if (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        std::vector<std::string> parts;
        std::stringstream in(buffer);
        std::string part;
        while (std::getline(in, part, ',')) {
          part.erase(0, part.find_first_not_of(" \t"));
          part.erase(part.find_last_not_of(" \t\r\n") + 1);
          parts.push_back(part);
        }
        if (parts.size() >= 5) {
          gpu_values_ = {{"gpu_name", parts[0]}, {"gpu_percent", parts[1]}, {"gpu_mem_used_mb", parts[2]},
                         {"gpu_mem_total_mb", parts[3]}, {"gpu_temperature_c", parts[4]}};
        }
      }
      pclose(pipe);
    }
    if (gpu_values_.empty()) gpu_available_ = false;
  }
  for (const auto& [key, value] : gpu_values_) status.values.emplace_back(key, value);
  ++samples_;

  const bool hot = temperature >= 80.0;
  status.level = total_cpu >= 90.0 || mem_percent >= 90.0 || hot ? 1 : 0;  // WARN
  status.message = "cpu " + fixed(total_cpu, 0) + "% mem " + fixed(mem_percent, 0) + "%" + (temperature >= 0 ? " " + fixed(temperature, 0) + "C" : "");
  srf_engine::msgs::DiagnosticArray array;
  array.header = srf_engine::msgs::Header{now(), "resources"};
  array.status.push_back(std::move(status));
  publish<srf_engine::msgs::DiagnosticArray>(topic_, std::move(array), srf_engine::QOS_DEFAULT);
}

}  // namespace srf_engine::nodes
