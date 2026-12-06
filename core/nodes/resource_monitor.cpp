#include "srf/nodes/resource_monitor.hpp"

#include <unistd.h>

#include <cstdlib>
#ifdef __APPLE__
#include <mach/mach.h>
#include <sys/resource.h>
#include <sys/sysctl.h>
#endif

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

#include "srf/msgs.hpp"
#include "srf/qos.hpp"

namespace srf::nodes {

namespace {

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

ResourceMonitor::ResourceMonitor(srf::Context& context, std::string topic, double period)
    : srf::Node(context, "resource_monitor"), topic_(std::move(topic)) {
  char host[256] = {0};
  if (gethostname(host, sizeof(host) - 1) == 0) hostname_ = host;
  timer_ = create_timer(period > 0.0 ? period : 1.0, [this] { sample(); });
}

void ResourceMonitor::sample() {
  const auto now_time = std::chrono::steady_clock::now();
  const auto cpu = read_cpu_times();
  const std::uint64_t ticks = process_ticks();
  const bool have_previous = !last_cpu_.empty() && last_cpu_.size() == cpu.size();
  const double wall = std::chrono::duration<double>(now_time - last_time_).count();

  srf::msgs::DiagnosticStatus status;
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
  srf::msgs::DiagnosticArray array;
  array.header = srf::msgs::Header{now(), "resources"};
  array.status.push_back(std::move(status));
  publish<srf::msgs::DiagnosticArray>(topic_, std::move(array), srf::QOS_DEFAULT);
}

}  // namespace srf::nodes
