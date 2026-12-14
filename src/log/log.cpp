#include "srf_engine/log/log.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace srf_engine {

std::string_view log_level_name(LogLevel level) {
  switch (level) {
    case LogLevel::Debug:
      return "DEBUG";
    case LogLevel::Info:
      return "INFO";
    case LogLevel::Warn:
      return "WARN";
    case LogLevel::Error:
      return "ERROR";
    case LogLevel::Fatal:
      return "FATAL";
  }
  return "INFO";
}

std::optional<LogLevel> parse_log_level(std::string_view text) {
  std::string upper(text);
  std::transform(upper.begin(), upper.end(), upper.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  if (upper == "DEBUG") {
    return LogLevel::Debug;
  }
  if (upper == "INFO") {
    return LogLevel::Info;
  }
  if (upper == "WARN" || upper == "WARNING") {
    return LogLevel::Warn;
  }
  if (upper == "ERROR") {
    return LogLevel::Error;
  }
  if (upper == "FATAL" || upper == "CRITICAL") {
    return LogLevel::Fatal;
  }
  return std::nullopt;
}

namespace {

// 콘솔 출력 스레드. 프로세스에 하나. 줄을 모아 fwrite 한 번으로 쓴다.
class ConsoleWriter {
 public:
  ConsoleWriter() : thread_([this] { run(); }) {}
  ~ConsoleWriter() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    cv_.notify_one();
    thread_.join();
  }

  void push(std::string line) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (lines_.size() >= kMaxLines) {
        ++dropped_;
        return;
      }
      lines_.push_back(std::move(line));
    }
    cv_.notify_one();
  }

  void write_now(const std::string& line) {
    flush();
    std::fwrite(line.data(), 1, line.size(), stderr);
    std::fflush(stderr);
  }

 private:
  static constexpr std::size_t kMaxLines = 8192;

  void flush() {
    std::deque<std::string> lines;
    std::uint64_t dropped = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      lines.swap(lines_);
      dropped = std::exchange(dropped_, 0);
    }
    std::string out;
    for (auto& line : lines) {
      out += line;
    }
    if (dropped > 0) {
      out += "[WARN] [srf.log]: 콘솔 출력이 밀려 " + std::to_string(dropped) + "줄을 버렸다\n";
    }
    if (!out.empty()) {
      std::fwrite(out.data(), 1, out.size(), stderr);
      std::fflush(stderr);
    }
  }

  void run() {
    for (;;) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return stopping_ || !lines_.empty(); });
        if (stopping_ && lines_.empty()) {
          return;
        }
      }
      flush();
    }
  }

  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::string> lines_;
  std::uint64_t dropped_ = 0;
  bool stopping_ = false;
  std::thread thread_;
};

ConsoleWriter& console() {
  static ConsoleWriter writer;
  return writer;
}

}  // namespace

void write_console(LogLevel level, std::string_view name, std::string_view message) {
  std::string line;
  line.reserve(name.size() + message.size() + 32);
  static const bool with_time = std::getenv("SRF_LOG_TIME") != nullptr;  // 벽시계 시각을 앞에 (다른 프로세스·시뮬레이터 로그와 맞춰 본다)
  if (with_time) {
    const auto now = std::chrono::system_clock::now();
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    localtime_r(&t, &tm);
    char stamp[24];
    std::snprintf(stamp, sizeof stamp, "%02d:%02d:%02d.%03d ", tm.tm_hour, tm.tm_min, tm.tm_sec,
                  static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000));
    line += stamp;
  }
  line += '[';
  line += log_level_name(level);
  line += "] [";
  line += name;
  line += "]: ";
  line += message;
  line += '\n';
  if (level >= LogLevel::Fatal) {
    console().write_now(line);  // 곧 죽을 수 있으니 바로 쓴다
  } else {
    console().push(std::move(line));
  }
}

NodeLogger::NodeLogger(std::string name, Publish publish, Now now, LevelFn level)
    : name_(std::move(name)), publish_(std::move(publish)), now_(std::move(now)), level_(std::move(level)) {}

bool NodeLogger::allow(const std::source_location& location, double seconds) {
  std::string key = location.file_name();
  key += ':';
  key += std::to_string(location.line());
  const double now = now_ ? now_() : 0.0;
  std::lock_guard<std::mutex> lock(throttle_mutex_);
  const auto found = last_logged_.find(key);
  if (found == last_logged_.end()) {
    last_logged_.emplace(std::move(key), now);
    return true;
  }
  if (seconds < 0.0 || now - found->second < seconds) {
    return false;
  }
  found->second = now;
  return true;
}

void NodeLogger::write(LogLevel level, std::string message, const std::source_location& location) {
  if (!enabled_for(level)) {
    return;
  }
  write_console(level, name_, message);
  if (publish_) {
    msgs::Log log;
    log.stamp = now_ ? now_() : 0.0;
    log.level = static_cast<std::int8_t>(level);
    log.name = name_;
    log.msg = std::move(message);
    log.file = location.file_name();
    log.function = location.function_name();
    log.line = location.line();
    publish_(log);
  }
}

}  // namespace srf_engine
