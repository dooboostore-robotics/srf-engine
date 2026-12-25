#pragma once

#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <source_location>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine {

enum class LogLevel : std::int8_t {
  Debug = 10,
  Info = 20,
  Warn = 30,
  Error = 40,
  Fatal = 50,
};

[[nodiscard]] std::string_view log_level_name(LogLevel level);
[[nodiscard]] std::optional<LogLevel> parse_log_level(std::string_view text);

inline constexpr const char* ROSOUT_TOPIC_NAME = "rosout";

// 로그 형식 문자열. 호출한 곳의 위치(파일:줄)를 기본 인자로 잡는다.
// (템플릿 안에서 source_location::current()를 부르면 log.hpp의 위치가 찍힌다.)
struct LogFormat {
  LogFormat(const char* text_value, std::source_location where = std::source_location::current())
      : text(text_value), location(where) {}
  const char* text;
  std::source_location location;
};

namespace detail {
template <class... Args>
std::string format_printf(const char* format, Args&&... args) {
  if constexpr (sizeof...(Args) == 0) {
    return std::string(format ? format : "");
  } else {
    const int size = std::snprintf(nullptr, 0, format, args...);
    if (size <= 0) {
      return std::string(format ? format : "");
    }
    std::string result(static_cast<std::size_t>(size), '\0');
    std::snprintf(result.data(), result.size() + 1, format, args...);
    return result;
  }
}
}  // namespace detail

// 콘솔에 한 줄 쓴다. 별도 스레드가 모아서 쓰므로 부른 스레드(제어 루프)를 막지 않는다.
// 큐가 넘치면 버리고 버린 개수를 다음 줄에 알린다. FATAL은 바로 쓴다.
void write_console(LogLevel level, std::string_view name, std::string_view message);

// 노드 밖(엔진 내부: 실행기, 타이머, 네트워크, TF)의 로그. 노드 로그와 같은 형식으로 콘솔에 쓴다.
//   srf_engine::system_log(srf_engine::LogLevel::Warn, "srf.net", "잘못된 주소: %s", text.c_str());
template <class... Args>
void system_log(LogLevel level, std::string_view name, const char* format, Args&&... args) {
  write_console(level, name, detail::format_printf(i18n::tr(format), std::forward<Args>(args)...));
}

// 노드의 로거: 콘솔 (i18n 의 언어로) 과 rosout 토픽 (늘 원문) 으로 같이 내보낸다. 수준 미만은 어디에도 나가지 않는다.
// 메시지는 printf 형식이다: logger.info("v=%.2f", v). (std::string을 넘길 때는 .c_str()을 쓴다)
//   logger.warn_throttle(1.0, "battery %.1fV", v);   // 같은 자리에서 1초에 한 번만
//   logger.info_once("ready");                        // 같은 자리에서 처음 한 번만
class NodeLogger {
 public:
  using Publish = std::function<void(const msgs::Log&)>;
  using Now = std::function<double()>;
  using LevelFn = std::function<LogLevel()>;

  NodeLogger(std::string name, Publish publish, Now now, LevelFn level);

  template <class... Args>
  void debug(LogFormat format, Args&&... args) {
    log(LogLevel::Debug, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void info(LogFormat format, Args&&... args) {
    log(LogLevel::Info, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void warn(LogFormat format, Args&&... args) {
    log(LogLevel::Warn, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void error(LogFormat format, Args&&... args) {
    log(LogLevel::Error, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void fatal(LogFormat format, Args&&... args) {
    if (enabled_for(LogLevel::Fatal)) put(LogLevel::Fatal, format, args...);
  }

  template <class... Args>
  void debug_throttle(double seconds, LogFormat format, Args&&... args) {
    throttle(LogLevel::Debug, seconds, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void info_throttle(double seconds, LogFormat format, Args&&... args) {
    throttle(LogLevel::Info, seconds, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void warn_throttle(double seconds, LogFormat format, Args&&... args) {
    throttle(LogLevel::Warn, seconds, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void error_throttle(double seconds, LogFormat format, Args&&... args) {
    throttle(LogLevel::Error, seconds, format, std::forward<Args>(args)...);
  }

  template <class... Args>
  void debug_once(LogFormat format, Args&&... args) {
    throttle(LogLevel::Debug, -1.0, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void info_once(LogFormat format, Args&&... args) {
    throttle(LogLevel::Info, -1.0, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void warn_once(LogFormat format, Args&&... args) {
    throttle(LogLevel::Warn, -1.0, format, std::forward<Args>(args)...);
  }
  template <class... Args>
  void error_once(LogFormat format, Args&&... args) {
    throttle(LogLevel::Error, -1.0, format, std::forward<Args>(args)...);
  }

  [[nodiscard]] bool enabled_for(LogLevel level) const { return level >= level_(); }
  [[nodiscard]] const std::string& name() const { return name_; }

 private:
  template <class... Args>
  void log(LogLevel level, const LogFormat& format, Args&&... args) {
    if (enabled_for(level)) {
      put(level, format, args...);
    }
  }

  // seconds < 0이면 한 번만. 같은 호출 위치(파일:줄)마다 따로 센다.
  template <class... Args>
  void throttle(LogLevel level, double seconds, const LogFormat& format, Args&&... args) {
    if (enabled_for(level) && allow(format.location, seconds)) {
      put(level, format, args...);
    }
  }

  template <class... Args>
  void put(LogLevel level, const LogFormat& format, const Args&... args) {
    const char* local = i18n::tr(format.text);
    std::string message = detail::format_printf(format.text, args...);
    write_console(level, name_, local == format.text ? message : detail::format_printf(local, args...));
    publish(level, std::move(message), format.location);
  }

  bool allow(const std::source_location& location, double seconds);
  void publish(LogLevel level, std::string message, const std::source_location& location);

  std::string name_;
  Publish publish_;
  Now now_;
  LevelFn level_;
  std::mutex throttle_mutex_;
  std::unordered_map<std::string, double> last_logged_;  // "파일:줄" → 마지막 시각
};

}  // namespace srf_engine
