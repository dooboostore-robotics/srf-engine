#include "srf_engine/nodes/scheduler/cron.hpp"

#include <cstdio>
#include <sstream>
#include <vector>

#include "srf_engine/util/strings.hpp"

namespace srf_engine::nodes {
namespace {

std::tm local(std::time_t t) {
  std::tm out{};
  localtime_r(&t, &out);
  return out;
}

// 한 칸 "1-5/2,10" → bits[lo..hi]
template <std::size_t N>
bool field(const std::string& text, int lo, int hi, std::bitset<N>& bits, bool& any, std::string& error) {
  any = text == "*";
  for (const auto& part : srf_engine::strings::split(text, ',')) {
    std::string range = part;
    int step = 1;
    if (const auto slash = part.find('/'); slash != std::string::npos) {
      range = part.substr(0, slash);
      const auto s = srf_engine::strings::to_int(part.substr(slash + 1));
      if (!s || *s <= 0) {
        error = "잘못된 간격: " + part;
        return false;
      }
      step = static_cast<int>(*s);
    }
    int a = lo, b = hi;
    if (range != "*") {
      const auto dash = range.find('-');
      const auto first = srf_engine::strings::to_int(range.substr(0, dash));
      const auto last = dash == std::string::npos ? first : srf_engine::strings::to_int(range.substr(dash + 1));
      if (!first || !last) {
        error = "숫자가 아니다: " + part;
        return false;
      }
      a = static_cast<int>(*first);
      b = static_cast<int>(*last);
      if (dash == std::string::npos && part.find('/') != std::string::npos) b = hi;  // "5/15" = 5부터 끝까지 15 간격
    }
    if (a < lo || b > hi || a > b) {
      error = "범위 밖: " + part + " (" + std::to_string(lo) + "-" + std::to_string(hi) + ")";
      return false;
    }
    for (int v = a; v <= b; v += step) bits.set(static_cast<std::size_t>(v));
  }
  return true;
}

}  // namespace

std::string local_minute(std::time_t t) {
  if (t == 0) return {};
  const std::tm tm = local(t);
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%04d-%02d-%02d %02d:%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                tm.tm_hour, tm.tm_min);
  return buffer;
}

std::optional<Cron> Cron::parse(const std::string& raw, std::string& error) {
  Cron cron;
  cron.text_ = srf_engine::strings::trim(raw);
  std::string text = cron.text_;
  if (text.rfind("@at", 0) == 0) {
    std::tm tm{};
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    if (std::sscanf(text.c_str() + 3, " %d-%d-%d %d:%d", &year, &month, &day, &hour, &minute) != 5) {
      error = "@at 형식은 '@at YYYY-MM-DD HH:MM'";
      return std::nullopt;
    }
    tm.tm_year = year - 1900;
    tm.tm_mon = month - 1;
    tm.tm_mday = day;
    tm.tm_hour = hour;
    tm.tm_min = minute;
    tm.tm_isdst = -1;
    cron.at_ = std::mktime(&tm);
    return cron;
  }
  if (text == "@hourly") text = "0 * * * *";
  else if (text == "@daily" || text == "@midnight") text = "0 0 * * *";
  else if (text == "@weekly") text = "0 0 * * 0";
  else if (text == "@monthly") text = "0 0 1 * *";
  else if (text == "@yearly" || text == "@annually") text = "0 0 1 1 *";
  std::istringstream in(text);
  std::vector<std::string> parts;
  for (std::string part; in >> part;) parts.push_back(part);
  if (parts.size() != 5) {
    error = "칸이 5개여야 한다 (분 시 일 월 요일): " + cron.text_;
    return std::nullopt;
  }
  bool any = false;
  std::bitset<8> weekday;
  if (!field(parts[0], 0, 59, cron.minute_, any, error) || !field(parts[1], 0, 23, cron.hour_, any, error) ||
      !field(parts[2], 1, 31, cron.day_, cron.day_any_, error) || !field(parts[3], 1, 12, cron.month_, any, error) ||
      !field(parts[4], 0, 7, weekday, cron.weekday_any_, error)) {
    return std::nullopt;
  }
  for (std::size_t d = 0; d < 7; ++d) cron.weekday_[d] = weekday[d];
  if (weekday[7]) cron.weekday_.set(0);  // 7 = 일요일
  return cron;
}

bool Cron::matches(std::time_t t) const {
  if (at_) return t / 60 == *at_ / 60;
  const std::tm tm = local(t);
  if (!minute_[static_cast<std::size_t>(tm.tm_min)] || !hour_[static_cast<std::size_t>(tm.tm_hour)] ||
      !month_[static_cast<std::size_t>(tm.tm_mon + 1)]) {
    return false;
  }
  const bool day = day_[static_cast<std::size_t>(tm.tm_mday)];
  const bool weekday = weekday_[static_cast<std::size_t>(tm.tm_wday)];
  if (day_any_ || weekday_any_) return day && weekday;  // 한쪽이 * 면 나머지만
  return day || weekday;                                // 둘 다 정해졌으면 crontab 처럼 OR
}

std::optional<std::time_t> Cron::next_after(std::time_t t) const {
  if (at_) return *at_ > t ? std::optional<std::time_t>(*at_) : std::nullopt;
  // ponytail: 분 단위로 1년까지 훑는다 (최대 52만 번, 작업 수십 개면 충분). 느려지면 칸별로 건너뛴다.
  std::time_t next = (t / 60 + 1) * 60;
  for (int i = 0; i < 366 * 24 * 60; ++i, next += 60) {
    if (matches(next)) return next;
  }
  return std::nullopt;
}

}  // namespace srf_engine::nodes
