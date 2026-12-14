#pragma once

#include <bitset>
#include <ctime>
#include <optional>
#include <string>

namespace srf_engine::nodes {

// crontab 시각 표현 (로컬 시각, 분 단위).
//   "분 시 일 월 요일"  각 칸: *  5  1-5  */15  1-30/5  1,15,30   요일 0-7 (0·7 = 일요일)
//   일과 요일이 둘 다 * 가 아니면 crontab 처럼 "둘 중 하나라도 맞으면".
//   @hourly @daily(@midnight) @weekly @monthly @yearly(@annually)
//   @at YYYY-MM-DD HH:MM   한 번만 (그 시각이 지나면 다음 실행 없음)
class Cron {
 public:
  static std::optional<Cron> parse(const std::string& text, std::string& error);

  [[nodiscard]] bool matches(std::time_t t) const;  // t 가 속한 분이 맞나
  // t 보다 뒤(다음 분부터)에서 가장 이른 실행 시각. 1년 안에 없으면 nullopt
  [[nodiscard]] std::optional<std::time_t> next_after(std::time_t t) const;
  [[nodiscard]] bool once() const { return at_.has_value(); }
  [[nodiscard]] const std::string& text() const { return text_; }

 private:
  std::string text_;
  std::bitset<60> minute_;
  std::bitset<24> hour_;
  std::bitset<32> day_;
  std::bitset<13> month_;
  std::bitset<7> weekday_;
  bool day_any_ = true;
  bool weekday_any_ = true;
  std::optional<std::time_t> at_;
};

// 로컬 시각 문자열 "YYYY-MM-DD HH:MM" (0 이면 빈 문자열)
std::string local_minute(std::time_t t);

}  // namespace srf_engine::nodes
