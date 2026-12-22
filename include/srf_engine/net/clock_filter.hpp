#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>

namespace srf_engine::net {

// 두 시계의 차이를 NTP 처럼 잰다 (RFC 5905 §8 · §10). 순수 계산 — 시계를 맞추지는 않는다.
//   네 시각: t0 내가 보냄 · t1 상대가 받음 · t2 상대가 보냄 · t3 내가 받음 (t0 · t3 는 내 시계, t1 · t2 는 상대 시계)
//   차이 = ((t1−t0)+(t2−t3))/2, 왕복 = (t3−t0)−(t2−t1). 가고 오는 시간이 달라도 참값은 차이 ± 왕복/2 안에 있다.
//   큐가 밀려 한쪽만 늦은 표본은 왕복이 길다: 최근 표본 가운데 불확실도가 가장 작은 것을 믿는다 (clock filter).
//   RFC 는 최근 8 개 (NTP 는 1 분 넘게마다 재니 8 분 이상) 를 본다 — 여기는 2 초마다 재므로 개수 대신 kWindow 초로 둔다.
class ClockFilter {
 public:
  static constexpr double kWindow = 60.0;  // 초. 이보다 오래된 표본은 버린다
  static constexpr double kDrift = 1e-4;   // 두 시계가 저절로 벌어지는 빠르기 (s/s): 표본은 나이만큼 덜 믿는다 (RFC 의 PHI 는 시계 하나에 15 ppm, 값싼 수정 둘이라 100)
  struct Sample {
    double offset = 0.0;       // 초. + = 상대 시계가 앞선다
    double uncertainty = 0.0;  // 초. 왕복 / 2 (+ 나이 몫)
  };

  // at: 잰 때 (단조 시각, 초)
  void add(double t0, double t1, double t2, double t3, double at) {
    const double round_trip = (t3 - t0) - (t2 - t1);
    if (!std::isfinite(round_trip) || round_trip < -kRounding) return;  // 재는 사이 어느 시계가 뛰었다
    const Sample sample{((t1 - t0) + (t2 - t3)) / 2.0, std::max(0.0, round_trip) / 2.0};
    // 참값은 두 표본의 범위에 같이 들어 있어야 한다. 범위가 떨어져 있으면 그 사이 시계가 고쳐진 것이다 (chrony 의 step): 옛 표본을 버린다
    if (const auto known = best(at); known && std::abs(known->offset - sample.offset) > known->uncertainty + sample.uncertainty + kRounding) samples_.clear();
    samples_.emplace_back(at, sample);
    while (at - samples_.front().first > kWindow) samples_.pop_front();
  }

  [[nodiscard]] std::optional<Sample> best(double at) const {
    std::optional<Sample> found;
    for (const auto& [measured, sample] : samples_) {
      const double uncertainty = sample.uncertainty + kDrift * (at - measured);
      if (!found || uncertainty < found->uncertainty) found = Sample{sample.offset, uncertainty};
    }
    return found;
  }

 private:
  static constexpr double kRounding = 1e-4;  // 초. double 로 적은 시각의 반올림과 여유
  std::deque<std::pair<double, Sample>> samples_;
};

}  // namespace srf_engine::net
