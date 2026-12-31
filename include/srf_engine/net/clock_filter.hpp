#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace srf_engine::net {

// 두 시계의 차이를 NTP 처럼 잰다 (RFC 5905 §8 · §10). 순수 계산 — 시계를 맞추지는 않는다.
//   네 시각: t0 내가 보냄 · t1 상대가 받음 · t2 상대가 보냄 · t3 내가 받음 (t0 · t3 는 내 시계, t1 · t2 는 상대 시계)
//   차이 = ((t1−t0)+(t2−t3))/2, 왕복 = (t3−t0)−(t2−t1). 가고 오는 시간이 달라도 참값은 차이 ± 왕복/2 안에 있다.
//   참값이 있는 범위 [t2−t3, t1−t0] 를 표본마다 겹쳐 좁힌다: 큐가 밀려 한쪽만 늦은 표본도 안 밀린 쪽의 끝은 맞다.
//   앞서 좁힌 범위는 나이만큼 넓힐 뿐 버리지 않는다: 연결이 오래 막혀 있어도 막히기 전에 잰 것을 쓴다.
class ClockFilter {
 public:
  static constexpr double kDrift = 1e-4;  // 두 시계가 저절로 벌어지는 빠르기 (s/s): 범위의 양끝이 이만큼씩 넓어진다 (RFC 의 PHI 는 시계 하나에 15 ppm, 값싼 수정 둘이라 100)
  struct Sample {
    double offset = 0.0;       // 초. + = 상대 시계가 앞선다
    double uncertainty = 0.0;  // 초. 범위의 절반
  };

  // at: t3 를 읽은 때의 단조 시각 (초)
  void add(double t0, double t1, double t2, double t3, double at) {
    Range fresh{t2 - t3, t1 - t0, at, t3 - at};
    if (!std::isfinite(fresh.high - fresh.low) || fresh.high - fresh.low < -kRounding) return;  // 재는 사이 어느 시계가 뛰었다
    if (known_) {
      double low = known_->low - kDrift * (at - known_->at), high = known_->high + kDrift * (at - known_->at);
      // 내 시계가 뛴 것은 단조 시각과 견주어 안다: 그만큼 옮긴다
      if (const double jumped = fresh.local - known_->local; std::abs(jumped) > kJump) low -= jumped, high -= jumped;
      // 상대 시계가 뛰었으면 범위가 서로 떨어진다 (chrony 의 step): 옛것을 버린다. 뛴 것이 지금 막힌 쪽의 늦음보다 작으면 막힘이 풀릴 때 안다
      if (low <= fresh.high + kRounding && fresh.low <= high + kRounding) fresh.low = std::max(fresh.low, low), fresh.high = std::min(fresh.high, high);
    }
    known_ = fresh;
  }

  [[nodiscard]] std::optional<Sample> best(double at) const {
    if (!known_) return std::nullopt;
    return Sample{(known_->low + known_->high) / 2.0, std::max(0.0, known_->high - known_->low) / 2.0 + kDrift * (at - known_->at)};
  }

 private:
  static constexpr double kRounding = 1e-4;  // 초. double 로 적은 시각의 반올림과 여유
  static constexpr double kJump = 0.01;      // 초. 이보다 작은 것은 두 시계를 차례로 읽은 틈일 수 있다
  struct Range {
    double low = 0.0, high = 0.0;  // 상대 시계 − 내 시계
    double at = 0.0, local = 0.0;  // 잰 때 (단조 시각), 그때의 내 시계 − 단조 시각
  };
  std::optional<Range> known_;
};

}  // namespace srf_engine::net
