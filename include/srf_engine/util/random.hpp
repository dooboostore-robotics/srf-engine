#pragma once
// seed 로 정해지는 난수: 같은 seed 면 늘 같은 값이 같은 차례로 나온다 (시험 · 재현). 다르면 달라진다.
//   시뮬레이터 물건 모양 (srf_simulator::Variation 이 이 위에 색 · 재질 고르기를 더한다) · 배치 · 잡음이 같이 쓴다
#include <algorithm>
#include <random>

namespace srf_engine {

class Random {
 public:
  explicit Random(unsigned seed) : rng_(seed * 2654435761U + 0x9e3779b9U) {}  // seed 0 · 1 · 2 … 도 서로 멀리 떨어진 상태에서 시작

  double uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng_); }
  double normal(double mean, double stddev) { return std::normal_distribution<double>(mean, stddev)(rng_); }
  // base 를 ± fraction 비율만큼 흔든다
  double jitter(double base, double fraction) { return base * (1.0 + uniform(-fraction, fraction)); }
  bool chance(double p) { return uniform(0.0, 1.0) < p; }
  // 0 ~ count-1 중 하나
  int pick(int count) { return std::uniform_int_distribution<int>(0, std::max(0, count - 1))(rng_); }
  // 다음 물건 · 부품에 넘길 seed
  unsigned next_seed() { return static_cast<unsigned>(rng_()); }

 private:
  std::mt19937 rng_;
};

}  // namespace srf_engine
