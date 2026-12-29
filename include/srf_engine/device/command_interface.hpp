#pragma once

#include <atomic>
#include <string>
#include <utility>

namespace srf_engine::device {

// 컨트롤러가 적고 Control 이 장치로 내보내는 값 하나. 이름은 joint1/position 꼴
class CommandInterface {
 public:
  explicit CommandInterface(std::string name, double value = 0.0)
      : name_(std::move(name)), value_(value) {}
  CommandInterface(const CommandInterface& other) : name_(other.name_), value_(other.get()) {}
  CommandInterface& operator=(const CommandInterface& other) {
    name_ = other.name_;
    set(other.get());
    return *this;
  }

  [[nodiscard]] const std::string& name() const { return name_; }
  // 컨트롤러 갱신과 하드웨어 읽기/쓰기 루프가 서로 다른 스레드에서 읽고 쓴다: 원자 값 (비용 없음).
  [[nodiscard]] double get() const { return value_.load(std::memory_order_relaxed); }
  void set(double value) { value_.store(value, std::memory_order_relaxed); }

 private:
  std::string name_;
  std::atomic<double> value_{0.0};
};

}  // namespace srf_engine::device
