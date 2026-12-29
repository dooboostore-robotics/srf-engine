#pragma once

#include <atomic>

namespace srf_engine::device {

// 주기마다 읽는 논리 장치. Sensor (읽기만) 와 Control (읽기 + 쓰기) 의 부모이고, 도는 것은 DeviceManager 가 맡는다.
// 실제 장치 (선 · 스레드 · 비상 정지) 는 hardware/hardware.hpp 의 Hardware 다: Device 는 그것을 참조해서 쓴다.
class Device {
 public:
  virtual ~Device() = default;

  virtual bool start() { return true; }  // false = 못 켰다. Control 이면 DeviceManager 가 전부 도로 끄고, Sensor 면 알리고 넘어간다
  virtual void stop() {}
  virtual bool read(double time, double period) = 0;  // false = 장치를 못 읽었다 (선이 빠졌다 …)

  // 마지막 read() 의 결과 (아직 안 읽었으면 false). read() 를 부르는 쪽이 적는다. 컨트롤러는 이것이 false 면 멈춰 기다린다
  [[nodiscard]] bool read_ok() const { return read_ok_.load(); }
  void set_read_ok(bool ok) { read_ok_.store(ok); }

 private:
  std::atomic<bool> read_ok_{false};
};

}  // namespace srf_engine::device
