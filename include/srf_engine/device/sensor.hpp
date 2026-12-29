#pragma once

#include "srf_engine/context.hpp"
#include "srf_engine/device/device.hpp"

namespace srf_engine::device {

// 읽기만 하는 장치: Hardware 에서 읽어 토픽으로 발행한다.
class Sensor : public Device {
 public:
  explicit Sensor(srf_engine::Context& context) : context_(context) {}

  [[nodiscard]] srf_engine::Context& context() const { return context_; }
  [[nodiscard]] double now() const { return context_.now(); }
  [[nodiscard]] virtual bool is_connected() const { return true; }

 private:
  srf_engine::Context& context_;
};

}  // namespace srf_engine::device
