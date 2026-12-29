#pragma once

#include <memory>
#include <vector>

#include "srf_engine/device/command_interface.hpp"
#include "srf_engine/device/device.hpp"
#include "srf_engine/device/state_interface.hpp"
#include "srf_engine/plugin/plugin_registry.hpp"

namespace srf_engine::device {

// 읽고 쓰는 장치 (로봇 팔 · 보드). ros2_control 의 hardware_interface 자리다.
//   StateInterface · CommandInterface: joint1/position 같은 이름의 값 하나. read() 가 상태를 채우고, 컨트롤러가 명령을 적고, write() 가 내보낸다.
//   무엇을 명령할지 계산하는 것은 Controller (srf-control) 다.
class Control : public Device {
 public:
  [[nodiscard]] virtual std::vector<std::shared_ptr<StateInterface>> export_state_interfaces() = 0;
  [[nodiscard]] virtual std::vector<std::shared_ptr<CommandInterface>> export_command_interfaces() = 0;

  virtual bool write(double time, double period) = 0;
};

using ControlRegistry = srf_engine::PluginRegistry<Control>;

}  // namespace srf_engine::device
