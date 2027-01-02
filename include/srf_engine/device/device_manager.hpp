#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace srf_engine {
class TimeSource;
}

namespace srf_engine::device {

class Control;
class DeviceLoop;
class Sensor;

// 붙은 Device 를 저마다의 주기로 돌린다. Context 가 하나 갖는다 (context.devices()).
//   루프는 둘이다: 센서 (모든 read → 모든 hook), 그리고 제어 (모든 read → 모든 hook → 모든 write). 느린 센서가 제어를 늦추지 않는다.
//   시뮬레이션 시간이면 주기도 시뮬레이션 초이고 스레드가 없다: 시간을 민 스레드에서 센서 → 제어 차례로 바로 돈다 (배속과 상관없이 같은 시각).
// 앱은 노드를 다 만든 뒤 start(), 끌 때는 노드와 컨트롤러를 없애기 전에 stop() 을 부른다.
class DeviceManager {
 public:
  using Hook = std::function<void(double time, double period)>;
  struct Counts {
    std::uint64_t missed = 0;  // 제때 못 돌아 건너뛴 주기
    std::uint64_t read_failures = 0;
    std::uint64_t write_failures = 0;
    std::uint64_t hook_failures = 0;
  };

  explicit DeviceManager(TimeSource& time_source);
  ~DeviceManager();

  DeviceManager(const DeviceManager&) = delete;
  DeviceManager& operator=(const DeviceManager&) = delete;

  // 언제든 붙이고 뗄 수 있다. 돌고 있으면 붙일 때 Device::start(), 뗄 때 Device::stop() 을 부른다. 같은 이름은 거절한다.
  // Device 를 가진 쪽 (노드) 은 소멸 전에 remove 한다: 매니저가 노드보다 오래 산다.
  [[nodiscard]] bool add(Sensor& sensor, const std::string& name, double period);
  [[nodiscard]] bool add(Control& control, const std::string& name, double read_period, double write_period);  // write_period 0 = 쓰지 않는다
  bool remove(const std::string& name);

  // 루프에 끼우는 함수. 센서 쪽은 모든 읽기 뒤에, 제어 쪽은 모든 읽기와 모든 쓰기 사이에 부른다.
  //   여럿이면 붙인 차례대로, 저마다의 주기로 돈다. 돌고 있어도 붙이고 뗄 수 있다. 같은 루프에 같은 이름은 거절한다. 뗀 뒤에는 불리지 않는다: 가리키는 것을 없애기 전에 뗀다
  //   제어 쪽 둘이 같은 CommandInterface 에 쓰면 뒤의 것이 이긴다: 쓰는 것은 하나로 두고, 여럿이 시키면 그 앞에서 고른다 (srf-mux)
  [[nodiscard]] bool add_sensor_hook(Hook hook, const std::string& name, double period);
  [[nodiscard]] bool add_control_hook(Hook hook, const std::string& name, double period);
  bool remove_sensor_hook(const std::string& name);
  bool remove_control_hook(const std::string& name);

  [[nodiscard]] bool start(bool run_loop = true);  // false = 이미 돌고 있거나, 못 켠 Control 이 있어 모두 도로 껐다. 못 켠 센서는 로그로 알리고 나머지가 돈다. run_loop 가 false 면 poll() 을 직접 부른다
  void stop();                                     // 제어 먼저, 그다음 센서. 돌아오면 어느 것도 더 불리지 않는다
  std::size_t poll(double time);                   // 때가 된 것을 한 번 돌린다. 실패한 수

  [[nodiscard]] Counts sensor_counts() const;
  [[nodiscard]] Counts control_counts() const;

 private:
  bool claim(const std::string& name, DeviceLoop& loop);
  void release(const std::string& name);

  std::mutex names_mutex_;  // names_ 만 지킨다: 잡은 채로 루프를 기다리면 느린 센서가 제어를 붙이는 일을 늦춘다
  std::map<std::string, DeviceLoop*> names_;  // 이름은 두 루프를 통틀어 하나
  std::unique_ptr<DeviceLoop> sensors_;
  std::unique_ptr<DeviceLoop> controls_;
};

}  // namespace srf_engine::device
