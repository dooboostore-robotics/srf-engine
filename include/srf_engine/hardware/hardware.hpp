#pragma once
#include <optional>
#include <string>

namespace srf_engine::hardware {

// 비상 정지가 어디까지 가나. 토픽 · 서비스에는 이 수가 실린다
enum class EStop {
  ReleaseTorque = 0,  // 토크까지 푼다: 팔은 떨어지고 바퀴는 그냥 구른다
  HoldTorque = 1,     // 토크를 쥔 채 그 자리에 멈춘다
};
inline std::string to_number(EStop level) { return std::to_string(static_cast<int>(level)); }
inline EStop e_stop_from(const std::string& number) { return number == to_number(EStop::HoldTorque) ? EStop::HoldTorque : EStop::ReleaseTorque; }  // 모르는 글은 더 센 쪽

// 물리 장치/전송 계층의 공통 lifecycle.
// Control/Sensor 같은 논리 레이어는 이 클래스를 상속하지 않고, Hardware를 참조해서 쓴다.
class Hardware {
 public:
  virtual ~Hardware() = default;

  virtual void start() = 0;
  virtual void stop() = 0;
  // 연결/해제는 링크만 다룬다. start()/stop()은 워커 스레드/파이프라인 수명주기다.
  // 자동 재연결 구현은 disconnect() 뒤에 reader 루프가 다시 열지 않아야 한다.
  virtual void connect() = 0;
  virtual void disconnect() = 0;
  [[nodiscard]] virtual bool is_connected() const = 0;

  // 비상 정지. 위에서는 멈추라고만 하고, 어떻게 멈출지는 장치마다 안다. 움직이는 것이 없는 장치 (라이다 · 카메라) 는 그대로 둔다. stop() 과 다르다: 스레드도 링크도 그대로 돈다.
  //   풀 때까지 어떤 명령도 모터에 닿지 않는다. ReleaseTorque 로 걸린 채 HoldTorque 가 와도 토크는 돌아오지 않는다.
  virtual void e_stop(EStop level = EStop::ReleaseTorque) { (void)level; }
  virtual void e_stop_reset() {}
  [[nodiscard]] virtual std::optional<EStop> e_stop_level() const { return std::nullopt; }  // 빈 값 = 안 걸렸다
};

}  // namespace srf_engine::hardware
