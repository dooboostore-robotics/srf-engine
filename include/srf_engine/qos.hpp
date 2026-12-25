#pragma once

#include <cstddef>
#include <optional>

namespace srf_engine {

enum class Durability {
  Volatile,        // 지금 구독 중인 쪽에만 전달한다 (기본)
  TransientLocal,  // 마지막 메시지를 기억해 뒀다가 나중에 구독한 쪽에게도 전달한다 (latch)
};

struct QoS {
  // 구독: 처리를 기다리는 메시지 최대 개수. 넘치면 가장 오래된 것을 버린다 (KEEP_LAST). 비우면 KEEP_ALL.
  // 발행 + TransientLocal: 나중에 구독한 쪽을 위해 기억해 둘 마지막 메시지 수.
  std::optional<std::size_t> depth{};
  Durability durability = Durability::Volatile;
  // 시간 (초, 0 = 없음). 뜻은 ROS 2 와 같다 — docs/README.md "Lifespan and deadline"
  // 발행: 보낸 뒤 이만큼 지난 메시지는 콜백에 주지 않고 버린다 (구독 쪽 값은 쓰지 않는다)
  double lifespan = 0.0;
  // 발행: 적어도 이 간격마다 내겠다는 약속. 구독: 적어도 이 간격마다 와야 한다 — 안 오면 알린다 (버리지 않는다).
  //   발행 쪽 약속이 없거나 구독 쪽보다 길면 이어지지 않는다 (까닭을 로그에 적는다)
  double deadline = 0.0;

  constexpr QoS() = default;
  constexpr QoS(std::optional<std::size_t> depth_value, Durability durability_value = Durability::Volatile)
      : depth(depth_value), durability(durability_value) {}

  [[nodiscard]] constexpr bool latched() const { return durability == Durability::TransientLocal; }
  friend constexpr bool operator==(const QoS&, const QoS&) = default;
};

// ROS 2 기본 프로필과 같은 depth를 쓴다 (rmw_qos_profile_*). Reliability는 두지 않는다:
// 프로세스 안은 큐 전달, 프로세스 사이는 TCP라서 BEST_EFFORT를 구분할 곳이 없다.
inline constexpr QoS QOS_DEFAULT{10};                                // rmw_qos_profile_default: KEEP_LAST 10
inline constexpr QoS QOS_KEEP_ALL{std::nullopt};                     // KEEP_ALL: 버리지 않는다 (메모리 주의)
inline constexpr QoS QOS_LATCHED{1, Durability::TransientLocal};     // 마지막 하나를 기억
inline constexpr QoS QOS_SENSOR_DATA{5, Durability::Volatile};       // rmw_qos_profile_sensor_data: KEEP_LAST 5
inline constexpr QoS QOS_PARAMETER_EVENTS{1000, Durability::Volatile};  // rmw_qos_profile_parameter_events
inline constexpr QoS QOS_DIAGNOSTICS{1000, Durability::Volatile};    // diagnostics: 노드마다 내는데 depth 는 토픽 · App 단위로 센다. 10 이면 큰 App 이 나갈 때 "껐다" 가 밀려나 STALE 로 남는다
inline constexpr QoS QOS_COMMAND{1, Durability::Volatile};           // srf 전용: 명령은 최신만
// srf 전용: 속도 명령 (cmd_vel · cmd_vel_teleop). 최신만, 0.3 s 넘게 늦은 것은 버린다 — 막혔던 Wi-Fi 가 풀릴 때 옛 명령으로 움직이지 않게.
//   늦은 "멈춰" 도 버려진다: 받는 쪽의 시간 제한 (twist_mux <입력>.timeout · diff_drive_controller command_timeout) 이 세운다
inline constexpr QoS QOS_CMD_VEL = [] { QoS qos = QOS_COMMAND; qos.lifespan = 0.3; return qos; }();
inline constexpr QoS QOS_TF{100, Durability::Volatile};              // tf2_ros DynamicBroadcasterQoS
// ROS는 static broadcaster마다 자기 변환을 모아 depth 1로 내지만, srf의 latched 기록은 토픽 단위라
// 발행자 여럿의 메시지가 한 기록을 나눠 쓴다. 그래서 StaticListenerQoS와 같은 100을 쓴다.
inline constexpr QoS QOS_TF_STATIC{100, Durability::TransientLocal};

}  // namespace srf_engine
