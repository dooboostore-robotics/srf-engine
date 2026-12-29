# 라이프사이클

[English](lifecycle.md) · [안내서](README.md)

`LifecycleNode` 는 `rclcpp_lifecycle::LifecycleNode` 다: 상태 · 번호 · 전이 · 서비스가 같다. 보통 `Node` 는 상태가 없고 달라진 것도 없다.

```mermaid
stateDiagram-v2
    [*] --> unconfigured
    unconfigured --> inactive: configure
    inactive --> active: activate
    active --> inactive: deactivate
    inactive --> unconfigured: cleanup
    unconfigured --> finalized: shutdown
    inactive --> finalized: shutdown
    active --> finalized: shutdown
```

```cpp
class LidarNode : public srf_engine::LifecycleNode {
 public:
  explicit LidarNode(srf_engine::Context& context) : LifecycleNode(context, "lidar") {
    create_wall_timer(0.1, [this] { follow_device(device_.connected(), device_.error()); });
    autostart();              // 생성자의 마지막 줄
  }
  ~LidarNode() override { shutdown(); }   // 소멸자의 첫 줄

 protected:
  CallbackReturn on_configure(const State&) override { device_.search(); return CallbackReturn::SUCCESS; }
  CallbackReturn on_activate(const State&) override {
    if (device_.connected()) return CallbackReturn::SUCCESS;
    set_reason("looking for the lidar");
    return CallbackReturn::FAILURE;       // inactive 로 남고, 나중에 follow_device 가 켠다
  }
  CallbackReturn on_cleanup(const State&) override { device_.close(); return CallbackReturn::SUCCESS; }
};
```

표시한 두 줄이 있어야 하는 까닭: C++ 는 부모의 생성자 · 소멸자에서 자식의 `on_*` 를 부르지 않는다. `autostart()` 는 마지막에 만들어지는 클래스만 부른다.

**inactive 는 "내지 않는다" 이다.** 구독 · 타이머 · 서비스는 계속 돈다; 무거운 타이머는 `on_deactivate` 에서 스스로 멈춘다.

- 토픽 스위치 (`enable_<토픽>`) 의 값은 그대로다. 스위치가 켜져 있고 **또** 노드가 active 여야 나간다.
- `rosout` · `diagnostics` · `parameter_events` · `transition_event` 는 늘 나간다.
- 마지막 속도 (`Twist`) 가 0 이 아니었으면 active 를 떠날 때 0 을 한 번 낸다.
- inactive 인 동안 낸 latched 는 active 가 될 때 나간다 (ROS 2 에서는 버려진다).
- 노드로 만든 `ActionServer` 는 새 goal 을 거절한다. 돌던 goal 은 `on_deactivate` 에서 스스로 취소한다.
- 노드를 거친 것만 막힌다. `context().topics()` 로 바로 내는 센서는 노드 이름을 넘겨야 한다.

**결과.** `FAILURE` 는 앞 상태로 돌아간다 (shutdown 은 실패해도 finalized 이고, `on_cleanup` 은 늘 불린다). `ERROR` 나 예외는 `on_error` 를 부른다: 거기서 `SUCCESS` 면 unconfigured, 아니면 (기본) finalized. `on_error` 뒤에는 다른 콜백이 없으니, 쥐고 있는 것 (모터 · 연결) 은 거기서 놓는다.

**시작.** `autostart()` 는 파라미터 `autostart_node` 가 켜져 있으면 configure · activate 한다. 이름은 nav2 의 것이고 여기서는 기본이 **true** 라 관리 노드가 필요 없다.

**장치.** `follow_device(present, reason)` 은 장치가 빠지면 deactivate, 돌아오면 activate 한다. 못 바꿨으면 1 초 뒤에 다시 해 본다. 사람이 내린 노드는 사람이 켤 때까지 inactive 다. 저절로 켜지면 안 되는 장치 (모터) 는 빠진 것만 (`present = false`) 알린다.

**스레드.** 전이는 부른 스레드에서 한 번에 하나씩 돈다. `on_*` 안에서는 다른 전이를 시작할 수 없다: 거절하고 로그에 적는다.

**비상정지가 아니다.** 노드를 끄면 0 을 한 번 내고 그 뒤로는 아무것도 내지 않는다. 안전은 그 아래의 E-STOP 과 명령 시간 제한이 맡는다.

## 노드의 인터페이스

| 이름 | 타입 |
|---|---|
| `<노드>/change_state` | `lifecycle_msgs/srv/ChangeState` (번호, 또는 번호 0 과 `shutdown` 같은 이름) |
| `<노드>/get_state` | `lifecycle_msgs/srv/GetState` |
| `<노드>/get_available_states` | `lifecycle_msgs/srv/GetAvailableStates` |
| `<노드>/get_available_transitions`, `<노드>/get_transition_graph` | `lifecycle_msgs/srv/GetAvailableTransitions` |
| `<노드>/transition_event` | `lifecycle_msgs/TransitionEvent`, 전이마다 둘. ROS 2 와 다른 점: latched 이고 `reason` 이 있다 |

C++ 에서는 `srf_engine::LifecycleServiceClient` (`nav2_util::LifecycleServiceClient`) 가 다른 노드의 상태를 바꾼다. 다른 App 의 것도 되고, 안 바뀌면 까닭을 준다:

```cpp
srf_engine::LifecycleServiceClient lidar(context, "lidar");
if (const auto why = lidar.activate(); !why.empty()) logger.warn("%s", why.c_str());
lidar.deactivate_everywhere();   // 이 노드가 있는 App 모두에서. 켜지는 중에 끄면 끄기가 이긴다
```

`diagnostics` 의 노드 상태는 상태와 까닭으로 시작한다: 장치가 없으면 WARN, 오류 뒤에는 ERROR.
