[English](README.md) · 한국어

# SRF 엔진 안내서 — 핵심 개념

SRF 엔진(이 저장소, 라이브러리 `srf_engine`, CMake target `srf_engine::srf_engine`)은 **C++ 표준 라이브러리와 zlib, zstd, libsodium만** 쓰는 로봇 프레임워크의 심장부다. 이 문서는 노드를 만드는 데 필요한 개념을 차례로 설명한다. ROS 2를 써 봤다면 이름과 뜻이 거의 같아서 금방 읽힌다. 처음이라면 위에서부터 읽으면 된다.

> 여기 적힌 것은 모두 [`include/srf_engine/**`](../include/srf_engine/) 헤더와 [`src/**`](../src/) 구현을 보고 쓴 것이다. 이미 만들어진 노드(SLAM, 지도, 내비게이션 …)는 [내장 노드 목록](nodes/README_KO.md)에 있다.

## 차례

- [전체 그림](#전체-그림)
- [Context · App · 노드](#context--app--노드)
- [토픽과 QoS](#토픽과-qos)
- [이름 바꾸기 (remapping)](#이름-바꾸기-remapping)
- [토픽 끄고 켜기](#토픽-끄고-켜기)
- [Executor와 Strand (실행 방식)](#executor와-strand-실행-방식)
- [타이머와 시간](#타이머와-시간)
- [파라미터](#파라미터)
- [서비스](#서비스)
- [액션](#액션)
- [TF (좌표 변환)](#tf-좌표-변환)
- [URDF](#urdf)
- [메시지 (srf_engine::msgs)](#메시지-srf_enginemsgs)
- [로그와 rosout](#로그와-rosout)
- [확장 (Extension)](#확장-extension)
- [srf/util 도우미](#srfutil-도우미)
- [여러 프로세스 · 여러 컴퓨터](#여러-프로세스--여러-컴퓨터)

---

## 전체 그림

```mermaid
flowchart TB
    APP["srf_engine::App<br/>(시작과 끝)"] --> CTX["srf_engine::Context<br/>(모든 노드가 함께 쓴다)"]
    APP --> EXT["확장<br/>(ROS 2 다리, bag 녹화 …)"]
    APP --> NODES["노드들<br/>(srf_engine::Node를 상속)"]
    CTX --> EXE["Executor<br/>작업 스레드 묶음 (0 = inline)"]
    CTX --> TOP["TopicRegistry<br/>토픽 이름 → 채널"]
    CTX --> SRV["ServiceRegistry<br/>서비스 이름 → 처리 함수"]
    CTX --> TIM["TimerManager<br/>타이머 일정"]
    CTX --> PAR["ParameterManager<br/>노드마다의 파라미터"]
    CTX --> TS["TimeSource<br/>실제 / 시뮬레이션 시간"]
    CTX -.-> NET["PeerNetwork (선택)<br/>다른 SRF 프로세스와 TCP"]
    NODES -- "subscribe / publish" --> TOP
    NODES -- "create_service / call_service" --> SRV
    NODES -- "create_timer" --> TIM
    NODES -- "declare_parameter" --> PAR
```

| 개념 | 한 줄로 | 헤더 |
|---|---|---|
| Context | executor, 토픽, 서비스, 타이머, 파라미터, 시간을 한데 묶은 것. 노드는 딱 하나의 Context에 속한다 | [`context.hpp`](../include/srf_engine/context.hpp) |
| App | Context를 만들고, 노드를 만들어 갖고, 사라질 때 치운다 | [`app.hpp`](../include/srf_engine/app.hpp) |
| 노드 | 상속해서 쓰는 바탕 클래스. 구독, 내는 쪽, 타이머, 서비스, 파라미터를 만든다 | [`node.hpp`](../include/srf_engine/node.hpp) |
| 토픽 / QoS | 이름 붙은 메시지 통로. `shared_ptr<const T>`를 복사 없이 함께 쓴다 | [`topic/`](../include/srf_engine/topic), [`qos.hpp`](../include/srf_engine/qos.hpp) |
| Executor / Strand | 함께 쓰는 작업 스레드 묶음 + 노드마다 차례대로 도는 줄 하나 | [`executor/`](../include/srf_engine/executor) |
| Timer / TimeSource | 주기마다 도는 콜백, 실제 시간과 시뮬레이션 시간 | [`time/`](../include/srf_engine/time) |
| 파라미터 | 선언한 설정, 검사 함수, 바뀔 때의 콜백, 원격 서비스 | [`parameter/`](../include/srf_engine/parameter) |
| 서비스 | 답을 기다리는 요청 - 응답 | [`service/`](../include/srf_engine/service) |
| 액션 | Goal / Feedback / Result가 있는 오래 걸리는 일 | [`action/`](../include/srf_engine/action) |
| TF | 좌표계 나무와 변환 기록 (이 라이브러리가 아니라 srf-tf에 있다) | [srf-tf](https://github.com/dooboostore-robotics/srf-tf) |

---

## Context · App · 노드

### 가장 작은 프로그램

```cpp
#include <atomic>
#include <chrono>
#include <csignal>
#include <thread>

#include "srf_engine/app.hpp"

class TalkerNode : public srf_engine::Node {
 public:
  explicit TalkerNode(srf_engine::Context& context) : Node(context, "talker") {
    rate_ = declare_parameter<double>("rate", 10.0, [](double hz) { return hz > 0.0; });
    chatter_ = create_publisher<srf_engine::msgs::String>("chatter");
    timer_ = create_timer(1.0 / rate_.value(), [this] {
      chatter_.publish(srf_engine::msgs::String{"hello " + std::to_string(count_++)});  // no lock needed for count_
    });
  }

 private:
  srf_engine::Parameter<double> rate_;
  srf_engine::Publisher<srf_engine::msgs::String> chatter_;
  srf_engine::Timer timer_;
  int count_ = 0;
};

std::atomic<bool> running{true};

int main() {
  std::signal(SIGINT, [](int) { running = false; });
  srf_engine::App app([](srf_engine::Context& context) {
    std::vector<std::unique_ptr<srf_engine::Node>> nodes;
    nodes.push_back(std::make_unique<TalkerNode>(context));
    return nodes;
  });
  while (running) std::this_thread::sleep_for(std::chrono::milliseconds(100));
}  // destroying app cleans up timers, subscriptions and the network
```

### Context

`srf_engine::Context`는 노드들이 함께 쓰는 것을 모두 갖고 있다. `Context::Options`로 만든다.

| `Options` 필드 | 기본값 | 뜻 |
|---|---|---|
| `executor_threads` | `0` | 작업 스레드 수. **0이면 inline executor** (늘 같은 차례로 돈다. 시뮬레이션과 테스트용) |
| `time_source` | 없음 → `SystemTimeSource` | 시간의 출처. 시뮬레이션 시간을 쓰려면 `SimulatedTimeSource`를 넘긴다 |
| `parameters` | `{}` | 처음 파라미터 `{node_name: {parameter: value}}` |
| `publish_parameter_events` | `true` | 파라미터가 선언되고 바뀌는 것을 `parameter_events` 토픽에 낸다 |
| `name` | `"srf"` | 이 Context의 이름 (`network.name`과 같은 값) |
| `artifacts_directory` | `""` | App이 남기는 파일(지도, 녹화 …)의 뿌리 폴더. App은 `<root>/<App name>/`을 쓰고 만들 때 생긴다. 그래서 한 PC의 여러 App이 부딪히지 않는다. 비우면 폴더 없음 (`artifacts_directory()`가 `""`) |
| `remappings` | `{}` | [이름 바꾸기](#이름-바꾸기-remapping) 규칙 `{from, to, node}` |
| `packages` | `{}` | 패키지 이름 → 폴더, URDF의 `package://` 경로용 ([App 설정](#app-설정-appconfig-보통-configsappyaml)) |
| `lang` | 빈 글 | 이 App의 글이 있는 폴더([번역](translations_KO.md)) |
| `network` | 끔 | [PeerNetwork](peer-network_KO.md) 설정 |

`context.now()`는 지금 시각(초, `double`), `context.node_names()`는 등록된 노드 이름이다. **노드 이름은 한 Context 안에서 하나뿐이어야 한다** (겹치면 예외: 같은 클래스를 여러 개 만들면 저마다 이름을 주라고 알려 준다).

### App

`srf_engine::App`은 Context를 만들고, 넘겨받은 함수로 노드를 만들어 갖는다.

```cpp
srf_engine::App app(create_nodes);                                   // no network
srf_engine::App app(create_nodes, options);                          // Context::Options
srf_engine::App app(create_nodes, options, srf_engine::extensions(...));    // + extensions
srf_engine::App app(create_nodes, {"192.168.0.12:9100"}, 9100);      // peer list + listen on this side too
srf_engine::App app(create_nodes, network);                          // net::PeerNetworkOptions
```

`start()`는 없다. App은 만들어지는 순간 돌기 시작하고, 사라질 때(또는 `shutdown()`을 부를 때) 멈춘다.

수명:

```mermaid
sequenceDiagram
    participant M as main
    participant A as App
    participant C as Context
    participant E as 확장
    participant N as 노드들
    M->>A: App(create_nodes, options, extensions)
    A->>C: Context를 만든다 (executor, 토픽, …, network)
    A->>E: start(context) — 노드보다 먼저
    A->>N: create_nodes(context)
    A->>E: ready() — 노드가 다 생긴 뒤
    Note over M,N: 도는 중 (executor가 콜백을 돌린다)
    M->>A: ~App() 또는 shutdown()
    A->>E: shutdown() — 마지막 것부터
    A->>C: Context를 끈다 (장치 → 네트워크 → 타이머 → 서비스 → 토픽 → executor join)
    A->>N: 만든 차례의 거꾸로 노드를 없앤다
```

### 노드

```cpp
Node(Context& context, std::string name = {}, std::map<std::string, ParamValue> parameters = {});
```

- `name`을 비우면 `node_1`, `node_2` …가 붙는다.
- `parameters`는 이 노드의 처음 파라미터다([파라미터](#파라미터)).
- 만들어질 때 파라미터 `log_level`, `node_diagnostics_period`, `enable_rosout`, `enable_diagnostics`, `enable_parameter_events`와 [파라미터 서비스](#파라미터-서비스) 5개가 생긴다.
- 노드가 만든 구독, 타이머, 서비스는 노드가 사라질 때(또는 `shutdown()`에서) 치워진다. 도는 콜백이 끝날 때까지 기다리고, 2초마다 무엇을 기다리는지 로그에 남긴다. 그러니 콜백이 필요로 하는 잠금을 쥔 채로 노드나 서비스를 없애지 않는다. `ActionClient`도 똑같이 기다린다. `CallbackGroup::Reentrant`의 콜백은 기다리지 않는다. 두 노드의 콜백이 동시에 서로의 노드를 없애면 둘 다 끝없이 기다린다.
- 콜백에서 자기 멤버를 쓰는 노드 클래스는 자기 소멸자에서 `shutdown()`을 부른다: `~Node()`는 그 멤버들이 사라진 뒤에 돌기 때문이다.

| 메서드 | 하는 일 |
|---|---|
| `subscribe<T>(topic, callback, qos = QOS_DEFAULT, group = MutuallyExclusive)` | 구독 |
| `subscribe<T>(topic, callback, qos, from, where = {})` | `from`에 든 App의 메시지([이름 쓰는 법](peer-network_KO.md)) 가운데 `where(message)`가 받아 주는 것만. 나머지는 큐에 들어가기 전에 버린다 |
| `receive_from(from, topics = {})` | 이 노드의 구독이 받을 App 을 켜진 채로 바꾼다. `topics` 는 토픽마다 다르게 (빈 고름 = 모두, `net::no_app()` = 아무도). 고르지 않은 App 은 보내지도 않는다. 이미 있는 구독과 나중 구독에 모두 걸리고, `ActionClient` 가 보낸 goal 의 결과에는 걸리지 않는다 |
| `create_publisher<T>(topic, qos = QOS_DEFAULT)` | 내는 쪽 핸들 (자주 내는 토픽용). `get_subscription_count()` = 0: 여기서도 다른 App에서도 아무도 받지 않는다 |
| `publish<T>(topic, message, qos = QOS_DEFAULT)` | 한 번 내기 (값 또는 `shared_ptr<const T>`) |
| `publish<T>(topic, message, qos, to)` | 같지만, 다른 App 가운데 `to`만 받는다 |
| `switch_topic(topic, options)` / `publishes(topic)` | [토픽 스위치](#토픽-끄고-켜기) |
| `create_timer(period, callback, group = MutuallyExclusive)` | 주기마다 도는 콜백, App의 시계로 |
| `create_wall_timer(period, callback, group = MutuallyExclusive)` | 같지만 벽시계로: 시뮬레이션이나 재생의 시계가 멈춰 있어도 돈다 |
| `create_service<Req, Res>(name, handler)` | 서비스 서버 |
| `call_service<Req, Res>(name, request)` | 서비스 부르기 (답을 기다린다) |
| `declare_parameter<T>(name, default, validator = {}, on_change = {})` | 파라미터 선언. 세 번째 인자로 `ParameterDescriptor`를 주면 [읽기 전용](#살아-있는-값과-읽기-전용-배선)과 설명을 붙일 수 있다 |
| `get_parameter(name)` / `get_parameter_as<T>(name)` / `set_parameter(name, value)` | 파라미터 읽기 / 쓰기 |
| `logger()` | 노드의 로그 ([로그](#로그와-rosout)) |
| `resolve_name(name)` | [이름 바꾸기](#이름-바꾸기-remapping)를 거친 이름 |
| `now()` / `name()` / `context()` | 시각, 이름, Context |

---

### 노드가 무엇을 쓰는지 (진단)

모든 노드는 `node_diagnostics_period`초(기본 5, 0 = 끔)마다 `diagnostics`에 `node/<name>`을 낸다: 내고 구독하는 토픽, 서비스와 서비스 클라이언트, 액션(`*this`로 만든 것), 파라미터 값. 코드에서는 `node.interfaces()` / `node.diagnostic_status()`가 같은 것을 준다. [diagnostic_aggregator](nodes/diagnostic_aggregator_KO.md)가 `diagnostics`의 모든 것을 `diagnostics_agg`와 `diagnostics_toplevel_state`로 모은다.

## 토픽과 QoS

### 내기와 구독

```cpp
// Subscribe: callbacks run one at a time on the node's queue
subscribe<srf_engine::msgs::LaserScan>("scan", [this](const srf_engine::msgs::LaserScan& scan) { on_scan(scan); },
                                srf_engine::QOS_SENSOR_DATA);

// One-off publish (looks up the name every time)
publish("cmd_vel", twist, srf_engine::QOS_CMD_VEL);

// Frequent publishing: create a handle once and skip the name lookup
auto pub = create_publisher<srf_engine::msgs::Twist>("cmd_vel", srf_engine::QOS_CMD_VEL);
pub.publish(twist);
```

```mermaid
flowchart LR
    P["publish(shared_ptr&lt;const T&gt;)"] --> CH["채널 (토픽 하나)<br/>고정된 타입 · latched 기록"]
    CH --> Q1["구독 A의 큐<br/>(depth까지)"]
    CH --> Q2["구독 B의 큐"]
    CH --> H["publish hook<br/>(PeerNetwork · bag)"]
    Q1 -- "비우기 (노드 A의 줄)" --> CA[콜백 A]
    Q2 -- "비우기 (노드 B의 줄)" --> CB[콜백 B]
```

- **복사가 없다.** 모든 구독자가 `shared_ptr<const T>` 하나를 함께 쓴다. 구독자가 몇이든 복사하지 않는다.
- **토픽의 타입은 처음 쓴 타입으로 정해진다.** 다른 타입으로 내거나 구독하면 `"topic 'x' is A, got B"` 예외가 난다.
- 구독 하나의 메시지는 **차례대로** 처리된다(구독마다 스레드를 두지 않고, 큐를 비우는 일 하나만 줄에 선다).
- 콜백이 예외를 던지면 stderr에 찍고 다음 메시지를 처리한다.
- `Subscription<T>` 핸들: `cancel()`(도는 콜백을 기다리지 않는다), `cancel_and_wait()`(기다린다: 그 뒤에는 콜백이 쓰는 것을 지워도 된다. 콜백이 잡는 잠금을 쥔 채로 부르지 않는다), `dropped()`(넘쳐서 버린 메시지 수), `delivered()`, `stats()`, `on_deadline_missed()`, `topic()`, `valid()`.

### QoS

```cpp
struct QoS {
  std::optional<std::size_t> depth;           // queue depth (empty = KEEP_ALL)
  Durability durability = Durability::Volatile; // TransientLocal = latch
  double lifespan = 0.0;                        // seconds, 0 = off (see below)
  double deadline = 0.0;
};
```

| 프로필 | depth | latch | 쓰는 곳 |
|---|---:|:---:|---|
| `QOS_DEFAULT` | 10 | | 보통 토픽 (rmw 기본) |
| `QOS_SENSOR_DATA` | 5 | | 센서. 느린 구독자는 옛 값을 버린다 |
| `QOS_COMMAND` | 1 | | **가장 최근 것만** 뜻이 있는 값 (SRF 전용) |
| `QOS_CMD_VEL` | 1 | | 속도 명령(`cmd_vel`, `cmd_vel_teleop`): 가장 최근 것만, 그리고 0.3초보다 오래되면 버린다(`lifespan`). 늦게 온 멈춤도 버려지므로 받는 쪽에 자기 제한 시간이 있어야 한다: twist_mux의 `<input>.timeout`, diff_drive_controller의 `command_timeout` (SRF 전용) |
| `QOS_LATCHED` | 1 | ✓ | 지도나 로봇 모델처럼 늦게 온 구독자도 받아야 하는 값 |
| `QOS_TF` | 100 | | `tf` |
| `QOS_TF_STATIC` | 100 | ✓ | `tf_static` (한 노드가 여럿을 낼 수 있으므로 100) |
| `QOS_PARAMETER_EVENTS` | 1000 | | `parameter_events` |
| `QOS_DIAGNOSTICS` | 1000 | | `diagnostics` |
| `QOS_KEEP_ALL` | 없음 | | 잃으면 안 되는 이벤트 (액션의 상태와 결과). 메모리에 주의한다 |

- **구독자의 depth**: depth보다 많은 메시지가 기다리면 **가장 오래된 것을 버린다**(`dropped()`가 오른다). 내는 노드마다 따로 세므로 한 노드가 다른 노드의 메시지를 밀어내지 않는다. depth가 1이면(명령) 보내는 App마다 센다.
- **내는 쪽의 latch**: `TransientLocal`로 내면 채널이 노드마다 마지막 depth개를 기억한다.
- **늦게 온 구독자가 기억된 값을 받으려면 구독도 latched QoS여야 한다.** 코드는 구독자의 QoS가 latched일 때만 구독하는 순간 기록을 건네준다.

```mermaid
sequenceDiagram
    participant MS as map_server
    participant CH as map 채널
    participant C as cartographer (늦게 시작)
    MS->>CH: publish(map, QOS_LATCHED) — 기록에 남는다
    Note over CH: 아직 구독자가 없다
    C->>CH: subscribe("map", …, QOS_LATCHED)
    CH-->>C: 기억해 둔 지도를 바로 받는다
    C->>CH: subscribe("map", …, QOS_DEFAULT)였다면?
    Note over C,CH: 기록은 오지 않는다 — 다음에 낼 때부터 받는다
```

- 시간 제한은 `QOS_CMD_VEL` 말고는 기본으로 꺼져 있다: [lifespan과 deadline](#lifespan과-deadline).
- Reliability 설정(BEST_EFFORT / RELIABLE)은 없다. 프로세스 안에서는 큐로, 프로세스 사이는 TCP로 전달하므로 나눌 자리가 없다.

### lifespan과 deadline

ROS 2와 같은 뜻의 QoS 필드 둘이고 단위는 초다. 기본은 둘 다 0(끔)이고, `QOS_CMD_VEL`만 lifespan이 0.3이다.

```cpp
srf_engine::QoS qos = srf_engine::QOS_COMMAND;
qos.lifespan = 0.3;                                  // publisher: a command older than 0.3 s is not worth executing
qos.deadline = 0.1;                                  // publisher: I publish at least every 0.1 s
auto pub = create_publisher<srf_engine::msgs::Twist>("cmd_vel", qos);
pub.on_deadline_missed([this](const srf_engine::DeadlineMissed& m) { logger().warn("late: %llu", (unsigned long long)m.total_count); });

srf_engine::QoS wanted = srf_engine::QOS_COMMAND;
wanted.deadline = 0.2;                               // subscriber: tell me when nothing comes for 0.2 s
auto sub = subscribe<srf_engine::msgs::Twist>("cmd_vel", on_cmd, wanted);
sub.on_deadline_missed([this](const srf_engine::DeadlineMissed&) { stop(); });   // on the node's queue
```

- **lifespan** (내는 쪽): 이보다 오래된 메시지는 콜백에 주지 않고 버린다. 구독자의 큐에서 기다린 시간도, 네트워크에서 걸린 시간도 센다. 보내기 큐에서 너무 오래된 것은 보내지 않는다(`QOS_KEEP_ALL`은 빼고). 너무 오래된 latched 값은 늦게 온 구독자에게 주지 않는다. DDS처럼 구독에 정한 값은 무시한다.
- **deadline**: 아무것도 버리지 않는다. 간격이 이보다 길면 세고, 놓친 간격마다 한 번 `on_deadline_missed`로 알린다(`total_count`, `total_count_change`). 첫 메시지부터 세므로 아직 시작 중인 App은 아무 말도 하지 않는다. 실제 주기보다 넉넉하게 준다. 내는 쪽은 `create_publisher`로 만든 핸들만 지켜본다. 한 번 내는 `publish(name, …)`는 값을 실어 보내기만 한다.
- **맞추기**: deadline이 있는 구독은 ROS 2처럼, 적어도 그만큼 짧은 deadline을 약속하는 쪽만 받아들인다(offered ≤ requested). **구독자만 deadline을 정하면 아무것도 받지 못한다.** 어느 쪽이 내는 것인지, 무엇을 고쳐야 하는지 로그가 말해 준다.
- **어디서 보나**: `srf topic info -v <topic>`이나 뷰어의 토픽 창이 모든 App의 내는 쪽 · 구독하는 쪽의 실제 QoS와, 구독자마다 버린 것을 보여 준다(코드에서는 `net::topic_detail(context, topic)`). `subscription.stats()`(받음, 버림, 시간 지남, 놓침, 마지막 메시지의 나이), 노드 진단의 `qos/<topic>`(늦거나, 맞지 않거나, 나이를 잴 수 없는데 lifespan이 있으면 WARN), 그리고 모든 뷰어의 토픽 목록에도 나온다.
- **녹화**에는 두 값이 모두 남고, 재생된 메시지는 새 삶을 시작한다. `srf topic relay`가 넘긴 것도 그렇다.

**PC를 건널 때의 나이.** 프레임마다 낸 시각이 실려 온다. 받는 쪽이 재어 둔 시계 차이로 고치므로([clock-sync.md](clock-sync_KO.md)) 시계가 몇 초씩 어긋나도 lifespan이 듣는다. 확실히 너무 오래된 것, 곧 나이에서 시계 차이의 불확실도를 빼고도 lifespan을 넘는 것만 버린다. 차이를 아직 모르거나, 보낸 쪽이 시뮬레이션 시간을 쓰거나, 불확실도가 lifespan보다 큰데 아직 늦지 않았을 수도 있으면 새 메시지와 옛 메시지를 가를 수 없다. 그때는 버리지 않고 도착한 뒤 기다린 시간만 세며, 진단에 나이를 모른다고 나온다.

**ROS 2와 다른 점**

| | SRF | ROS 2 |
|---|---|---|
| 시계 | Context의 `TimeSource`: 0.1배속 시뮬레이션이나 재생에서도 헛 경고가 없다 | `use_sim_time`을 써도 미들웨어는 시스템 시간을 쓴다 |
| PC 사이의 lifespan | 시계 차이를 고쳐서 잰다 | 시계가 맞춰져 있어야 한다 |
| 맞지 않는 deadline | 전달하지 않고, 까닭을 로그와 진단에 남긴다 | 전달하지 않고, incompatible-QoS 이벤트로 알린다 |
| Liveliness | 없음: 연결이 끊기면 바로 안다 | `liveliness`, `lease_duration` |

---

## 이름 바꾸기 (remapping)

코드를 건드리지 않고 노드의 토픽, 서비스, 액션 이름을 바꾼다(ROS 2 remapping, `from:=to`). App이 규칙을 직접 넘기고, 노드는 자기 이름을 그대로 쓴다.

```cpp
srf_engine::Context::Options options;
options.remappings = {
    {"cmd_vel", "cmd_vel_nav", "controller_server"},   // only this node — written before the general rule
    {"cmd_vel", "cmd_vel_teleop"},                     // every other node
    {"scan", "scan_front"},
};
srf_engine::App app(create_nodes, options);
```

- **규칙 하나를 한 번만.** 규칙을 차례로 읽어 처음 맞는 것을 쓴다(rcl과 같다). 바뀐 이름을 또 바꾸지 않으므로 `{a, b}, {b, a}`면 두 토픽이 서로 바뀐다.
- **차례가 정한다. 더 자세한 규칙이 이기는 것이 아니다.** 한 노드용 규칙도 그 앞에 적힌 일반 규칙을 이기지 못한다. 노드용 규칙을 먼저 적는다.
- 이름은 통째로 견준다: namespace, wildcard, `rostopic://` 접두어는 없다. 규칙은 토픽, 서비스, 액션에 똑같이 듣는다. 액션은 그 아래의 이름이 아니라 액션 이름(`navigate_to_pose`)을 적는다.
- `Node`로 만든 것은 모두 해당된다. `tf`, `tf_static`, `rosout`, `diagnostics`, `parameter_events`, `<node>/set_parameters`도 그렇다(이름을 바꾸면 원래 이름으로 부르는 도구가 찾지 못한다). QoS와 latched 기록은 새 이름의 것이다.
- `interfaces()`, `diagnostics`, `Publisher::topic()`, 녹화, 원격 peer가 모두 새 이름을 본다.
- App이 노드를 다 만들 때까지 아무 노드도 쓰지 않은 규칙은 경고로 남는다(오타?). 나중에 `publish(name, …)`로 처음 내는 토픽도 아직 모르는 것이라 함께 나온다. `context.unused_remappings()`가 지금 목록을 준다. 빈 이름은 `std::invalid_argument`를 던진다.
- **해당되지 않는 것**: 노드를 거치지 않는 코드 — `context.topics()`, `context.services()`, `context().topics()`로 내는 `Sensor`, `Context`로 만든 `ActionServer` / `ActionClient`. 거기서는 `node.resolve_name(name)`을 넘기거나, 액션을 노드로 만든다(`*this`).
- 메시지를 복사하지 않는다. `publish(name, …)`는 이름을 규칙과 견주고(나노초 단위), `create_publisher` 핸들은 한 번만 정한다.

어느 것을 쓸까:

| 도구 | 이름이 바뀌는 곳 |
|---|---|
| `*_topic` 파라미터 | 노드가 그 파라미터를 줄 때, 한 노드의 토픽 하나. 이때 remapping 규칙은 파라미터의 값을 본다 |
| `Context::Options::remappings` | 이 App 안 어느 노드의 어느 이름이든. 큰 토픽에는 이것이 좋다 |
| `network.receive_remap` | 다른 프로세스에서 오는 토픽, 노드가 보기 전에. 네트워크 위의 이름에 듣는다. 그래서 보내는 App의 remapping이 먼저고 이 App의 노드의 것이 마지막이다 |
| `srf bag play --remap` (`PlayerOptions::remap`) | 녹화에서 읽은 토픽, 낼 때 |
| `srf topic relay` | 이미 돌고 있는 토픽을 다른 이름으로 한 번 더 낸다. 오가는 양이 한 벌 더 든다. 잠깐 이을 때 쓴다 |

---

## 토픽 끄고 켜기

노드가 내는 토픽마다 그 노드의 bool 파라미터가 있다. App이 도는 동안 노드의 보통 파라미터 서비스로 정한다:

```bash
srf param list controller_server                        # enable_cmd_vel, enable_local_plan, enable_rosout …
srf param set lds03 enable_scan false                   # nothing leaves this node on scan any more
```

- 이름은 `enable_<topic>`이고, 바꾸기 전의 토픽 이름에서 만든다: `/`는 `_`가 되고 노드 자신의 이름은 뺀다(노드 `global_costmap`의 `global_costmap/costmap` → `enable_costmap`). `tf`는 ROS 2처럼 `publish_tf`다. `rosout`, `diagnostics`, `parameter_events`에도 노드마다 하나씩 있다.
- 끄면 구독자에게도, 다른 App에도, 녹화에도 아무것도 가지 않는다. 처음에는 모두 켜져 있다. 노드가 다르게 정했거나 시작할 때 파라미터를 준 경우(`enable_scan: false`)만 다르다.
- **속도** (`Twist`): 마지막 명령이 0이 아니었으면, 명령이 가던 곳으로 0을 한 번 먼저 보낸다.
- **latched 토픽**: 꺼져 있는 동안 노드가 낸 것은 갖고 있다가 켤 때 낸다. 그림만 그리는 토픽(costmap, plan)은 끌 때 빈 메시지도 보내 화면에서 사라지게 한다. 나머지는 보내지 않는다. 받는 쪽이 빈 `map`이나 `map_markers`를 "내려라", "지워라"로 읽기 때문이다. 그래서 늦게 온 구독자는 마지막 값을 여전히 받는다.
- **진단**: 노드는 꺼졌다고 한 번 알리고, `DiagnosticAggregatorNode`는 그것을 오래됐다고 하지 않고 잊는다. 꺼져 있는 동안 놓친 `deadline`은 세지 않는다. `deadline`을 기대하는 다른 App은 여전히 알린다.
- `net::topic_detail`이 내는 쪽마다 파라미터 이름과 상태를 주고, 뷰어는 이것을 스위치로 보여 준다.
- 해당되지 않는 것: 액션의 feedback과 result(`…/_action/event`, 액션 자체의 일부), 네트워크 층이 App에 대해 말하는 것(`srf/apps`, `network/clock`).

노드는 아무것도 하지 않아도 이것을 얻는다: 토픽을 처음 낼 때 파라미터가 선언된다. 처음부터 목록에 나오게 하거나 이름 · 처음 값 · 동작을 고르려면 생성자에서 선언한다:

```cpp
switch_topic("points", {.warning = "SLAM gets no points"});                     // logged as WARN when switched off
switch_topic("preview", {.parameter = "enable_preview", .on = false, .clear = true,
                         .on_change = [this](bool on) { if (on) draw(); }});
// ... later, in a callback
if (publishes("preview")) publish("preview", make_preview());                   // skip work done only for this topic
```

`context().topics()`로 내는 센서는 `publish`의 마지막 인자로 자기 노드의 이름을 넘기고, 노드가 `switch_topic`을 부른다.

---

## Executor와 Strand (실행 방식)

```
node A queue: [a1, a2, a3] ─┐
node B queue: [b1]         ─┼─▶ Executor shared queue ─▶ N worker threads
node C queue: [c1, c2]     ─┘
```

- 모든 콜백은 `Executor` 하나의 작업 스레드 묶음에서 돈다(`Context::Options::executor_threads`). 타이머, 액션 서버, 네트워크, 콘솔에는 자기 스레드가 있다: [목록](architecture_KO.md#스레드).
- 노드마다 **차례대로 도는 줄(`Strand`)** 이 하나 있다. 스레드가 아니라 큐 하나와 "돌고 있음" 표시일 뿐이다. 노드의 일은 공용 큐에 **한 번에 하나씩** 올라간다. 그래서:
  - 한 노드의 구독 · 타이머 콜백은 **절대 동시에 돌지 않는다** → 노드 멤버에 자물쇠가 필요 없다.
  - 서로 다른 노드는 같은 스레드 묶음에서 **나란히** 돈다.
  - 기다리는 일은 큐에 있을 뿐, 작업 스레드를 차지하지 않는다.
  - 콜백은 한 번에 하나: 하나가 끝날 때마다, 할 일이 더 남은 구독 · 노드 · `Reentrant` 콜백은 다른 것이 기다리고 있으면 줄 맨 뒤로 간다. 그래서 느린 구독은 같은 노드의 나머지를 콜백 하나만큼만 늦추지, 자기 큐가 빌 때까지 늦추지 않는다.

```mermaid
sequenceDiagram
    participant T as 내는 스레드
    participant S as 노드 A의 Strand
    participant X as Executor의 큐
    participant W as 작업 스레드
    T->>S: post(a1)
    S->>X: 비어 있었다 → 비우는 일 하나를 넣는다
    T->>S: post(a2) — 이미 도는 중 → 큐에 붙이기만 한다
    X->>W: 비우기
    W->>W: a1을 돌린다
    W->>W: a2를 돌린다 (이어서, 또는 다른 일이 기다리면 Executor 큐의 맨 뒤로 갔다가)
    W-->>S: 큐가 비면 도는 중 표시를 지운다
```

### CallbackGroup

```cpp
enum class CallbackGroup { MutuallyExclusive, Reentrant };
```

- 기본 `MutuallyExclusive`: 노드의 줄을 거친다(위에서 설명한 대로).
- `Reentrant`: 줄을 건너뛰고 바로 Executor로 간다. **나란히 돌아야 하는 콜백에만** 쓴다. 대표적인 예가 `TransformListener`다: 노드의 콜백이 `lookup_transform(..., timeout)`에서 기다리는 동안, 같은 줄 뒤에 선 TF 갱신이 막히면 조회는 늘 시간 초과가 된다.

### inline 모드 (`executor_threads = 0`)

- `post()`가 부른 스레드에서 그 자리에서 일을 돌린다. 스레드도 자물쇠 기다림도 없으므로 **늘 같은 차례로** 돈다(시뮬레이션, 테스트).
- 콜백 안에서 자기 노드에 내도 안으로 다시 들어가지 않는다. 지금 콜백이 끝난 뒤에 돈다.

### 줄 밖에서 도는 것 (자물쇠가 필요할 수 있다)

| 무엇 | 어느 스레드 |
|---|---|
| 서비스 처리 함수 | **부른 쪽의 스레드** (답을 기다리는 호출이 서로 막히지 않도록 줄에 세우지 않는다) |
| 액션의 `execute` | 액션 서버의 전용 작업 스레드 |
| 파라미터의 `on_change` | `set`을 부른 스레드 (예: 파라미터 서비스를 부른 쪽) |
| `Reentrant` 콜백 | 아무 작업 스레드 |

이것들과 줄에 선 콜백이 **같은 멤버**를 건드리면 `std::mutex`로 지킨다. 내장 노드도 그렇게 한다.

---

## 타이머와 시간

```cpp
timer_ = create_timer(0.1, [this] { tick(); });   // every 0.1 s, on the node's queue
timer_.cancel();                                   // safe to call more than once
timer_.calls(); timer_.missed(); timer_.period();
```

- 주기(`period`, 초)는 0보다 커야 하고 만든 뒤에는 바꿀 수 없다(새 타이머를 만든다).
- 첫 호출은 만든 시각 + `period`다.
- **타이머는 자기 자신과 겹치지 않는다.** 콜백이 길어서 다음 차례를 놓치면 그 차례는 건너뛰고 `missed()`로 센다. 시간이 앞으로 건너뛰면 콜백은 한 번만 부르고 나머지는 `missed`로 센다 — **박자는 그대로다**.
- 실제 시간: 스케줄러 스레드 **하나**가 가장 가까운 시각까지 자다가 깨어난다(타이머마다 스레드를 두지 않는다). 짧은 콜백(지난번에 200 µs 미만)은 노드의 줄이 비어 있으면 늦지 않게 스케줄러 스레드에서 바로 돈다. `create_wall_timer`의 타이머는 시뮬레이션 시간에서도 두 번째 스케줄러 스레드를 쓴다.
- 시뮬레이션 시간: `set`/`advance`를 부른 스레드가 그 자리에서 시각을 따진다(스케줄러 스레드가 없어 늘 같은 차례로 돈다).

### 시간의 출처

| 클래스 | `now()` | 언제 흐르나 |
|---|---|---|
| `SystemTimeSource` (기본) | 벽시계의 초 | 저절로 |
| `SimulatedTimeSource(start = 0)` | 시뮬레이터가 정한 시각 | `set(t)` / `advance(dt)`로만 |

```cpp
auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
srf_engine::Context::Options options;
options.time_source = clock;          // same role as ROS use_sim_time
srf_engine::Context context(options);        // executor_threads = 0 → fully deterministic
// ...
clock->advance(0.01);                 // timers that came due run right here
```

### 장치: 센서와 제어

주기마다 도는 것은 `device::Device`([`device/device.hpp`](../include/srf_engine/device/device.hpp))를 상속하고, `context.devices()`가 돌린다.

| 클래스 | 하는 일 | 등록 |
|---|---|---|
| `device::Sensor` | `read(time, period)`가 데이터를 가져와 낸다 | `context.devices().add(sensor, name, period)` |
| `device::Control` | `read`가 상태 인터페이스를 채우고, `write`가 명령 인터페이스를 내보낸다 | `context.devices().add(control, name, read_period, write_period)` |

드라이버 노드가 자기 장치를 등록하고, 사라지기 전에 `remove(name)`으로 뺀다. App은 노드를 다 만든 뒤 `context.devices().start()`를 한 번 부르고, 노드를 없애기 전에 `context.devices().stop()`을 부른다. `start()`가 `false`를 돌려주면 이미 켠 것은 도로 꺼져 있다.

루프는 둘이라 느린 센서가 제어를 늦추지 않는다. 하나는 센서의 모든 `read`와 `add_sensor_hook`에 준 함수를, 다른 하나는 제어의 모든 `read`, `add_control_hook`에 준 함수(srf-control의 컨트롤러가 저마다 준다), 모든 `write`를 차례로 돈다. 함수는 붙인 차례대로, 저마다의 주기로 돌고, 언제든 붙이고 뗄 수 있다(`remove_control_hook(이름)`). 놓친 주기는 몰아서 돌지 않고 센다(`sensor_counts()`, `control_counts()`). 시뮬레이션 시간에서는 둘 다 시계를 움직이는 스레드에서 센서부터 돈다.

하드웨어 자체(열기, 닫기, 다시 붙기)는 [`hardware::Hardware`](../include/srf_engine/hardware/hardware.hpp)를 상속한다. 모터가 있는 장치는 비상 정지도 구현한다: `e_stop(level)` (`EStop::ReleaseTorque`, 토크를 쥔 채 멈추려면 `EStop::HoldTorque`), `e_stop_reset()`, `e_stop_level()`.

---

## 파라미터

### 선언하기

```cpp
auto speed = declare_parameter<double>("max_speed", 0.5,
    [](double v) { return v > 0.0; },                 // validator (false = reject)
    [this](double v) { logger().info("max_speed=%.2f", v); });  // change callback
speed.value();   // always the current value
double s = speed; // implicit conversion also works
speed.set(0.7);
```

- 값의 타입(`ParamValue`): `bool`, `int64`, `double`, `string`, 그리고 저마다의 `vector`.
- `declare_parameter("n", 3)`처럼 `int`로 적으면 `int64`로, `"text"`는 `string`으로 선언된다.
- 같은 이름을 두 번 선언하면 `ParameterAlreadyDeclaredError`.

### 살아 있는 값과 읽기 전용 배선

`<node>/set_parameters`로 정한 파라미터는 정말로 듣거나, 아니면 거절되어야 한다. 두 가지가 있다:

- **조절하는 값** (속도, 문턱값, 한도, 게인, 스위치): 쓰는 자리에서 `.value()`를 읽거나, `on_change`에서 반영한다. 타이머를 돌리는 주기는 타이머를 다시 만들어 반영한다:

```cpp
period_ = declare_parameter<double>("period", 1.0, [](double v) { return v > 0.0; }, [this](double period) {
  timer_.cancel();
  timer_ = create_timer(period, [this] { tick(); });
});
```

- **시작할 때 굳는 배선** (구독을 만들 때 쓴 토픽 · 좌표계 이름, 플러그인 고르기, 파일 경로, 켤 때 한 번 고르는 것): ROS 2처럼 읽기 전용으로 선언한다. 값은 여전히 아래의 기본값과 처음 값에서 온다. 그 뒤로는 `set_parameters`와 노드 자신의 `set_parameter`가 까닭과 함께 거절하고, `describe_parameters`에 `read_only`로 나온다.

```cpp
const std::string topic = declare_parameter<std::string>("scan_topic", "scan",
    srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.description = "input scan", .read_only = true});
```

세 번째 인자로 `{}`를 그냥 넘기면 뜻이 둘이 된다(검사 함수인지 descriptor인지). `on_change`도 줄 때 "검사 없음"은 `nullptr`로 넘긴다.

### 처음 값과 우선순위

```mermaid
flowchart LR
    D["코드의 기본값"] --> N{"노드 생성자의 파라미터에<br/>{name: value}가 있나?"}
    N -- 예 --> V1[그 값]
    N -- 아니오 --> V0[기본값]
    V1 & V0 --> O{"Context::Options::parameters에<br/>{node: {name: value}}가 있나?"}
    O -- 예 --> V2["그 값 (가장 앞선다)"]
    O -- 아니오 --> KEEP[앞의 값]
    V2 & KEEP --> CHK{"기본값과 타입이 같고<br/>검사를 통과하나?"}
    CHK -- 아니오 --> ERR["예외: ParameterTypeError /<br/>ParameterRejectedError"]
    CHK -- 예 --> OK[선언됨 · parameter_events를 낸다]
```

- 덮어쓰는 값이 있어도 **기본값 자체가 검사를 통과해야 한다**(잘못된 선언을 잡으려고).
- `context.parameters().unused_overrides()`는 어떤 노드도 선언하지 않은 처음 값(오타)을 찾는다. `App`이 경고로 남긴다. 나중에 선언될 수 있는 토픽 스위치는 뺀다.
- `double` 파라미터에 정수를 주면 `double`로 바꿔 준다. 처음 값에서만 그렇고, `set_parameters`는 선언한 타입이어야 한다.

### App 설정 (`AppConfig`, 보통 `configs/app.yaml`)

이것은 파라미터가 아니고, 저절로 읽히는 것도 없다. App 코드가 `srf_engine::AppConfig::load(path)`로 직접 읽는다([`app_config.hpp`](../include/srf_engine/app_config.hpp)). 이 파일은 설정 파일들의 목록이다:

```yaml
extends: ../../base/configs/app.yaml   # optional, see below
configs:
  realsense: ./realsense.yaml            # name → file
packages:
  srf_recycling_ws_description: /home/pi/...   # name → path, for package:// (relative paths: from this app.yaml)
lang: ./lang                                   # 이 App의 글, 언어마다 파일 하나
network:
  security: true                               # off when not written. false: anyone may attach and the keys below are not used
  secret_key_file: ../secrets/robot.key        # this App's secret key (srf key new), the only secret here
  clients:                                     # who may attach, with their public keys. First fitting line wins; empty: nobody
    - {name: pc, public_key: "mC4v…8Xs="}
    - {name: [viz, "/srf_.*/"], public_key: ["mC4v…8Xs=", "mC4v…8Xs="]}   # names and regular expressions; one key per machine
  servers:                                     # Apps this one knows, see peer-network_KO.md section 9
    leader1:                                   #   a name of my own
      host: 192.168.0.10
      port: 9100
      public_key: "mC4v…8Xs="
      connect: true                            #   attach at start; left out: only known
      fallback: {servers: [leader2], when: {leave: {silent: 3}, return: 10}}   # when it does not work
    leader2: {host: 192.168.0.11, port: 9100, public_key: "mC4v…8Xs="}
  relay:                                       # join the Apps attached to this one
    enabled: true
    filter: {apps: [viz], servers: true}       #   left out: everything
  apps:                                        # Apps reached through others: name, "/regex/" or "#id"
    pak: "mC4v…8Xs="
  encrypt: true                                # the default; both sides of a connection must agree
```

- `app.config("realsense")`는 그 파일을 `yaml::load`로 읽어 `Json`으로 준다. 목록에 없는 이름이면 `std::nullopt`, 목록에 있는데 읽지 못하면 예외다. 부를 때마다 다시 읽는다.
- `app.packages()`는 그 표를 이름 → 경로로 준다. App이 `Context::Options::packages`로 직접 넘긴다. 노드와 viz는 `context.packages()`로 읽고, URDF의 메시는 `srf_engine::resolve_package_uri(packages, uri)`로 찾는다(`package://<pkg>/<rest>` → `packages[<pkg>]/<rest>`, `file://x` → `x`, 그냥 경로는 그대로, 모르는 패키지 → `std::nullopt`).
- `app.lang()`은 글의 폴더를 준다. 안 적었으면 빈 글이다. App이 `Context::Options::lang`으로 넘긴다.
- `app.add_network(options.network)`는 `network` 칸을 네트워크 옵션에 넣는다: `security`(두 번째 인자로 준 값이 이긴다. 보통 `net::security_argument(args)`), 아직 비밀 열쇠가 없을 때의 비밀 열쇠(그래서 `--secret-key-file`이 이긴다. 보안을 끄면 읽지 않는다), client들, server들, App들. `app.add_tool_network(options, opens, security)`는 붙기만 하는 프로그램에 같은 일을 한다: `opens = false`면 열쇠를 받았거나 이 칸을 하나라도 적었을 때 보안이 켜진다. `app.clients()`와 `app.servers()`는 따로 준다. 이 칸의 모르는 키, `clients`에 빠진 `public_key`, 남이 읽을 수 있는 열쇠 파일, `security` 줄 없이 적은 `secret_key_file`, `clients`, `apps`, `encrypt`(비어도)나 서버의 `public_key`는 오류다. 아무것도 적지 않은 App은 네트워크의 누구에게나 열려 있다([열쇠 만드는 법](peer-network_KO.md#열쇠-app마다-한-쌍)).
- 노드에 저절로 넘어가는 것은 없다. App이 값을 꺼내 자기가 만드는 노드에 건넨다. 명령줄과 환경 변수가 파일을 이기고, 파일이 코드의 기본값을 이기게 한다.
- `srf_engine::load_parameters(path)`는 파일을 노드 하나의 파라미터로 읽는다(`Json`이면 `to_parameters(json)`): 안쪽 맵은 점이 붙은 이름이 된다, `matcher: {tracking_device: cpu}` → `matcher.tracking_device`.
- 바탕 app.yaml에서 물려받은 경로는 실제로 읽은 app.yaml을 기준으로 푼다.

#### 설정 파일의 경로

| 적은 모양 | 기준 |
|---|---|
| `./x.yaml`, `../x.yaml` | 그것을 적은 파일의 폴더 |
| `configs/x.yaml` | base 폴더 |
| `package://<이름>/x.yaml` | 그 package 폴더 |

base 폴더는 차례로: 프로그램이 준 것(`AppConfig::load(path, base)`), `app.yaml`의 `base:` 칸(`base: ../`), 둘 다 없으면 그 파일의 프로젝트, 곧 `configs/`를 가진 폴더다. 다른 package의 파일은 자기 프로젝트를 기준으로 한다. `app.paths()`에 `packages`와 `base`가 함께 들어 있다(`yaml::Paths`). 다른 파일을 읽을 때 넘긴다(`yaml::load`, `load_config_file`, `WorldConfig::load`). `./` 없이 적었는데 파일 옆에만 있으면 읽지 않고, `./`를 붙이라고 알려 준다.

### YAML `extends` (srf 확장)

`srf_engine::yaml::load`로 읽는 모든 파일은 물려받을 수 있다. YAML 표준에는 없는 것이다. 맨 위 맵에 `extends: ./base.yaml`이 있으면 바탕을 먼저 읽는다(바탕의 바탕까지). `[./a.yaml, ./b.yaml]`처럼 목록도 되고 차례로 얹는다. 경로는 [위](#설정-파일의-경로)와 같다. 자식을 바탕 위에 깊이 합친다: 맵은 키마다 합치고, 값과 목록은 바꿔 넣는다. `extends` 키는 사라진다. 서로 물고 물리면 파일이 이어진 차례를 담아 `std::runtime_error`를 던진다. `yaml::parse(text)`는 글만 보므로 `extends`를 풀지 않는다.

### 바꾸기

`set`의 차례: 선언됐나? → 읽기 전용인가? (`ParameterRejectedError`, "read-only") → 타입이 같은가? (`ParameterTypeError`) → 검사 함수 (`ParameterRejectedError`) → 값을 저장 → `on_change` 부르기 → `parameter_events` 내기.

- **값이 그대로여도 `on_change`를 부른다** (이벤트는 내지 않는다).
- `on_change`는 `set`을 부른 스레드에서 돈다([줄 밖](#줄-밖에서-도는-것-자물쇠가-필요할-수-있다)).

### 파라미터 서비스

모든 노드에 ROS 2와 이름이 같은 서비스 5개가 저절로 생긴다(`srf_engine::msgs::rcl_interfaces`).

| 서비스 | 요청 → 응답 |
|---|---|
| `<node>/get_parameters` | `GetParametersRequest{names}` → `GetParametersResponse{values}` (모르는 이름은 `type=NotSet`) |
| `<node>/set_parameters` | `SetParametersRequest{parameters}` → `SetParametersResponse{results}` (하나씩, 실패하면 `reason`) |
| `<node>/set_parameters_atomically` | 같음. 하나라도 실패하면 앞서 바꾼 것을 되돌린다 (이때 `on_change`가 다시 불릴 수 있다) |
| `<node>/list_parameters` | `ListParametersRequest{prefixes, depth}` → `ListParametersResponse{result}` |
| `<node>/describe_parameters` | `DescribeParametersRequest{names}` → `DescribeParametersResponse{descriptors}` (name, type, read_only, description) |

```cpp
#include "srf_engine/parameter_rpc.hpp"
using namespace srf_engine::msgs::rcl_interfaces;

SetParametersRequest request;
request.parameters.push_back({"enabled", srf_engine::parameter_value_message(srf_engine::ParamValue{false})});
auto response = call_service<SetParametersRequest, SetParametersResponse>("collision_monitor/set_parameters", request);
```

`parameter_value_message` / `param_value_from_message`가 `ParamValue`와 네트워크용 메시지를 서로 바꾼다. 네트워크로 이어져 있으면 다른 프로세스에 있는 노드의 파라미터도 똑같이 바꾼다.

### parameter_events와 log_level

- 선언하고 바꿀 때마다 `parameter_events` 토픽(`QOS_PARAMETER_EVENTS`)에 `ParameterEvent{node, name, declared, old_value, new_value}`를 낸다(`publish_parameter_events=false`로 끈다). 이름에 `token`, `key`, `password`, `secret`이 든 글 파라미터의 값은 여기와 `diagnostics`에서 `<hidden>`이다: 둘 다 붙은 App 모두에게 간다.
- 모든 노드에 `log_level` 파라미터(string, 기본 `"INFO"`. `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`)가 있어서 실행 중에 로그 수준을 바꿀 수 있다.

---

## 서비스

```cpp
// Server
create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
    "enable", [this](const srf_engine::msgs::SetBoolRequest& request) {
      enabled_ = request.data;              // note: runs on the caller's thread
      return srf_engine::msgs::SetBoolResponse{true, "ok"};
    });

// Client (synchronous)
auto response = call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("enable", {true});
```

```mermaid
sequenceDiagram
    participant C as 부른 쪽
    participant R as ServiceRegistry
    participant H as 이 App의 처리 함수
    participant P as PeerNetwork
    C->>R: call("enable", req)
    alt 이 App에 server가 있다
        R->>H: 부른 스레드에서 바로 돈다
        H-->>C: Res (처리 함수의 예외도 그대로 온다)
    else 여기에는 없고 네트워크가 있다
        R->>P: 원격 peer로 (request_id로 응답을 짝짓는다, 기본 제한 시간 5초)
        P-->>C: Res
    else 어디에도 없다
        R-->>C: ServiceNotFoundError
    end
```

- 서비스 이름 하나에 server는 **하나**뿐이다(두 번째 등록은 예외).
- 요청 / 응답 타입이 server와 다르면 `ServiceTypeError`.
- 답을 기다리는 호출이고 처리 함수는 **부른 스레드**에서 돈다. 오래 걸리는 일에는 [액션](#액션)을 쓴다.
- 처리 함수가 다른 서비스를 불러도 된다(줄에 서지 않으므로 서로 막히지 않는다 — [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md)가 그렇게 한다).

---

## 액션

ROS 2 액션처럼 **Goal(무엇을) → Feedback(얼마나) → Result(결과)** 가 있는 오래 걸리는 일이다. 취소할 수 있다.

```cpp
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
using Goal = srf_engine::msgs::String; using Feedback = srf_engine::msgs::String; using Result = srf_engine::msgs::String;

// Server
srf_engine::ActionServer<Goal, Feedback, Result> server(
    context, "count",
    [](srf_engine::ServerGoalHandle<Goal, Feedback>& handle) {
      for (int i = 0; i < 10; ++i) {
        if (handle.is_cancel_requested()) return Result{"stopped"};   // check for cancellation yourself
        handle.publish_feedback(Feedback{std::to_string(i)});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      return Result{"done"};
    },
    [](const Goal& goal) { return !goal.data.empty(); });              // GoalCallback: false = reject

// Client
srf_engine::ActionClient<Goal, Feedback, Result> client(context, "count");
auto handle = client.send_goal(Goal{"go"}, [](const Feedback& f) { /* progress */ });
srf_engine::ActionResult outcome = handle->result(5.0);      // wait up to 5 s
if (outcome.status == srf_engine::GoalStatus::Succeeded) {
  auto value = std::any_cast<Result>(outcome.result);
}
handle->cancel();
```

### 짜임

| 무엇 | 이름 | 알아 둘 것 |
|---|---|---|
| goal 보내기 | 서비스 `<action>/send_goal` | `SendGoalRequest{goal_id, goal}` → `{accepted, server}` (`server`: 받아 준 App의 id) |
| 취소 | 서비스 `<action>/cancel_goal` | `{goal_id}` → `{canceled}`. `goal_id`를 비우면 그 server의 모든 goal을 취소한다: `ActionClient::cancel_all_goals()` |
| feedback과 result | 토픽 `<action>/_action/event` | `QOS_KEEP_ALL` (결과를 잃지 않게) |

goal id는 `goal_<random per process>_<sequence>`라서 여러 프로세스(뷰어, CLI, 다른 로봇)가 같은 server에 보내도 겹치지 않는다. 원격에서는 PeerNetwork가 같은 서비스와 토픽을 넘겨주므로 쓰는 법이 똑같다. 로봇이 여럿이면 `send_goal(goal, feedback, to)`로 App을 고른다.

**server와의 연결이 끊기면** 기다림이 바로 끝난다: `result()`가 `GoalStatus::Unknown`(ROS 2 `STATUS_UNKNOWN`)으로 돌아온다. 중앙 서버를 거쳐 닿던 server도 그렇다. 남겨 두거나 이어서 하는 것은 없다. server는 갖고 있던 goal을 계속한다(ROS 2와 같다). 다시 붙은 뒤(1초마다 다시 시도) 필요하면 상태를 확인하고 새 goal을 보낸다. `navigate_to_pose`처럼 새 goal이 앞의 것을 밀어내는 server에서는 새것이 옛것을 대신한다. 연결의 제한 시간보다 짧은 끊김은 끊긴 것으로 치지 않는다.

이 App 자신이 꺼질 때도(`Context::shutdown()`) 기다림은 똑같이 끝난다.

goal을 실행하는 동안 `net::message_origin()`은 그것을 보낸 App이다(`id`와 `name`. 이 App 안에서 보냈으면 `!remote()`). 토픽 콜백과 서비스 처리 함수에서도 같다. `handle.origin()`은 같은 id를 goal과 함께 갖고 있는 것이다. 중앙 서버를 거쳐도 goal을 처음 보낸 App을 가리키므로, 바로 이어진 App인지는 `PeerNetwork::peers()`로 확인한다. 다른 App의 메시지를 처리하는 콜백 안에서 이 App이 goal을 보내면 그 다른 App의 id가 실린다.

### 실행이 흐르는 길

```mermaid
sequenceDiagram
    participant C as ActionClient
    participant S as ActionServer
    participant W as server의 작업 스레드
    C->>S: send_goal (서비스)
    alt GoalCallback이 false / 타입이 다르다
        S-->>C: accepted=false → 상태 Rejected (바로 끝)
    else 받아들임
        S-->>C: accepted=true (줄에 선다)
        S->>W: 줄에서 하나 꺼내 execute(handle)
        loop 진행
            W-->>C: feedback 이벤트 → feedback 콜백
        end
        C->>S: cancel_goal (선택) → 취소 표시만 한다
        W-->>C: result 이벤트 (Succeeded / Canceled / Aborted)
    end
```

### 상태

```mermaid
stateDiagram-v2
    [*] --> Accepted: send_goal을 받아들임
    [*] --> Rejected: GoalCallback false · 타입이 다름
    Accepted --> Succeeded: execute가 값을 돌려줌 (취소 요청 없음)
    Accepted --> Canceled: 취소를 요청받음 (값을 돌려줬든 예외든, 시작 전 취소도)
    Accepted --> Aborted: execute가 abort()를 부르거나 예외를 던짐 · client가 꺼짐
    Accepted --> Unknown: server와의 연결이 끊김
```

### 꼭 알아야 할 동작

- **server는 한 번에 goal 하나씩**, 차례대로, 전용 작업 스레드에서 돌린다(생성자의 마지막 인자 `workers`가 동시에 몇 개를 돌릴지 정한다). 새 goal이 와도 지금 것을 멈추지 않고 줄 뒤에서 기다린다(밀어내기 없음). `ActionServer::pending()`은 받아들였지만 아직 시작하지 않은 goal의 수다. 그래서 돌고 있는 `execute`가 새 goal이 기다린다는 것을 알 수 있다. `workers`가 여럿이면 시작하는 차례가 온 차례와 다를 수 있다. 어느 goal이 나중에 왔는지는 `handle.order()`로 안다.
- **취소는 서로 도와야 된다.** `cancel_goal`은 표시만 한다. `execute`가 `is_cancel_requested()`를 확인하고 스스로 끝내야 한다. 아직 시작하지 않은 goal을 취소하면 돌리지 않고 `Canceled`로 끝난다. 없는(이미 끝난) goal을 취소하면 `false`다.
- 취소를 요청받았으면 `execute`가 정상 값을 돌려줘도 상태는 `Canceled`다. 돌려준 값은 result에 들어 있다.
- 까닭을 담아 실패하려면 `handle.abort()`를 부르고 결과를 돌려준다: 상태는 `Aborted`이고(취소를 부탁받은 뒤여도) 보낸 쪽은 그 결과를 함께 받는다. ROS 2의 `abort(result)`와 같다.
- `execute`가 예외를 던져도 `Aborted`지만 result 값이 없다(까닭은 stderr로).
- **`result(timeout)`이 제한 시간 안에 끝나지 않으면 `status = Accepted`로, 결과 없이 돌아온다** (예외가 아니다). "아직 도는 중"이라는 뜻이므로 늘 `status`를 확인한다. `timeout`이 없으면 끝날 때까지 기다린다. 여러 번 불러도 같은 결과가 온다.
- server가 없거나 이 App이 닫히는 중이면 `send_goal`이 `ServiceNotFoundError`를 던진다.
- server App이 닫힐 때는 마지막 결과가 오지 않을 수 있다. 그때 client는 `Unknown`을 본다.
- client를 `shutdown()`하거나 없애면 끝나지 않은 goal은 `Aborted`로 끝난다.
- result 타입이 맞지 않으면(`any_cast` 실패) 상태가 `Aborted`가 된다.
- `ClientGoalHandle::status()`는 끝날 때까지 `Accepted`이고, `accepted()`는 `Rejected`가 아니면 `true`다.

---

## TF (좌표 변환)

TF는 [srf-tf](https://github.com/dooboostore-robotics/srf-tf)에 있다: `srf_tf::Buffer`, `TransformListener`, `TransformBroadcaster`, `StaticTransformBroadcaster`와 노드 robot_state_publisher, tf_echo — 그쪽 README를 본다. odometry와 EKF는 [srf-localization](https://github.com/dooboostore-robotics/srf-localization)에 있다. 엔진에는 계산 함수와 함께 쓰는 토픽 이름만 있다.

### math

[`math.hpp`](../include/srf_engine/math.hpp)의 `srf_engine::math`: `from_yaw`, `yaw_of`, `from_rpy`, `to_rpy`, `from_axis_angle`, `multiply`, `rotate`, `normalize`, `conjugate`, `compose(outer, inner)`, `inverse`, `apply(t, point)`, `slerp`, `interpolate`, `kIdentity`.

토픽 이름 상수(`msgs.hpp`): `JOINT_STATES_TOPIC_NAME` (`joint_states`), `ROBOT_DESCRIPTION_TOPIC_NAME` (`robot_description`), `POINTS_TOPIC_NAME` (`points`: 지금 보이는 점, 센서 좌표계의 `PointCloud2`, 로봇 자신의 몸은 뺀 것), `MAP_SURFACE_TOPIC_NAME` (`map_surface`: 쌓아 온 3D 지도 표면, `map` 좌표계), `MAP_SURFACE_LOADED_TOPIC_NAME` (`map_surface_loaded`: 불러온 지도의 3D 표면, latched, `map` 좌표계. 내리면 빈 것), `MAP_MESH_LOADED_TOPIC_NAME` (`map_mesh_loaded`: 그 면들, `srf_msgs/Mesh`), `MAP_SPLATS_LOADED_TOPIC_NAME` (`map_splats_loaded`: 그 가우시안 스플랫, `PointCloud2`), `MAP_PATH_TOPIC_NAME` (`map_path`: SLAM의 루프 닫기로 고친 자세들의 latched `Path`, `map` 좌표계, 저마다 자기 시각), `DIAGNOSTICS_TOPIC_NAME`, `DIAGNOSTICS_AGG_TOPIC_NAME`, `DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME`. 엔진은 이름만 정하고, 이것을 내는 노드는 다른 저장소에 있다. `TF_TOPIC_NAME`과 `TF_STATIC_TOPIC_NAME`은 srf-tf에 있다.

---

## URDF

```cpp
#include "srf_engine/urdf.hpp"
srf_engine::UrdfRobot robot = srf_engine::parse_urdf(text);                       // throws srf_engine::UrdfError on failure
srf_engine::UrdfRobot robot2 = srf_engine::parse_urdf(text, {{"namespace", "r1_"}}); // xacro ${name} substitution
```

- 표준 라이브러리만으로 URDF XML을 읽어 `UrdfRobot{name, root, links, joints, materials}`를 만든다.
- link: `visuals`와 `collisions` (`box`, `cylinder`, `sphere`, `mesh`, `xyz`/`rpy`, 재질).
- joint: `type` (`fixed`/`continuous`/`revolute`/`prismatic`/`floating`/`planar`), `parent`, `child`, `xyz`, `rpy`, `axis`, 한도 (`lower`/`upper`/`velocity`). `movable()` = continuous, revolute, prismatic.
- **짜임을 검사한다**: 겹친 이름, 없는 link를 가리킴, 부모가 둘인 link, 뿌리, 모두 이어졌는지.
- xacro는 `${name}` 인자 바꾸기만 된다(macro, 조건, include 없음).

URDF에서 TF를 내는 일은 [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher_KO.md) (srf-tf)가 한다.

---

## 메시지 (srf_engine::msgs)

SRF 메시지는 ROS 메시지와 **이름과 필드가 같은** 평범한 C++ 값 타입(기본값이 있는 `struct`)이다. 시각(`Time`)은 초 단위 `double`이다. 필드 하나하나와 ROS 2와 다른 점: [메시지](messages_KO.md).

| 패키지 | 타입 |
|---|---|
| std_msgs | `Header`, `String`, `Bool`, `Empty`, `ColorRGBA` |
| geometry_msgs | `Vector3`, `Point`, `Point32`, `PointStamped`, `Quaternion`, `Pose`, `Pose2D`, `PoseStamped`, `PoseWithCovariance(Stamped)`, `Twist`, `TwistStamped`, `TwistWithCovariance`, `Transform`, `TransformStamped` |
| nav_msgs | `Odometry`, `Path`, `OccupancyGrid`, `MapMetaData` |
| sensor_msgs | `LaserScan`, `JointState`, `Imu`, `Image` (`jpeg`, `rgb8`, `bgr8`, `16UC1`), `CameraInfo` (`RegionOfInterest` 포함), `PointCloud2` (`PointField` 포함), `NavSatFix` (`NavSatStatus` 포함. 고도 NaN = 모름), `Joy`, `JoyFeedback`, `BatteryState` |
| tf2_msgs | `TFMessage` |
| srf_msgs | `Audio`: 소리 한 토막 (PCM). `Mesh`, `MeshBlock`, `Index3D` ([`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp)): 색이 있는 삼각형 메시를 블록으로 나눠, 바뀐 블록만 보낸다. `make_mesh`가 메시 전체를 나눠 준다. `seq`는 메시지를 세고, 색의 alpha는 그 면이 어디서 왔는지를 말한다. `EsdfAndGradientsRequest` · `EsdfAndGradientsResponse` (서비스 `EsdfAndGradients`, 지우기 필드 없음)는 네트워크용 codec이 없다: 한 프로세스 안에서만. 네트워크에서는 위치가 블록 안에서 축마다 16비트, 법선과 색이 8비트다 |
| diagnostic_msgs | `DiagnosticArray`, `DiagnosticStatus`, `KeyValue` |
| rcl_interfaces | `Log`, 파라미터 서비스 메시지 ([`msgs/rcl_interfaces.hpp`](../include/srf_engine/msgs/rcl_interfaces.hpp)) |
| std_srvs | `SetBoolRequest/Response`, `TriggerRequest/Response` |
| SRF 전용 | `MapMarker`, `MapZone`, `MapMarkers` ([map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md)) |
| control_msgs | [`msgs/control_msgs.hpp`](../include/srf_engine/msgs/control_msgs.hpp) (`follow_joint_trajectory`) |
| nav2 / moveit | 엔진에 없다: [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (`srf_nav/msgs.hpp`), [srf-map](https://github.com/dooboostore-robotics/srf-map) (`srf_map/map_srv.hpp`), [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) (`srf_manipulation/msgs.hpp`)이 갖고 있고 네트워크용 codec도 등록한다 |

### point cloud (`cloud_io.hpp`)

- `read_cloud(cloud, points, colors)`는 `x`/`y`/`z` `FLOAT32` 필드, little endian, 모자라지 않는 데이터가 있어야 하고 아니면 `false`다. `rgb` 필드가 없으면 점은 회색이다.
- `make_cloud(points, colors, frame_id, stamp)`는 격자 모양이 아닌 cloud를 만든다(`height` 1, `point_step` 16).
- `add_viewpoints(cloud, viewpoints)` / `read_viewpoints(cloud, viewpoints)`: 카메라 여러 대를 합친 cloud에서, 점마다 어디서 봤는지(`vp_x` `vp_y` `vp_z`).
- `write_ply(path, cloud)`는 바이너리 little-endian PLY(`x y z` float, `red green blue` uchar)를 임시 파일에 쓴 뒤 이름을 바꾼다. 디스크가 가득 차면 앞의 파일이 그대로 남는다. `PlyMesh {triangles, filled}`를 주면 면도 넣는다: 마지막 `filled`개의 삼각형은 짐작한 것이고, 그 면과 그 면만 쓰는 꼭짓점에 `property uchar filled` 표시가 붙는다. `mesh_vertices`는 cloud 끝의 점 가운데 몇 개가 면만을 위해 있는지다. `read_ply`는 이 짜임만 읽는다. `PlyMesh*`를 주지 않으면 지도의 점만 돌려준다(면 전용이거나 채운 꼭짓점은 뺀다). `PlyMesh::fill`은 구멍을 어떻게 채웠는지(`none`, m 단위 지름, `full`)이고, `read_ply_faces(path)`는 헤더만 읽어 면이 몇 개인지, 채웠는지 안 채웠는지 알려 준다.
- `keyframe_cloud_io.hpp`: 저장한 지도 옆의 `keyframe_clouds.bin` 파일. keyframe과 센서마다, 보는 방향 하나에 점 하나로 솎은 센서 좌표계의 cloud와 지도에서의 6자유도 자세가 들어 있다. 쓰기는 `split_keyframe_cloud` → `pack_keyframe_cloud` → `write_keyframe_clouds`, 읽기는 `read_keyframe_clouds`, 조각조각 오는 파일은 `KeyframeCloudReader`(크기, checksum, 자세를 검사한다: 깨진 파일이면 `std::runtime_error`). srf-cartographer가 쓴다.

### 타입 이름 (`message_type_name`)

`srf_engine::msgs::message_type_name<T>()`는 `"nav_msgs/Odometry"`처럼 ROS와 같은 이름을 준다. 뷰어 패널, 로그, 오류 메시지에 쓰고, **네트워크와 bag이 타입을 가를 때도 쓴다**. 이름을 등록하지 않은 타입은 `typeid(T).name()`이 된다(컴파일러마다 다르다).

내 메시지 타입의 이름은 전역에서 짓는다:

```cpp
namespace my_robot {
struct BatteryState { double voltage = 0.0; double percent = 0.0; };
}
SRF_MESSAGE_NAME(my_robot::BatteryState, "my_robot/BatteryState")
```

한 프로세스 안에서는 어떤 C++ 타입이든 그대로 토픽으로 쓸 수 있다. 다른 프로세스로 보내거나 녹화하려면 직렬화 함수도 등록해야 한다([PeerNetwork 문서](peer-network_KO.md), [bag 문서](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md#내가-만든-메시지-타입-녹화하기)).

---

## 로그와 rosout

```cpp
logger().info("goal reached x=%.2f", x);              // printf format (use .c_str() for std::string)
logger().warn_throttle(1.0, "battery low: %.1fV", v);  // at most once per second from the same site (file:line)
logger().info_once("controller ready");                // only the first time from the same site
logger().debug("%zu ranges", n); logger().error("no scan"); logger().fatal("motor board is gone");
```

```mermaid
flowchart LR
    L["logger().warn(...)"] --> LV{"log_level 이상인가?"}
    LV -- 아니오 --> X[아무 데도 가지 않는다]
    LV -- 예 --> C["콘솔<br/>(다른 스레드가 찍는다 — 제어 루프를 막지 않는다)"]
    LV -- 예 --> R["rosout 토픽<br/>rcl_interfaces/Log: 시각 · 수준 · 노드 · 메시지 · 파일 · 함수 · 줄"]
    R --> V["srf topic echo rosout · 뷰어의 로그 탭 · bag 녹화"]
```

- 수준: `DEBUG=10`, `INFO=20`, `WARN=30`, `ERROR=40`, `FATAL=50` (Python logging과 같은 숫자). 노드마다 자기 `log_level` 파라미터로 거른다.
- 부른 자리의 **파일:줄**이 저절로 남는다(`std::source_location`).
- 자주 찍지 않게 하는 간격은 노드의 시간(`now()`)을 쓰므로 시뮬레이션 시간에서도 맞다.
- 환경 변수 `SRF_LOG_TIME`을 정하면 콘솔 줄이 벽시계 시각으로 시작한다.
- 콘솔 큐가 넘치면 버리고, 몇 개 버렸는지 다음 줄에 알린다. `FATAL`은 바로 쓴다.
- `rosout`은 `QOS_DEFAULT`로 낸다.
- 노드 밖의 코드(executor, 타이머, 네트워크, TF 같은 엔진 내부)는 같은 모양으로 콘솔에만 쓴다: `srf_engine::system_log(srf_engine::LogLevel::Warn, "srf.net", "invalid address: %s", text.c_str());`

---

## 확장 (Extension)

확장은 `srf_engine::App`에 붙는다(ROS 2 다리, bag 녹화와 재생 …). 엔진은 인터페이스만 알고, 구현과 그것이 쓰는 외부 라이브러리는 저마다의 라이브러리에 있다.

```cpp
class Extension {
 public:
  virtual void start(Context& context) = 0;  // before nodes are created: also receives latched topics nodes publish during construction (map, tf_static)
  virtual void ready() {}                    // after all nodes exist: work that must start once subscribers exist, like playback
  virtual void shutdown() = 0;               // on shutdown, before the nodes (must be safe to call more than once)
};

srf_engine::App app(create_nodes, options,
             srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(),     // connect to ROS 2
                             std::make_unique<srf::bag::Recorder>(bag)));   // record
```

확장은 보통 `context.topics().add_publish_hook(...)`(나오는 메시지를 모두 본다. 내는 스레드에서 바로 불리므로 짧게 한다)과 평범한 구독 · 내기로 일한다. SRF끼리의 연결(PeerNetwork)은 확장이 아니다. `Context::Options::network`로 켠다.

- ROS 2 다리: [ros2-bridge-srf](https://github.com/dooboostore-robotics/ros2-bridge-srf#readme)
- 녹화와 재생: [srf bag](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md)

---

## srf/util 도우미

흔한 일을 위한, 다른 것에 기대지 않는 작은 도구들이다. 헤더는 [`include/srf_engine/util/`](../include/srf_engine/util/)에 있다.

### `srf_engine::Json` — 작은 JSON ([`json.hpp`](../include/srf_engine/util/json.hpp))

웹 RPC, 옆 프로그램과의 HTTP 본문, 노드 상태 메시지(예: [scheduler](https://github.com/dooboostore-robotics/srf-scheduler/blob/main/README_KO.md)), YAML 나무가 함께 쓴다. 토픽 데이터는 바이너리를 쓰고, JSON은 드물게 오가고 사람이 읽는 자리에만 쓴다.

```cpp
#include "srf_engine/util/json.hpp"

srf_engine::Json j = srf_engine::Json::object();
j["name"] = "recycle";
j["tags"].push("a");                                   // creates the array if missing
auto parsed = srf_engine::Json::parse(R"({"x": 1.5})");       // std::optional<Json>, nullopt on failure
double x = (*parsed)["x"].as_double(0.0);              // fallback for missing keys or other types
std::string text = j.dump();
```

- 객체의 키는 **넣은 차례를 지킨다**(출력도 그 차례).
- 키 찾기는 하나씩 훑는다(작은 객체용).
- 주의: const가 아닌 `operator[]`가 준 참조는, 같은 객체에 새 키를 넣으면 못 쓰게 될 수 있다.
- 숫자는 모두 `double` 하나로 갖는다.

### `srf_engine::yaml` — YAML 일부 ↔ Json ([`yaml.hpp`](../include/srf_engine/util/yaml.hpp))

```cpp
#include "srf_engine/util/yaml.hpp"

srf_engine::Json config = srf_engine::yaml::load("maps/office/map.yaml");    // file (runtime_error if unreadable)
srf_engine::Json tree = srf_engine::yaml::parse(text);                         // syntax error: srf_engine::yaml::Error (line())
std::string out = srf_engine::yaml::dump(tree);                         // Json → YAML
srf_engine::yaml::save(tree, "schedule.yaml", "top comment\nsecond line");    // atomic save
```

- 되는 것: 블록 맵과 블록 목록, 흐름 모양 `[a, b]`와 `{k: v}`(겹쳐도 됨), `"…"`와 `'…'` 문자열, 숫자, `true`/`false`, `null`/`~`, `#` 주석.
- 안 되는 것(오류): 여러 줄 문자열(`|` `>`), anchor와 alias(`&` `*`), 태그(`!!`), 여러 문서(`---`).
- `dump`: 객체 = `key: value`(키 차례 유지), 객체나 목록이 든 목록 = `- ` 블록, 값만 든 목록 = `[a, b]`, **문자열에는 늘 따옴표를 붙인다**(`"0 9 * * *"`, 쌍점, 한국어 같은 글도 안전하다), 빈 객체 `{}`, 빈 목록 `[]`. `parse(dump(x))`는 원래 `x`와 같다.
- `save`: 임시 파일에 쓴 뒤 이름을 바꾼다 — 쓰는 도중 전원이 나가도 앞의 파일이 남는다. `header`는 맨 위에 `#` 주석으로 들어간다.

### `srf_engine::compute` — 무거운 계산용 GPU 장치 ([`compute/opencl_device.hpp`](../include/srf_engine/compute/opencl_device.hpp))

CMake가 OpenCL을 찾았을 때만 빌드된다(그때 `SRF_ENGINE_HAS_OPENCL`이 정의되고 `OpenCL::OpenCL`이 링크된다. 둘 다 public). 부탁한 것부터 시작해 **cuda → gpu → mps** 차례로 GPU를 고른다(cuda = NVIDIA 장치, gpu = AMD · Intel, mps = Apple). 아무것도 안 되면 부른 쪽이 cpu로 내려간다. srf-point-cloud-reconstruction(TSDF)과 srf-cartographer(`matcher.tracking_device`, `matcher.relocalization_device`)가 쓴다.

```cpp
#ifdef SRF_ENGINE_HAS_OPENCL
std::string log;  // why devices were skipped ("cuda device missing · …")
for (const auto& device : srf_engine::compute::opencl_devices("auto", log)) { /* device.device · device.kind · device.name — try the next one if setup fails */ }
auto first = srf_engine::compute::select_opencl_device("cuda", log);  // std::optional<OpenClDevice>
#endif
```

### 그 밖의 것

| 헤더 | 함수 | 설명 |
|---|---|---|
| [`base64.hpp`](../include/srf_engine/util/base64.hpp) | `srf_engine::base64::encode(data)`, `decode(text)` | RFC 4648 표준 글자, `=` 채움. decode는 잘못된 글자가 있으면 `nullopt`, 빈칸과 줄바꿈은 건너뛴다 |
| [`strings.hpp`](../include/srf_engine/util/strings.hpp) | `trim`, `lower` (ASCII만), `split(text, sep)` (빈 조각도 남긴다), `unquote`, `fixed(v, digits=3)`, `to_int`, `to_double` | `to_*`는 문자열 전체가 숫자일 때만 값을 준다 |
| [`http.hpp`](../include/srf_engine/util/http.hpp) | `srf_engine::http::get(url, timeout_s)`, `post_json(url, body, timeout_s)`, `post(url, content_type, body, timeout_s)` | 다른 것에 기대지 않는 HTTP/1.1 client (POSIX 소켓, **`http://` 만**). `Response{ok, status, body, error}` |
| [`args.hpp`](../include/srf_engine/util/args.hpp) | `srf_engine::Args args(argc, argv, {"--headless"})` | `--name value`, `--name=value`, 값 없는 옵션, 자리 인자. `get("--port", 9000)`, `flag`, `numbers("--size")`, `help()`, `positional()`, `unknown()` (아무도 읽지 않은 인자). 숫자가 아닌 값은 `std::invalid_argument` |
| [`env.hpp`](../include/srf_engine/util/env.hpp) | `srf_engine::env::get(name, fallback)`, `flag(name, fallback)` | 없거나 비었거나 잘못됐으면 fallback. `flag`: `0`/`false`/`off`/`no`는 false |
| [`hash.hpp`](../include/srf_engine/util/hash.hpp) | `sha1`, `sha256`, `hmac_sha256(key, msg)`, `hex`, `equal(a, b)`, `random_hex(bytes)` | 비밀값으로 메시지를 확인할 때는 `hmac_sha256`, 견줄 때는 걸리는 시간이 늘 같은 `equal`, nonce는 `random_hex`. SHA-1은 WebSocket처럼 규약이 정한 곳에만 |
| [`random.hpp`](../include/srf_engine/util/random.hpp) | `srf_engine::Random(seed)`: `uniform(lo, hi)`, `normal(mean, stddev)`, `jitter(base, fraction)`, `chance(p)`, `pick(count)`, `next_seed()` | 같은 seed면 같은 수열이라 테스트와 시뮬레이션이 똑같이 되풀이된다. 자식 객체에는 `next_seed()`를 줘서 서로 다르면서도 되풀이되게 한다 |
| [`serial.hpp`](../include/srf_engine/util/serial.hpp) | `srf_engine::serial::open_serial(port, baud)`, `close_serial`, `write_bytes`, `write_line`, `set_dtr_low`, `port_exists` | 드라이버용 직렬 포트: raw 8N1, 기다리지 않음. 9600, 57600, 115200, 230400 baud |

```cpp
#include "srf_engine/util/args.hpp"

srf_engine::Args args(argc, argv, {"--headless"});
const int port = args.get("--port", 9000);
const bool headless = args.flag("--headless");
if (args.help()) { print_usage(); return 0; }
for (const auto& bad : args.unknown()) std::fprintf(stderr, "unknown argument: %s\n", bad.c_str());
```

---

## 여러 프로세스 · 여러 컴퓨터

`Context::Options::network`(또는 `net::PeerNetworkOptions`를 받는 `App` 생성자)를 쓰면 다른 SRF 프로세스와 TCP로 토픽, 서비스, 액션, 파라미터를 주고받는다. 노드 코드는 바뀌지 않는다. 여기에 없는 서비스는 원격 peer로 가고, 원격 peer가 구독한 토픽은 그쪽으로 보낸다.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot";
network.host = "0.0.0.0";       // listen on 9100
network.port = 9100;
network.add_server("192.168.0.12", 9100);
// Security is off by default: anyone on the network may attach. With keys, only listed Apps
srf_engine::App app(create_nodes, network);
```

자세한 것(구독한 토픽만 보내기, QoS 전하기, 열쇠와 암호화, 자동 찾기, 큰 메시지 나누기 등)은 **[PeerNetwork 문서](peer-network_KO.md)** 에 있다.

---

## 더 볼 것

- [구조](architecture_KO.md) · [메시지](messages_KO.md)
- [내장 노드 목록](nodes/README_KO.md) — SLAM, 지도, 내비게이션, 안전
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README_KO.md) · [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README_KO.md) · [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md)
- [PeerNetwork](peer-network_KO.md) · [bag 녹화와 재생](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md) · [ROS 2 다리](https://github.com/dooboostore-robotics/ros2-bridge-srf/blob/main/README.md)
- 테스트가 쓰는 예이기도 하다: [`tests/`](../tests/) (`test_topics.cpp`, `test_timers.cpp`, `test_parameters.cpp`, `test_urdf.cpp`, `test_util.cpp`, `test_net.cpp`, `test_nodes.cpp`, `test_action.cpp`, `test_concurrency.cpp` …)
