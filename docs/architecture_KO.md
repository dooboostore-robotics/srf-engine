[English](architecture.md) · 한국어

# 구조

> **요약**: 라이브러리 하나, `srf_engine`. App 하나가 Context 하나와 노드들을 갖는다. 노드는 메시지를 한 번만 낸다. 구독자는 모두 같은 객체를 받고, 콜백은 노드마다 한 번에 하나씩, 함께 쓰는 작업 스레드 묶음에서 돈다. 부품마다의 쓰는 법은 [엔진 안내서](README_KO.md)에, 다른 App과의 연결은 [앱 사이 통신](peer-network_KO.md)에 있다.

## 부품

```mermaid
flowchart LR
    PUB["publish<br/>(아무 스레드)"] --> TOP["TopicRegistry<br/>토픽마다 채널 하나"]
    TS["TimeSource<br/>실제 또는 시뮬레이션"] --> TIM["TimerManager"]
    TOP --> ST["Strand<br/>노드마다 하나"]
    TIM --> ST
    ST --> EX["Executor<br/>작업 스레드들"]
    EX --> CB["노드의 콜백"]
    TOP --> HOOK["publish hook<br/>PeerNetwork · 녹화"]
```

| 부품 | 코드 | 하는 일 |
|---|---|---|
| App | `app.hpp` | Context를 만들고, 확장을 시작하고, 노드를 만들어 갖고, 맞는 차례로 치운다 |
| Context | `context.hpp` | 아래 것을 모두 갖는다. 노드는 모두 Context 하나에 속한다 |
| 노드 | `node.hpp` | 바탕 클래스: 자기가 만든 것을 기억했다가 `shutdown()`에서 없앤다. 파라미터 서비스 다섯 개, `log_level`, 토픽 스위치, `diagnostics`에 내는 자기 상태 |
| TopicRegistry | `topic.hpp` | 토픽 이름 → 채널(고정된 타입, 구독자들, latched 기록). publish hook을 부른다 |
| ServiceRegistry | `service.hpp` | 서비스 이름 → 처리 함수. 여기에 없는 이름은 PeerNetwork로 간다 |
| 액션 | `action.hpp` | `ActionServer` / `ActionClient`: 서비스 둘과 이벤트 토픽 하나 |
| ParameterManager | `parameter.hpp` | 노드마다의 값, 검사 함수, 바뀔 때의 콜백, `parameter_events` |
| Executor, Strand | `executor.hpp` | 작업 스레드들, 그리고 노드의 순서대로 도는 줄 |
| TimerManager | `time/timer.hpp` | 타이머마다의 다음 시각. 둘이 있다: App의 시계(`create_timer`)와 벽시계(`create_wall_timer`) |
| DeviceManager | `device/device_manager.hpp` | 등록된 `Device`를 저마다의 주기로 돌린다: `Sensor`(읽기)와 `Control`(읽기, 쓰기) |
| PeerNetwork | `net/net_peer.hpp` | 다른 App의 토픽, 서비스, 액션 ([자세히](peer-network_KO.md)) |
| Codec | `net/topic_codec.hpp`, `net/rpc_codec.hpp` | 메시지 타입 ↔ 바이트. 네트워크와 녹화에 쓴다 |
| 진단 | `nodes/diagnostic_aggregator_node.hpp` | 딱 하나 있는 내장 노드: [diagnostic_aggregator](nodes/diagnostic_aggregator_KO.md) |

헤더는 [`include/srf_engine/`](../include/srf_engine/) 아래에, 코드는 같은 짜임으로 [`src/`](../src/) 아래에 있다.

## 스레드

| 스레드 | 몇 개 | 언제 시작 | 하는 일 |
|---|---|---|---|
| 작업 | `executor_threads` (0 = 없음: 일을 맡긴 스레드에서 돈다) | Context와 함께 | 구독과 타이머의 콜백 |
| 타이머 스케줄러 | TimerManager마다 하나 | 첫 타이머와 함께, 실제 시간일 때만 | 다음 시각에 깨어난다. 지난번에 200 µs 안에 끝난 콜백은 노드의 줄이 비어 있으면 바로 여기서 돌고, 더 긴 것은 작업 스레드로 간다 |
| 액션 작업 | `ActionServer`마다 `workers`개 (기본 1) | server와 함께 | `execute` |
| 장치 루프 | 둘 | `context.devices().start()` | 하나는 센서를 읽고, 하나는 제어를 돈다: 모든 `read`, control hook, 모든 `write`. 시뮬레이션 시간에서는 스레드가 없다: 둘 다 시계를 움직이는 스레드에서 센서부터 돈다 |
| 콘솔 | 프로세스마다 하나 | 첫 로그 줄과 함께 | 로그 줄을 stderr에 쓴다 |
| PeerNetwork | 여러 개, 그리고 연결마다 둘 | `network`를 정했을 때 | [앱 사이 통신, 13절](peer-network_KO.md#13-스레드와-끄는-차례) |

서비스 처리 함수에는 자기 스레드가 없다. 부른 쪽의 스레드에서 돌고, 다른 App에서 부르면 PeerNetwork의 RPC 스레드에서 돈다. 자물쇠를 어떻게 해야 하는지는 [안내서](README_KO.md#줄-밖에서-도는-것-자물쇠가-필요할-수-있다)에 있다.

## 흐름

다른 노드에 구독자가 있는 메시지 하나:

```mermaid
sequenceDiagram
    participant A as 노드 A
    participant T as 채널 "scan"
    participant Q as 노드 B의 구독
    participant S as 노드 B의 strand
    participant W as 작업 스레드
    A->>T: publish(메시지)
    Note over T: latched면 기록에도 남긴다
    alt lifespan보다 오래됐거나 deadline이 맞지 않는다
        T--xQ: 큐에 넣지 않고 센다
    else
        T->>Q: shared pointer를 큐에 넣는다
        opt depth보다 많이 기다린다
            Q--xQ: 가장 오래된 것을 버린다, dropped() + 1
        end
        Q->>S: 아직 맡긴 일이 없으면 맡긴다
    end
    T->>T: publish hook (네트워크, 녹화)
    T-->>A: publish가 돌아온다
    S->>W: Executor에 일 하나
    W->>Q: 가장 오래된 메시지를 꺼낸다
    alt lifespan보다 오래 기다렸다
        W--xQ: 버리고 센다
    else
        W->>W: 콜백(메시지)
        Note over W: 예외는 찍고,<br/>다음 메시지를 처리한다
    end
    opt 노드 B가 사라진다
        S->>Q: 구독을 취소한다
        Note over S: 돌고 있는 콜백을 많아야 2초 기다린다
    end
```

처음과 다른 타입으로 내면 부른 쪽에서 예외가 난다. [꺼 둔](README_KO.md#토픽-끄고-켜기) 토픽은 채널에 닿기 전에 멈춘다.

시작과 끝에 일어나는 일은 [App의 수명](README_KO.md#app)에, 서비스 부르기는 [서비스](README_KO.md#서비스)에, goal은 [액션](README_KO.md#실행이-흐르는-길)에 있다.

## 상태

노드의 줄(strand):

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Waiting: 일이 들어온다, Executor로 일 하나가 간다
    Waiting --> Running: 작업 스레드가 집는다
    Idle --> Running: 짧은 타이머 콜백, 스케줄러 스레드에서
    Running --> Running: 다음 콜백, 기다리는 다른 것이 없다
    Running --> Waiting: 다른 노드가 기다린다, 줄 맨 뒤로 간다
    Running --> Idle: 줄이 비었다
```

한 노드에서 **Running**인 스레드는 많아야 하나다. 그래서 줄에 선 콜백은 절대 겹치지 않는다. `executor_threads = 0`이면 **Waiting**이 없다: 일을 맡긴 스레드가 줄을 돌린다. 액션 goal의 상태는 [안내서](README_KO.md#상태)에 있다.

## 메시지

모든 srf 라이브러리가 쓰는 타입이 여기에 정의되어 있다: [메시지](messages_KO.md).
