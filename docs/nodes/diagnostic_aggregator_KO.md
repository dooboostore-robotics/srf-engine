[English](diagnostic_aggregator.md) · 한국어

# diagnostic_aggregator — 진단을 한 화면으로 모으기

> **요약**: `diagnostics`의 상태(노드 바탕 클래스가 노드마다 하나씩 내는 것, 드라이버와 시스템의 것)를 모두 모아 묶고, 더는 오지 않는 것을 **STALE**로 표시하고, `diagnostics_agg`(전체 그림)와 `diagnostics_toplevel_state`(가장 나쁜 수준 하나)를 낸다. ROS `diagnostic_aggregator`와 같은 역할이다.

## 언제 쓰나

- 뷰어, 미션, 감시 프로그램이 노드를 하나하나 보는 대신 "로봇은 괜찮은가?"를 말해 주는 메시지 **하나**를 원할 때.
- **조용해진** 노드나 장치를 알아채고 싶을 때(마지막 상태가 STALE로 남는다).

## 흐름도

```mermaid
flowchart LR
    N["모든 노드<br/>node/&lt;name&gt; (5 s)"] -- diagnostics --> A[diagnostic_aggregator]
    D["드라이버 · system_agent<br/>(opencr, lds03, …)"] -- diagnostics --> A
    A -- "diagnostics_agg<br/>(DiagnosticArray, period)" --> V[뷰어 · 미션]
    A -- "diagnostics_toplevel_state<br/>(DiagnosticStatus)" --> W[감시 프로그램]
```

## 동작

1. `diagnostics`의 `DiagnosticStatus`를 `name`별로 (가장 새것으로) 온 시각과 함께 갖고 있다.
2. `period`초마다:
   - `stale_timeout`보다 오래된 항목은 수준 **3 (STALE)** 이 된다. 지우지 않으므로 멈춘 노드도 계속 보인다. (진단을 [꺼 둔](../README_KO.md#토픽-끄고-켜기) 노드는 한 번 알리고 잊힌다. 정상으로 끝난 노드나 App도 그렇다);
   - 항목마다 `analyzers`에서 앞글자가 맞는 첫 묶음으로 들어가고, 없으면 `Other`로 간다;
   - `diagnostics_agg` = 묶음마다 요약 `/<group>`(항목 가운데 가장 나쁜 수준, 메시지 OK / Warning / Error / Stale), 그 뒤에 `/<group>/<original name>`으로 이름을 바꾼 항목들;
   - `diagnostics_toplevel_state` = 전체에서 가장 나쁜 수준을 담은 `toplevel_state` (STALE을 ERROR보다 나쁜 것으로 본다).

## 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `period` | `1.0` | `diagnostics_agg` / `diagnostics_toplevel_state`를 내는 간격(초), 0보다 커야 한다. 실행 중에 바꾸면 바로 듣는다 |
| `stale_timeout` | `15.0` | 이만큼(초) 새 소식이 없으면 STALE, 0보다 커야 한다 (노드 상태는 5초마다 온다) |
| `analyzers` | `["Nodes=node/"]` | `<group>=<name prefix>` 항목들. 먼저 맞는 것이 이긴다. 맞는 것이 없으면 → `Other` |
| `enable_diagnostics_agg` · `enable_diagnostics_toplevel_state` | `true` | 그 토픽을 낸다. 둘 다 끄면 계산도 하지 않는다 |

## 노드마다의 상태 (노드 바탕 클래스)

모든 `srf_engine::Node`는 `node_diagnostics_period`초(파라미터, 기본 5.0, 0이면 끔)마다 자기 상태를 `diagnostics`에 낸다:

| 필드 | 값 |
|---|---|
| `name` | `node/<node name>` |
| `hardware_id` | App 이름 (`Context::name()`) |
| `message` | 개수, 예: `publisher 3 · service 5 · subscriber 2` |
| `level` | 0. `deadline`을 놓쳤거나 맞지 않을 때, 또는 나이를 몰라서 `lifespan`을 지킬 수 없을 때는 1 (WARN) |
| `values` | `<kind>/<topic or service>` → 메시지 타입. kind는 `publisher` · `subscriber` · `service` · `client` · `action_server` · `action_client`. `qos/<topic>` → 구독이 받은 수, 버린 수, 놓친 수. `qos/publish/<topic>` → 내는 쪽이 놓친 deadline. 그다음 `param/<name>` → 지금 값 |

노드가 `publish` / `create_publisher` / `subscribe` / `create_service` / `call_service`를 부를 때 바탕 클래스가 적어 둔다. 액션은 노드와 함께 만들었을 때 나온다: `ActionServer<…>(*this, name, …)` / `ActionClient<…>(*this, name)` (`Context&`를 받는 생성자도 그대로 되지만 항목은 생기지 않는다). 코드에서는 `node.interfaces()`와 `node.diagnostic_status()`가 같은 자료를 준다.

## 쓰는 법

```cpp
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"

auto aggregator = std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context);  // name "diagnostic_aggregator"
```

## 관련 문서

- [내장 노드](README_KO.md)

## 소스

- [`include/srf_engine/nodes/diagnostic_aggregator_node.hpp`](../../include/srf_engine/nodes/diagnostic_aggregator_node.hpp)
- [`src/nodes/diagnostic_aggregator_node.cpp`](../../src/nodes/diagnostic_aggregator_node.cpp)
- [`src/node.cpp`](../../src/node.cpp) (노드마다의 상태)
