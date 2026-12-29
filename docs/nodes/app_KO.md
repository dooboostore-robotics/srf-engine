[English](app.md) · 한국어

# app — 돌고 있는 App의 네트워크 바꾸기

> **요약**: 네트워크가 있는 모든 App에는 `app`이라는 이름의 이 노드가 있다. `network.security`가 켜져 있으면 서비스로, 다시 시작하지 않고 그 App이 붙는 서버와 그 예비, 중계를 바꾼다. 보안을 끄면 `app/add_server`만 있다. 누가 만들지 않아도 생기고, `App::nodes()`에는 나오지 않는다.

## 언제 쓰나

- 뷰어나 중앙 서버보다 로봇을 먼저 켰을 때: 어디에 붙을지 알려 준다.
- 하던 일을 멈추지 않고 로봇을 다른 중앙 서버로 옮길 때.

## 서비스

| 서비스 | 요청 → 응답 | 하는 일 |
|---|---|---|
| `app/add_server` | `ServerRequest` → `TriggerResponse` | 서버 하나에 더 붙는다. 연결되고 양쪽 열쇠가 확인되면 답하고, 안 되면 3초 안에 까닭을 답한다. 그때는 아무것도 더해지지 않는다 |
| `app/remove_server` | 같음 (`name`, 또는 `host`와 `port`) | 연결을 끊고 그 서버를 잊는다. 어느 `fallback`이 쓰고 있으면 거절한다 |
| `app/move_server` | 같음 | 새 서버에 먼저 붙고, 답하고, 옛 서버로 갈 것이 다 나간 뒤에(느린 연결이면 많아야 12초쯤) 옛 서버를 떠난다. 새 서버에 닿지 못하면 있던 자리에 그대로 있다. 붙어 있는 서버가 딱 하나일 때만 된다. 자리의 이름과 `fallback`은 그대로다 |
| `app/connect_server`, `app/disconnect_server` | 같음 (`name`, 또는 `host`와 `port`) | App이 아는 서버(`network.servers`)에 붙고, 떨어진다. 떨어져도 알고는 있다 |
| `app/return_server` | 같음 (`name`, 또는 `host`와 `port`) | 예비로 옮겨 간 App을 지금 원래 서버로 돌린다. 닿지 못하면 있던 자리에 그대로 있다 |
| `app/set_fallback` | `FallbackRequest` → `TriggerResponse` | `server`가 안 되면 대신 맡을 서버들([fallback](../peer-network_KO.md#서버가-안-될-때--fallback)). `servers`가 비면 없앤다. `server`가 비면 이 App이 자기에게 붙은 App들에게 알려 주는 것이다 |
| `app/set_relay` | `RelayRequest` → `TriggerResponse` | [중계](../peer-network_KO.md#누가-누구와-말할-수-있나--relay)를 켜고 끄고 거른다. 통째로 바뀐다 |

`srf_msgs/Server_Request`: 서버의 `host`, `port`, `public_key`(`mC4v…8Xs=`), `name`, 그리고 `connect`(더할 때 `false`면 주소만 적어 둔다). `srf_msgs/Fallback_Request`: `server`, `servers`, `silent`, `slow_over`, `slow_for`, `next`, `return_after`(초. `slow_over`가 0이면 느린 것은 보지 않는다). `srf_msgs/Relay_Request`: `enabled`, `apps`, `servers`, `all_servers`.

로봇을 다른 서버로 옮길 때:

```mermaid
sequenceDiagram
  participant P as 내 PC
  participant R as 로봇
  participant O as 옛 중앙 서버
  participant N as 새 중앙 서버
  P->>R: app/move_server (새 서버의 주소와 열쇠)
  R->>N: 붙는다. 서로 열쇠를 증명한다
  alt 3 초 안에 붙었다
    R-->>P: 성공
    R-xO: 떠난다
    Note over R,N: 토픽은 새 서버로 이어진다
  else 닿지 않거나, 열쇠가 다르거나, 받아 주지 않는다
    R-->>P: 실패와 그 까닭
    Note over R,O: 옛 서버에 그대로 있다
  end
```

- **누가 부를 수 있나**: 모든 서비스처럼 `network.clients`에 있는 App. 보안을 끄면 이 App에 닿는 누구나 `app/add_server`를 부를 수 있고(뷰어의 "나에게 붙여줘"), 나머지 서비스는 없다.
- **어느 App인가**: 모든 App에 같은 이름이 있으므로 `to`로 하나를 고른다. 여럿이 맞으면 후보와 함께 오류가 난다. `to`가 없으면 가장 가까운 App이 답한다.
- **다시 시작할 때까지만.** app.yaml은 바뀌지 않는다: 다시 시작한 App은 거기 적힌 서버에 붙는다. 옮긴 뒤에는 새 서버가 사라져도 App이 스스로 옛 서버로 돌아가지 않는다(`fallback`이 없다면).
- 그동안 App의 다른 서비스는 계속 답한다(이 서비스들은 자기 스레드가 있다).

실패하면 `success`가 false이고 `message`에 까닭이 있다. 자세한 것은 그 App의 로그에 있다.

| `message`의 첫머리 | 뜻 |
|---|---|
| 닿지 않음 | 그 주소에 연결할 수 없다 |
| 열쇠가 다름 | 서버의 열쇠가 준 것과 다르다 |
| 받아 주지 않음 | 거절됨: 이 App이 그 서버의 `clients`에 없거나, `security` / `encrypt`가 다르다 |
| 시간 초과 | 3초 안에 답을 다 받지 못했다 |
| 이미 있음 | 이미 붙는 서버 가운데 하나다 |

## 쓰는 법

```bash
srf app server move pak 192.168.0.20:9000 mC4v…8Xs= --server 192.168.0.10:9000 --config pc.yaml
srf app server remove pak 192.168.0.20:9000 --server … --config pc.yaml
srf app fallback pak leader1 leader2 --silent 3 --slow-over 0.2 --slow-for 10 --server … --config pc.yaml
srf app relay leader1 on --filter-app viz --server … --config pc.yaml
```

```cpp
namespace msgs = srf_engine::msgs;
const auto answer = context.services().call<msgs::ServerRequest, msgs::TriggerResponse>(
    "app/move_server", {"192.168.0.20", 9000, "mC4v…8Xs="}, srf_engine::net::app_named("pak"));
```

App 자신의 안에서는 `context.peer_network()->add_server({"192.168.0.20:9000", "mC4v…8Xs="})`, `remove_server("192.168.0.20:9000")`, `move_server(…)`, `connect_server("leader2")`, `disconnect_server(…)`, `set_fallback("leader1", {{{"leader2"}}})`, `set_relay(…)`. 같은 까닭으로 예외를 던지고, 보안을 끈 채로도(열쇠 없이) 된다.

## 관련 문서

- [앱 사이 통신: 보안](../peer-network_KO.md#5-보안) · [내장 노드](README_KO.md)

## 소스

- [`include/srf_engine/nodes/app_node.hpp`](../../include/srf_engine/nodes/app_node.hpp) · [`src/nodes/app_node.cpp`](../../src/nodes/app_node.cpp)
- [`src/net/net_peer.cpp`](../../src/net/net_peer.cpp) (`add_server` · `move_over` · `set_fallback` · `renew_relay`) · 테스트 [`tests/test_app_node.cpp`](../../tests/test_app_node.cpp), [`tests/test_fallback.cpp`](../../tests/test_fallback.cpp)
