English · [한국어](app_KO.md)

# app — change an App's network while it runs

> **Summary**: Every App with a network has this node, named `app`. With `network.security` on its services change the servers the App connects to, their fallbacks and the relay, without a restart. With security off only `app/add_server` is there. Nobody creates it, and it is not in `App::nodes()`.

## When to use

- A robot started before the viewer or router it should report to: tell it where to connect.
- Moving a robot from one router to another without stopping what it does.

## Services

| Service | Request → answer | What it does |
|---|---|---|
| `app/add_server` | `ServerRequest` → `TriggerResponse` | connects to one more server. Answers once the connection is made and both keys are proved, or with the reason within 3 s; then nothing is added |
| `app/remove_server` | same (`name`, or `host` and `port`) | disconnects and forgets the server. Refused while a `fallback` names it |
| `app/move_server` | same | connects to the new server first, answers, and then leaves the old one, once what still waits for it has gone out (at most about 12 s, on a slow link). When the new one cannot be reached the App stays where it is. Only when attached to exactly one server. The place keeps its name and `fallback` |
| `app/connect_server`, `app/disconnect_server` | same (`name`, or `host` and `port`) | attaches to a server the App knows (`network.servers`), and leaves it. The App still knows it |
| `app/return_server` | same (`name`, or `host` and `port`) | the App moved to a fallback: back to the first server now. When it cannot be reached the App stays where it is |
| `app/set_fallback` | `FallbackRequest` → `TriggerResponse` | the servers that take over when `server` fails ([fallback](../peer-network.md#when-a-server-fails--fallback)). No `servers`: none any more. Empty `server`: what this App tells the Apps attached to it |
| `app/set_relay` | `RelayRequest` → `TriggerResponse` | [the relay](../peer-network.md#who-may-talk-to-whom--relay) on or off, with its filter. Replaces all of it |

`srf_msgs/Server_Request`: `host`, `port`, `public_key` (`mC4v…8Xs=`) and `name` of the server, and `connect` (adding with `false` only notes the address). `srf_msgs/Fallback_Request`: `server`, `servers`, `silent`, `slow_over`, `slow_for`, `next`, `return_after` (seconds; `slow_over` 0: slowness is not watched). `srf_msgs/Relay_Request`: `enabled`, `apps`, `servers`, `all_servers`.

Moving a robot to another server:

```mermaid
sequenceDiagram
  participant P as my PC
  participant R as robot
  participant O as old server
  participant N as new server
  P->>R: app/move_server (address and key of the new server)
  R->>N: attach, both prove their keys
  alt attached within 3 s
    R-->>P: success
    R-xO: leave
    Note over R,N: topics go on through the new server
  else not reachable, other key or refused
    R-->>P: failed, with the reason
    Note over R,O: stays with the old server
  end
```

- **Who may call**: the Apps in `network.clients`, as for every service. With security off anyone who reaches the App may call `app/add_server` (the viewers' "Connect to me"), and the other services do not exist.
- **Which App**: every App has these names, so choose one with `to`. When several fit, the call is an error with the candidates. Without `to` the nearest App answers.
- **Until the restart.** app.yaml is not changed: a restarted App connects to the servers written there. After a move the App does not go back to the old server by itself, even if the new one goes away (unless it has a `fallback`).
- The other services of the App are answered meanwhile (these have a thread of their own).

When it fails, `success` is false and `message` says why. The log of the App has the details.

| `message` starts with | Meaning |
|---|---|
| 닿지 않음 | not reachable |
| 열쇠가 다름 | the server has another key |
| 받아 주지 않음 | refused: this App is not in that server's `clients`, or `security` / `encrypt` differ |
| 시간 초과 | no complete answer within 3 s |
| 이미 있음 | already one of the servers |

## Usage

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

Inside the App itself: `context.peer_network()->add_server({"192.168.0.20:9000", "mC4v…8Xs="})`, `remove_server("192.168.0.20:9000")`, `move_server(…)`, `connect_server("leader2")`, `disconnect_server(…)`, `set_fallback("leader1", {{{"leader2"}}})`, `set_relay(…)`. They throw with the same reasons, and work with security off too (without a key).

## Related

- [Peer network: security](../peer-network.md#5-security) · [Built-in nodes](README.md)

## Source

- [`include/srf_engine/nodes/app_node.hpp`](../../include/srf_engine/nodes/app_node.hpp) · [`src/nodes/app_node.cpp`](../../src/nodes/app_node.cpp)
- [`src/net/net_peer.cpp`](../../src/net/net_peer.cpp) (`add_server` · `move_over` · `set_fallback` · `renew_relay`) · tests [`tests/test_app_node.cpp`](../../tests/test_app_node.cpp), [`tests/test_fallback.cpp`](../../tests/test_fallback.cpp)
