English · [한국어](app_KO.md)

# app — change an App's servers while it runs

> **Summary**: Every App with `network.security` on has this node, named `app`. Three services add, remove or move the servers the App connects to, without a restart. Nobody creates it, and it is not in `App::nodes()`.

## When to use

- A robot started before the viewer or router it should report to: tell it where to connect.
- Moving a robot from one router to another without stopping what it does.

## Services

| Service | Request → answer | What it does |
|---|---|---|
| `app/add_server` | `ServerRequest` → `TriggerResponse` | connects to one more server. Answers once the connection is made and both keys are proved, or with the reason within 3 s; then nothing is added |
| `app/remove_server` | same (`public_key` is not looked at) | disconnects and does not reconnect |
| `app/move_server` | same | connects to the new server first, answers, and then leaves the old one, once what still waits for it has gone out (at most about 12 s, on a slow link). When the new one cannot be reached the App stays where it is. Only with exactly one server |

`srf_msgs/Server_Request`: `host`, `port` and `public_key` (`srf-key:…`) of the server.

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

- **Who may call**: the Apps in `network.clients`, as for every service. With security off the node does not exist.
- **Which App**: every App has these names, so choose one with `to`. When several fit, the call is an error with the candidates. Without `to` the nearest App answers.
- **Until the restart.** app.yaml is not changed: a restarted App connects to the servers written there. After a move the App does not go back to the old server by itself, even if the new one goes away.
- The other services of the App are answered meanwhile (these three have a thread of their own).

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
srf app server move pak 192.168.0.20:9000 srf-key:… --server 192.168.0.10:9000 --config pc.yaml
srf app server remove pak 192.168.0.20:9000 --server … --config pc.yaml
```

```cpp
namespace msgs = srf_engine::msgs;
const auto answer = context.services().call<msgs::ServerRequest, msgs::TriggerResponse>(
    "app/move_server", {"192.168.0.20", 9000, "srf-key:…"}, srf_engine::net::app_named("pak"));
```

Inside the App itself: `context.peer_network()->add_server({"192.168.0.20:9000", "srf-key:…"})`, `remove_server("192.168.0.20:9000")`, `move_server(…)`. They throw with the same reasons, and work with security off too (without a key).

## Related

- [Peer network: security](../peer-network.md#5-security) · [Built-in nodes](README.md)

## Source

- [`include/srf_engine/nodes/app_node.hpp`](../../include/srf_engine/nodes/app_node.hpp) · [`src/nodes/app_node.cpp`](../../src/nodes/app_node.cpp)
- [`src/net/net_peer.cpp`](../../src/net/net_peer.cpp) (`add_server` · `remove_server` · `move_server`) · tests [`tests/test_app_node.cpp`](../../tests/test_app_node.cpp)
