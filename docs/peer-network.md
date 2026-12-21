# Peer networking (PeerNetwork) — how robots and processes talk to each other

> In one line: **write down one address** and processes, devices and robots exchange topics, services, actions and parameters over TCP.
> No DDS, no config files, no middleware to install. Received topics are relayed to other peers so they **spread across the whole robot fleet**,
> and even when the links form a loop, **each message arrives exactly once**.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot1";
network.host = "0.0.0.0";              // listen on 9000
network.port = 9000;
network.add_server("192.168.0.12", 9000);   // and connect to this robot
srf_engine::App app(create_nodes, network);    // done. topics, services and actions now cross the network
```

This document follows the code directly ([`net_peer.cpp`](../src/net/net_peer.cpp), [`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp),
[`rpc.cpp`](../src/net/rpc.cpp), [`topic_codec.hpp`](../include/srf_engine/net/topic_codec.hpp)).
Every number (queue sizes, timeouts, …) is a constant from the code.

**Contents**

1. [Overview](#1-overview)
2. [Quick start](#2-quick-start)
3. [Connection lifecycle](#3-connection-lifecycle)
4. [Discovery](#4-discovery)
5. [Security](#5-security)
6. [Wire format (byte level)](#6-wire-format-byte-level)
7. [What gets sent — only subscribed topics](#7-what-gets-sent--only-subscribed-topics)
8. [Send scheduling — two queues per peer](#8-send-scheduling--two-queues-per-peer)
9. [Spreading across the fleet — relaying and loop prevention](#9-spreading-across-the-fleet--relaying-and-loop-prevention)
10. [Services · actions · parameters (RPC)](#10-services--actions--parameters-rpc)
11. [Handling by message kind at a glance](#11-handling-by-message-kind-at-a-glance)
12. [Validation — what is checked and dropped](#12-validation--what-is-checked-and-dropped)
13. [Threads and shutdown order](#13-threads-and-shutdown-order)
14. [Tuning (PeerNetworkOptions)](#14-tuning-peernetworkoptions)
15. [Diagnostics and troubleshooting](#15-diagnostics-and-troubleshooting)
16. [Comparison with ROS 2 (DDS)](#16-comparison-with-ros-2-dds)
17. [Limitations](#17-limitations)

---

## 1. Overview

One `PeerNetwork` per `Context`. Nodes in the same process exchange messages without touching the network at all (by pointer, no copy);
**only topics that another process subscribes to** go out over TCP.

```mermaid
flowchart LR
  subgraph R1["Robot 1 (Raspberry Pi) — srf_app"]
    direction TB
    N1["nodes<br/>lidar · nav2 · coordinator"] <-->|"same process: no copy"| T1["TopicRegistry<br/>ServiceRegistry"]
    T1 <--> P1["PeerNetwork<br/>listen :9000"]
  end
  subgraph PC["PC — web viewer · srf CLI · AI"]
    direction TB
    P2["PeerNetwork"] <--> T2["TopicRegistry"] <--> N2["viz web gateway<br/>srf topic echo"]
  end
  subgraph R2["Robot 2"]
    direction TB
    P3["PeerNetwork<br/>listen :9000"] <--> T3["TopicRegistry"] <--> N3["nodes"]
  end
  P2 <== "TCP (frames)" ==> P1
  P3 <== "TCP (frames)" ==> P1
  P1 -. "UDP 9099 beacon (every 1 s)" .-> PC
  P3 -. "UDP 9099 beacon" .-> PC
```

- **Connections are TCP**: ordered and lossless. Topics, services, actions, parameters and control messages all travel as frames, interleaved on a single connection.
- **It doesn't matter who is the server**: set `host` to listen, set `servers` to connect. Once connected, both sides are **identical peers**
  (both publish, subscribe and provide services).
- **Leave both empty** and it runs in-process only, without a network (`local-only`).

## 2. Quick start

### Robot (listening side)

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot";
network.host = "0.0.0.0";   // on all interfaces
network.port = 9000;
network.token = std::getenv("SRF_TOKEN") ? std::getenv("SRF_TOKEN") : "";   // optional: only peers with the same token
srf_engine::App app(create_nodes, network);
```

### PC (connecting side)

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "pc";
network.add_server("192.168.0.12", 9000);         // reconnects every 1 s when dropped
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive the remote cmd_vel under a different local name
srf_engine::App app(create_nodes, network);
```

### Look at it from the command line

```bash
srf discover                                 # list SRF apps on the same network (UDP beacon)
srf topic list --robot auto                  # auto-connect to the only robot and list topics
srf topic echo scan --robot 192.168.0.12:9000
srf service call prompt/submit "put the can in" --robot 192.168.0.12:9000 --timeout 60
SRF_TOKEN=... srf topic hz odom --robot auto  # a robot with a token
```

See the [srf command docs](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md) for all commands.

## 3. Connection lifecycle

```mermaid
stateDiagram-v2
  [*] --> Connected: connect() succeeds / accept()
  Connected --> HelloExchange: both sides send __hello immediately
  HelloExchange --> Rejected: version differs · token set on one side only · data before hello
  HelloExchange --> Auth: token in use
  HelloExchange --> ready: no token
  Auth --> ready: HMAC matches
  Auth --> Rejected: wrong token
  ready --> ready: topics · RPC · action events · subscription/service list updates
  ready --> Disconnected: socket error · peer closed · send failed
  Rejected --> Disconnected
  Disconnected --> Cleanup: join read/write threads (reaper)
  Cleanup --> [*]
  Disconnected --> Connected: if the peer is in servers, connect again after 1 s
```

### Handshake (sequence)

```mermaid
sequenceDiagram
  participant A as Peer A (connecting)
  participant B as Peer B (listening)
  A->>B: TCP connect
  par both sides at once
    A->>B: __hello  version=8, nonce=Na(128-bit), auth=1, name=pc, id=…
    B->>A: __hello  version=8, nonce=Nb, auth=1, name=robot, id=…
  end
  Note over A,B: different version → disconnect immediately<br/>"상대 v3, 이쪽 v4 — 같은 srf 버전으로 빌드하라"<br/>(peer v3, local v4 — build both with the same srf version)
  A->>B: __auth  hex(HMAC-SHA256(token, Nb))
  B->>A: __auth  hex(HMAC-SHA256(token, Na))
  Note over A,B: each side computes with its own nonce, constant-time compare → ready if it matches
  A->>B: __discover (my topics: name TAB type)
  A->>B: __subscribe (topics I subscribe to)
  A->>B: __services (services I provide)
  B->>A: (the same three)
  B-->>A: latched topic replay (last values B remembers for topics A subscribes to)
  Note over A,B: from now on only subscribed topics flow
```

- **Before ready**, nothing but `__hello` and `__auth` is accepted, frames are capped at 4 KiB, and the handshake must finish within 5 s (at most 16 pending inbound connections, 4 per address). Any other frame drops the connection with "인증 전에 데이터를 보냈다" (sent data before authentication).
- **The moment it becomes ready** it sends the three lists (topics, subscriptions, services), and afterwards resends them **whenever they change**
  (`__subscribe` on a new subscription, `__services` when a service appears or goes away).
- **Reconnect**: peers listed in `servers` are reconnected every 1 s when dropped. Reconnecting starts over from the handshake — latched topics (map, robot model)
  arrive again too. The listening side simply accepts the new connection.
- **Disconnect handling**: when the read thread sees a failure it `shutdown`s the socket (waking the write thread) and moves the peer to the "retired" list.
  The reaper thread joins both threads, removes the peer from the list, and only then closes the fd (so a thread still writing never writes to a reused fd number).

## 4. Discovery

A listening app (`host` set) sends a beacon to **UDP 9099 every 1 s** — once as broadcast (255.255.255.255), once to loopback for the same machine.

```
srf-beacon
version=7
name=robot
port=9000
auth=1
```

```mermaid
flowchart LR
  R["robot: announce_loop<br/>every 1 s"] -- "UDP broadcast :9099" --> L["srf discover / --robot auto<br/>listen for 1.5 s"]
  R -- "UDP 127.0.0.1:9099" --> L
  L --> D["merge duplicates by name+port<br/>(keep the real address over loopback)"]
  D --> C["connect over TCP"]
```

- `srf discover` collects beacons for 1.5 s and shows name, address, port, version and whether a token is required.
- `--robot auto` connects to the app it found **if there is exactly one**.
- To turn it off use `announce = false`; to change the port use `discovery_port`.
- **Topic discovery after connecting**: each peer's `__discover` (topic name → type) is kept. `srf topic list` and `srf bag record -a`
  call `request_remote_topics()` to send `__discover_request` and get the latest list again.

## 5. Security

| Threat | SRF's response |
|---|---|
| Anyone connects and sends commands (`cmd_vel`) | **Token (optional)**: the same `token` on both sides. HMAC-SHA256 challenge-response |
| Replaying an overheard response | A fresh 128-bit nonce per connection (`random_hex(16)`) — an old response doesn't match a new nonce |
| Overhearing the token itself | The token **never goes over the network** — only the HMAC result does |
| Recovering the token from comparison timing (timing attack) | Constant-time comparison (`srf_engine::hash::equal`) |
| Only one side sets a token and silently connects unauthenticated | Mismatched token settings are **rejected** ("상대가 토큰을 요구한다" — peer requires a token / "상대에 토큰이 설정되어 있지 않다" — peer has no token set) |
| A different version misinterprets frames | Protocol version in hello; on mismatch, disconnect with a clear message |
| Blowing up memory with a huge length | Frame length ≤ 32 MiB (`kMaxFrame`); fragment reassembly has the same cap |
| A slow peer blocks the publisher forever | Send-queue cap (4096 frames · 64 MiB) + frames that can't be dropped wait at most 2 s ([section 8](#8-send-scheduling--two-queues-per-peer)) |

```mermaid
sequenceDiagram
  participant A as A (token=T)
  participant B as B (token=T)
  B->>A: hello (nonce = Nb)
  A->>A: h = HMAC-SHA256(T, Nb)
  A->>B: __auth h   (T is never sent)
  B->>B: equal(h, HMAC-SHA256(T, Nb)) — constant time
  B-->>A: (ready if it matches, otherwise disconnect with "토큰이 맞지 않는다" — token mismatch)
```

**What it does not do — honestly**: traffic is **not encrypted (no TLS)**. The token is access control that stops accidental or casual connections.
On networks others can see (public Wi-Fi, the internet), run it over an encrypted path such as WireGuard, Tailscale or an SSH tunnel.

```bash
# same token on robot and PC (via environment variable — keep it out of code and logs)
export SRF_TOKEN=$(openssl rand -hex 16)
```

## 6. Wire format (byte level)

All integers are **little-endian**. Only **frames** flow over TCP.

### 6.1 Frame

```
┌──────────────┬──────────┬──────────────┬───────────────┬──────────┬─────────────────────┐
│ u32 length   │ u8 type  │ u16 topic_len│ topic (UTF-8) │ u8 kind  │ payload             │
│ (bytes after)│          │              │               │          │ (varies by type)    │
└──────────────┴──────────┴──────────────┴───────────────┴──────────┴─────────────────────┘
  length ≤ 32 MiB (kMaxFrame)         topic: topic name · service name · control name (__hello …)
```

| type | Name | Used for | payload |
|---:|---|---|---|
| 1 | `kFrameTopic` | web gateway → browser | message |
| 2 | `kFramePublish` | browser → web gateway (commands) | message |
| 3 | `kFramePeerTopic` | **peer topic** | 15-byte header + message ([6.2](#62-peer-topic-header-15-bytes)) |
| 4 | `kFramePeerControl` | peer control | text (line-based) ([6.4](#64-control-messages)) |
| 5 | `kFrameRpcRequest` | service request | RPC envelope ([6.5](#65-rpc-envelope)) |
| 6 | `kFrameRpcResponse` | service response | RPC envelope |
| 7 | `kFrameActionEvent` | action feedback/result | action event ([6.6](#66-action-events)) |
| 8 | `kFramePeerFragment` | fragment of a large frame | fragment header + part of the original payload ([6.7](#67-fragments)) |
| 9 | `kFramePeerTopicPacked` | **peer topic, zlib-compressed body** | QoS header + compression header + zlib data ([6.2b](#62b-compressed-peer-topic-type-9)) |

The browser (WebSocket) uses the same definition minus `length` — the numbers are assigned in one place only ([`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp))
so they never collide.

### 6.2 Peer topic header (15 bytes)

```
┌────────────┬───────────────┬────────────────────┬──────────────┬──────────────────────┐
│ u16 depth  │ u8 durability │ u64 origin         │ u32 seq      │ message (kind codec) │
│ 0=KEEP_ALL │ 1=latched     │ first publisher ID │ per origin   │                      │
└────────────┴───────────────┴────────────────────┴──────────────┴──────────────────────┘
```

- **depth · durability = the publisher's QoS as is**. The receiver does not guess QoS from the topic name; it republishes with these values.
  The send queue also holds at most this depth of the same topic ([section 8](#8-send-scheduling--two-queues-per-peer)).
- **origin · seq** = a random 64-bit ID of the process that first published it, and a sequence number within that process. Relaying never changes them ([section 9](#9-spreading-across-the-fleet--relaying-and-loop-prevention)).

### 6.2b Compressed peer topic (type 9)

Used when `compression_level` > 0, the body is at least `compression_min_size`, and the compressed result is smaller. The QoS header stays in clear, so queues can still apply depth without unpacking.

```
┌────────────────────┬──────────────┬──────────────┬──────────────┬──────────────┬──────────────────┐
│ QoS header (15 B)  │ u8 method    │ u8 n_options │ n × (u8 key, │ u32 raw_size │ zlib stream      │
│ as in 6.2          │ 1 = zlib     │ zlib: 3      │   u8 value)  │ (body bytes) │ (deflate of body)│
└────────────────────┴──────────────┴──────────────┴──────────────┴──────────────┴──────────────────┘
  options: key 1 = level · 2 = strategy · 3 = mem_level (informational; inflate ignores them)
```

The receiver inflates the body back to a type-3 frame. It checks the raw size and the zlib checksum; if either fails, the frame is dropped and never delivered. Peers that did not announce `pack=zlib` in their hello are sent type 3 instead.

### 6.3 kind — message type number

| kind | Type | kind | Type |
|---:|---|---:|---|
| 1 | Twist | 11 | Log (rosout) |
| 2 | String | 12 | PoseStamped |
| 3 | TFMessage | 13 | PoseWithCovarianceStamped |
| 4 | LaserScan | 14 | Empty |
| 5 | Imu | 15 | Bool |
| 6 | Odometry | 16 | Rpc (RPC and action frames) |
| 7 | JointState | 17 | Image |
| 8 | OccupancyGrid | 18 | ParameterEvent |
| 9 | Path | 19 | MapMarkers |
| 10 | DiagnosticArray | **64~255** | **user types** |

Kinds 20 (`DiagnosticStatus`) and 21 (`PointCloud2`) are SRF types too. Kinds 1~63 are reserved for SRF. **Register** your message **once** under a number in 64~255 and the network, bag and web all understand it (peers must use the same number):

```cpp
struct BatteryState { double voltage = 0; double percent = 0; };
SRF_MESSAGE_NAME(BatteryState, "my_robot/BatteryState")
srf_engine::net::register_topic_type<BatteryState>(
    64,
    [](srf_engine::net::RpcWriter& w, const BatteryState& m) { w.f64(m.voltage); w.f64(m.percent); },
    [](srf_engine::net::RpcReader& r, BatteryState& m) { m.voltage = r.f64(); m.percent = r.f64(); return true; });
```

A type without a codec **still works locally**; if a remote peer subscribes to that topic, it warns once ("토픽 코덱이 없어 원격으로 보내지 않는다" — no topic codec, not sending remotely).

### 6.4 Control messages

`type=4`, `topic` is the control name, the payload is text split by `\n`.

| topic | Content | When |
|---|---|---|
| `__hello` | `srf` / `version=` / `nonce=` / `auth=0\|1` / `name=` / `id=` (App id) / `pack=zlib\|none` (compression) | both sides, right after connecting |
| `__auth` | `hex(HMAC-SHA256(token, peer nonce))` | after hello, when a token is used |
| `__discover` | one `topic TAB type name` per line | right after ready, and on request |
| `__discover_request` | (none) | when the latest topic list is needed |
| `__subscribe` | one `topic TAB hops` per line (including the original names from receive_remap) | right after ready, and whenever subscriptions change |
| `__services` | one provided service name per line | right after ready, and whenever services change |

### 6.5 RPC envelope

```
u32 request_id · u8 status (0 request · 1 ok · 2 error) · str request_type · str response_type ·
u32 payload_len · payload (request/response message) · str error            (str = u32 length + bytes)
```

### 6.6 Action events

```
str goal_id · u8 has_feedback · u8 has_result · u32 len · feedback · u32 len · result · u8 status
```
The topic name is `<action>/_action/event`, so the codec (goal · feedback · result encoders) is looked up by action name.

### 6.7 Fragments

```
u32 id · u32 offset · u32 total · u8 original type · original payload[offset, offset+64KiB)
```
Only for frames larger than `fragment_threshold`. The receiver appends them in order (TCP); if an offset doesn't line up, it drops that fragment set.

## 7. What gets sent — only subscribed topics

```mermaid
flowchart TD
  P["node calls publish(topic, msg, qos)"] --> L["deliver to subscribers in the same process<br/>(no copy)"]
  P --> H["PeerNetwork publish hook"]
  H --> Q1{"does any peer subscribe to this topic?<br/>(__subscribe list)"}
  Q1 -- "no · not latched either" --> X["done — not even serialized"]
  Q1 -- "yes / latched" --> Q2{"is there a codec? (kind)"}
  Q2 -- "no" --> W["warn once (if a remote subscribed)"]
  Q2 -- "yes" --> E["encode once → shared_ptr frame"]
  E --> C["if latched, remember the last depth frames<br/>(for peers that connect later)"]
  E --> S["queue the same frame for each subscribed peer<br/>(shared, no copy)"]
```

- **Free when nobody is watching**: with no subscribed peer, it doesn't even encode. Leave the camera on, and if no viewer is watching, network traffic is 0.
- **Encode once, many peers**: the frame is shared via `shared_ptr` — ten peers still means one serialization.
- **Peers whose list hasn't arrived yet** (before `__discover`) get it anyway — so values sent right after connecting aren't missed.
- **Latched (TransientLocal)**: values that must reach late joiners, like the map, robot model and `tf_static`. The last frames, up to the publisher's depth,
  are remembered and resent **the moment a peer newly subscribes** to that topic. Topics where each publisher sends a different message, like `tf_static`, all stay within the depth.
  A latched frame **relayed** from another peer is kept per sending peer and discarded when that peer disconnects, so a later subscriber never receives stale values of a robot that is gone. It is not replayed back to the peer that sent it.
- **receive_remap**: the remote `cmd_vel` is received locally as `cmd_vel_teleop` (when subscribing, it asks for the original name).

## 8. Send scheduling — two queues per peer

Each peer has **one read thread, one write thread**, and two send queues.

```mermaid
flowchart LR
  subgraph publish thread
    F["frame"] --> D{"queue empty and<br/>≤ 64 KiB and<br/>20 µs since the last direct write?"}
  end
  D -- "yes (fast path)" --> NB["write to the socket right away, non-blocking<br/>(no delay for waking the write thread)"]
  NB -- "socket buffer full, partial write" --> PEND["remaining bytes = pending<br/>(go out first)"]
  D -- "no" --> K{"KEEP_LAST and<br/>depth frames of this topic already waiting?"}
  K -- "yes" --> DROP["drop the oldest"] --> PUSH
  K -- "no" --> PUSH{"size > fragment_threshold<br/>or this topic already in bulk?"}
  PUSH -- "small" --> SMALL["small queue (queue)"]
  PUSH -- "large" --> BULK["large queue (bulk)"]
  subgraph write thread loop
    W1["1. pending"] --> W2["2. all of the small queue (up to 256, one sendmsg)"] --> W3["3. one 64 KiB fragment from the large queue"]
  end
  SMALL --> W2
  BULK --> W3
  PEND --> W1
```

The rules, one by one:

| Rule | Why |
|---|---|
| **KEEP_LAST topics wait only up to the publisher's depth** — beyond that the oldest is dropped | Velocity commands (`QOS_COMMAND`, depth 1) send **only the latest**. Stale commands don't pile up on a slow link |
| **Counted per topic** | `tf`, written by several publishers, doesn't overwrite itself across publishers |
| **Whole-queue cap of 4096 frames · 64 MiB** — when full, droppable frames (KEEP_LAST) go first, large queue first | Memory doesn't grow without bound when the peer is slow |
| **Frames that can't be dropped (KEEP_ALL topics, RPC, control) make the publisher wait up to 2 s** — if there's still no room, drop and warn | Tries not to lose data, like ROS reliable KEEP_ALL, but a dead peer never blocks the publisher forever |
| **Small frames are batched into one `sendmsg`** (only headers are gathered; payloads aren't copied) | Fewer system calls |
| **Fast path**: if the queue is empty, the publishing thread writes directly, non-blocking. But within 20 µs of the last direct write, it goes to the queue (a burst is in progress) | Minimal latency for a single message, batching during bursts |
| **Fragmenting large frames (optional)**: anything over `fragment_threshold` is split into 64 KiB fragments; each loop does "all small frames → one fragment" | Even while a 1 MiB camera image is being sent, `cmd_vel` waits for at most one fragment |
| If the same topic is already in the large queue, it lines up behind it | Order within a topic is preserved |
| `TCP_NODELAY` · 1 s send timeout · `socket_send_buffer` (optional) | Nagle doesn't hold back small commands. A smaller kernel buffer means less waiting behind large data |

Slow-link measurement (100 Mbps, camera at 10 fps): with fragmenting + a small socket buffer, command round-trip **p99 drops from 87 ms to 30 ms** (but the median goes from 0.15 to 19 ms).
So it's off by default — turn it on for Wi-Fi robots.

## 9. Spreading across the fleet — relaying and loop prevention

A received topic frame is forwarded **as received** (no decode or re-encode) to every peer that subscribes to it, except the one it came from. It is decoded only when a local subscriber exists. So it reaches robots that aren't directly connected.

```mermaid
flowchart LR
  subgraph chain
    A1((A)) -->|"publish"| B1((B)) -->|"relay"| C1((C))
  end
  subgraph star
    H((hub)) --- X((robot1))
    H --- Y((robot2))
    H --- Z((robot3))
  end
```

When robot1 publishes, the hub receives it and relays it to robot2 and robot3 (it doesn't send it back to robot1).

### Subscriptions propagate — the robot sends once

A peer's `__subscribe` to each neighbour lists its own subscriptions **plus every other neighbour's** (split horizon), each with a hop count, and is
sent again only when it changes. So in a chain `A ← B ← C`, when C subscribes to A's camera, B asks A for it on C's behalf — even if nothing in B
subscribes — and A sends each frame **once**, to B. B forwards it to C (and D, E, … if they are connected to B).

```mermaid
flowchart LR
  A["robot A<br/>(Wi-Fi)"] -->|"camera, once"| B["PC B<br/>(wired)"]
  B -->|"camera"| C["PC C"]
  B -->|"camera"| D["PC D"]
```

This is how to keep a slow link (the robot's Wi-Fi) from carrying the same data once per viewer: **connect only one App to the robot, and
connect the rest to that App.** If C is connected to both A and B, A sends to C directly too — the duplicate is dropped on arrival, but the
Wi-Fi bandwidth is already spent.

### What about loops? — exactly once

When the links form a loop (A–B–C–A), the same message arrives by two paths. Relayed naively, it would **circle forever**. So every frame carries
**the first publisher's ID (`origin`, a random 64-bit value per process) and a sequence number (`seq`)**:

```mermaid
sequenceDiagram
  participant A
  participant B
  participant C
  A->>B: m (origin=A, seq=7)
  A->>C: m (origin=A, seq=7)
  Note over B: first time seen → publish locally → relay to C
  Note over C: first time seen → publish locally → relay to B
  B->>C: m (origin=A, seq=7)  ← original ID and seq unchanged
  C->>B: m (origin=A, seq=7)
  Note over B,C: (A, 7) already seen → drop (duplicates_dropped += 1)
  Note over A: even if it comes back to A, origin == me → drop
```

- Each peer remembers **the latest 4096 sequence numbers** per origin (`kSeenPerOrigin`). Duplicates arriving later than that are assumed not to exist.
- `PeerNetwork::duplicates_dropped()` reports how many were dropped. Without a loop it's 0; with one it grows, but **not without bound**.
- Test: [`net_peer_relay_chain_and_ring_deliver_once`](../tests/test_net.cpp) — in chain and ring, 3 messages arrive exactly
  3 times in each process, the ring drops 6 copies, and the count stops growing afterwards.
- Only the same topic isn't sent back to the peer it came from — **replies and state** produced by that message do go to the sending peer
  (e.g. a `status` topic published after receiving a remote command).

> Services, actions and parameters are routed through middle peers too — see [section 10](#10-services--actions--parameters-rpc).

### Which App sent it

Every App has a name and an id:

- `Context::name()`: `Options::name`, which is the same as `network.name`. Set either one and the other takes its value; if you set both, each keeps its own.
- `Context::id()`: a random non-zero 64-bit value, made when the Context is created. It is the `origin` written into every topic frame, and relays keep it, so it always names the App that first published.

Every hello carries `name=` and `id=`; a hello without a non-zero `id=` is rejected.

- **Inside a subscription callback or a service handler**, `srf_engine::net::message_origin()` (`srf_engine/net/origin.hpp`) returns the sender as `{id, name}`:
  - `id == 0` (`!remote()`): the message was published or the call was made inside this App.
  - The name is known only for Apps this one is directly connected to. For an App reached through a relay, the id is set and the name is empty.
  - For services, the sender is the direct peer that forwarded the call.
- **Connected Apps**: `peer_network()->peers()` returns `{name, id, endpoint}` for each.

```cpp
node.subscribe<msgs::Twist>("cmd_vel", [&](const msgs::Twist& cmd) {
  const auto from = srf_engine::net::message_origin();
  if (from.remote() && from.name != "teleop_viz") return;  // only this App, or local nodes
  drive(cmd);
});
```

The name and id are what the sender says about itself. They are good for display, logs and guarding against mistakes. They are not authentication: the token only proves "someone who knows the token".

## 10. Services · actions · parameters (RPC)

Code that calls a service is the same whether it's local or remote: `context.services().call<Req, Res>(name, request)`.

```mermaid
sequenceDiagram
  participant N as node (PC)
  participant PA as PeerNetwork (PC)
  participant PB as PeerNetwork (robot)
  participant S as service server (robot)
  N->>PA: call("map_catalog/save_map", req)
  Note over PA: no local server → go remote
  Note over PA: pick a peer that advertises this name in __services<br/>(also peers whose advertisement hasn't arrived yet)
  PA->>PB: RpcRequest (request_id=42, type names, payload)
  PB->>PB: RPC worker queue (max 256, oldest requests dropped on overflow)
  PB->>S: check types → local call
  S-->>PB: response
  PB-->>PA: RpcResponse (request_id=42, status=ok)
  PA-->>N: response (within rpc_timeout_sec, default 5 s)
```

- **Type safety**: request and response type names are sent along; if they don't match the receiver's service types, it returns a `service request type mismatch` error.
  If the response type isn't registered: `service response type is not registered`.
- **Timeout**: `rpc_timeout_sec` (default 5 s). Raise it for slow services like an LLM (`srf service call … --timeout 60`).
  Late responses are silently dropped.
- **Actions**: the same `ActionServer` / `ActionClient` API. On the network they travel as the `<action>/send_goal` and `<action>/cancel_goal` **services** +
  `<action>/_action/event` **event frames** (feedback, result). Each action name needs a registered codec (goal · feedback · result) to go remote.
- **Parameters**: the standard parameter services such as `<node>/get_parameters` and `set_parameters` take the same path (the web viewer's parameter panel).
- **Routed through middle peers**: `__services` lists the App's own services (hop 0) **plus every service its other neighbours advertise**
  (hop + 1), each with the owning App's id. A call goes to the neighbour with the fewest hops. A peer that receives a request for a service it
  doesn't host relays it toward the owner with a fresh request id, and maps the response back to the caller. So in `A ← B ← C`, C can call A's
  services, send goals to A's actions and set A's parameters.
- **Action events** (feedback, result) carry `origin · seq` like topics, go only to subscribers and are relayed and deduplicated the same way.
- **Hop limit**: subscriptions and services farther than `kMaxHops` (8) aren't advertised, and a request isn't relayed more than 8 times, so
  nothing circles in a loop while advertisements settle.
- Test: [`net_peer_relays_subscriptions_services_and_actions_through_a_middle_peer`](../tests/test_net.cpp) (chain `A ← B ← C`) and
  [`net_peer_relay_ring_calls_service_once_and_late_subscriber_gets_latched`](../tests/test_net.cpp).

## 11. Handling by message kind at a glance

| Kind | To whom | Queue | Can it be lost? | Relayed | Late joiners |
|---|---|---|---|---|---|
| Topic KEEP_LAST (sensors, commands) | subscribed peers | depth per topic, oldest dropped on overflow | yes (latest wins) | yes (once each via origin·seq) | don't get it |
| Topic KEEP_ALL | subscribed peers | never dropped; when full, publisher waits up to 2 s | if the peer is blocked for over 2 s | yes | don't get it |
| Latched topic (map, model, tf_static) | subscribed peers | same as KEEP_LAST | yes | yes | **resent** (depth frames) |
| Service request/response | the nearest peer advertising the service | never dropped (2 s wait) | timeout (5 s) | routed (up to 8 hops) | — |
| Action goal/cancel | like services | | | routed | — |
| Action feedback/result | subscribed peers | never dropped | | yes (once each via origin·seq) | — |
| Control (`__hello` …) | that peer | never dropped | | no | sent again on reconnect |
| Large frame (`> fragment_threshold`) | | large queue, 64 KiB fragments | if KEEP_LAST, large ones dropped first | yes | |

## 12. Validation — what is checked and dropped

| Check | On failure |
|---|---|
| Protocol version (hello) | disconnect + "상대 vX, 이쪽 vY — 같은 srf 버전으로 빌드하라" (peer vX, local vY — build both with the same srf version) |
| Any other frame before hello/auth | disconnect ("인증 전에 데이터를 보냈다" — sent data before authentication / "프로토콜 버전을 알리지 않았다" — did not announce a protocol version) |
| Token settings match on both sides, HMAC is correct | disconnect |
| Frame length ≤ 32 MiB (`kMaxFrame`), or ≤ 4 KiB before ready; topic length fits inside the frame | drop that connection (read failure) |
| Packed frame (type 9): unknown method, wrong size, or zlib checksum mismatch | drop the frame (a broken body is never delivered) |
| Peer topic header at least 15 bytes | drop the frame |
| Already-seen (origin, seq) · my own origin | drop the frame (`duplicates_dropped`) |
| Codec exists for kind, decode succeeds | drop the frame |
| Topic type matches the local one | pinned to the first type used — mismatch throws (same as the local rule) |
| Service request/response types | error response |
| Fragment order (offset) · total length ≤ 32 MiB | drop that fragment set |

## 13. Threads and shutdown order

```mermaid
flowchart TB
  subgraph PeerNetwork
    ACC["accept thread<br/>(when host is set, poll 200 ms)"]
    CON["connect thread<br/>(one per server, reconnect 1 s after a drop)"]
    ANN["announce thread<br/>(UDP beacon, 1 s)"]
    RPC["RPC worker<br/>(runs received service requests in order)"]
    REAP["reaper<br/>(joins threads of dropped peers)"]
    subgraph per peer
      RD["read thread<br/>read frame → on_frame"]
      WR["write thread<br/>pending → small queue → one fragment"]
    end
  end
  HOOK["publish hook (on the publishing thread)<br/>encode · enqueue · fast-path direct write"] --> WR
```

- Received topics are republished locally **on the read thread** (subscription callbacks go to the node's execution strand — [engine concepts](README.md)).
- **Shutdown order** (`shutdown`): remove publish/subscribe/service hooks → wake pending RPCs with "PeerNetwork 종료" (PeerNetwork shutting down) → RPC worker → accept and announce threads →
  close the listen socket → `close` all peers → connect threads → wait until every thread has finished → retire and join peers.

## 14. Tuning (PeerNetworkOptions)

| Name | Default | Meaning |
|---|---|---|
| `name` | `"srf"` | name carried in the beacon and hello (shown by `srf discover`) |
| `host` | `""` | address to listen on. Empty means incoming connections are not accepted (`"0.0.0.0"` = all interfaces) |
| `port` | `0` | port to listen on. 0 means an ephemeral port (check with `port()`) |
| `servers` | `[]` | peers to connect to, `"host:port"` (`add_server(host, port)`) |
| `receive_remap` | `{}` | remote topic name → local name |
| `relay` | `true` | forward received topics (and subscriptions, services, actions) to other peers. Set `false` so this App talks only to its direct peers |
| `rpc_timeout_sec` | `5.0` | how long to wait for a remote service response |
| `token` | `""` | access token. Both sides must match to connect |
| `compression_level` | `5` (0 = off) | lossless zlib of each topic body on the link (1 = fast … 9 = small). The receiver restores the exact original bytes (size and zlib checksum are verified; a mismatch drops the link, never delivers a corrupt message). Frames that do not shrink go uncompressed; a peer that cannot unpack (no `pack=1` in its hello) or has compression off (`0`: it says `pack=0`) gets none, so level 0 means no zlib on that link in either direction. Helps on slow links (WiFi, remote) with big topics (maps, point clouds); on fast wired/loopback it only costs CPU |
| `compression_min_size` | `1024` | topic bodies smaller than this (bytes) are not compressed |
| `compression` | `"zlib"` | compression method (zlib is the only one so far; the method number is in each packed frame and in hello, so others can be added later) |
| `compression_strategy` | `0` | zlib strategy: 0 default · 1 filtered · 2 huffman_only · 3 rle · 4 fixed (for highly repetitive data such as grids, 3 can be faster) |
| `compression_mem_level` | `8` | zlib memory level, 1~9 (higher is faster and uses more memory) |
| `fragment_threshold` | `0` (off) | frames larger than this are split into 64 KiB fragments (e.g. `128 * 1024`) |
| `socket_send_buffer` | `0` (OS default) | kernel send buffer (e.g. `128 * 1024`; enable together with fragmenting) |
| `announce` | `true` | UDP beacon every 1 s |
| `discovery_port` | `9099` | beacon port |

## 15. Diagnostics and troubleshooting

| Symptom | Check |
|---|---|
| Robot doesn't show up | `srf discover` — are beacons arriving? Broadcasts don't cross subnets → give the address directly with `--robot host:port` |
| "프로토콜 버전이 다르다" (protocol version differs) | build both sides from the same srf commit |
| "상대가 토큰을 요구한다" (peer requires a token) / "토큰이 맞지 않는다" (token mismatch) | set the same `SRF_TOKEN` on both sides |
| Topic doesn't arrive | Is it in `srf topic list --robot …`? Does my process **subscribe** to it? For a user type, is `register_topic_type` called on both sides (same kind)? Look for the "토픽 코덱이 없어" (no topic codec) warning in the log |
| Service timeout | Does a chain of connected Apps reach the process hosting the server (`srf graph` shows the links)? For slow services, `rpc_timeout_sec` / `--timeout` |
| Robot Wi-Fi saturates with several viewers | Each directly connected subscriber gets its own copy. Connect one wired App to the robot and the viewers to it ([section 9](#subscriptions-propagate--the-robot-sends-once)) |
| Commands are slow (together with a camera) | On Wi-Fi, enable `fragment_threshold` + `socket_send_buffer` together |
| "보내기 큐가 가득 차 KEEP_ALL 프레임을 버린다" (send queue full, dropping KEEP_ALL frame) | the peer hasn't received for over 2 s — check the link and the peer's CPU |
| Lots of traffic in a loop topology | Normal: the same message arrives by several paths and is dropped (`duplicates_dropped`). Use a star topology to reduce it |
| Want to see what's flowing | `SRF_PEER_DEBUG=1` (logs subscription lists), `srf topic hz/echo`, `srf bag record -a` |
| Which Apps are up and how they are linked | `srf graph`. Every App announces itself on the `srf/apps` topic every 2 s (name, id, links with rtt, rates and queue sizes). The full info — the topics it publishes and subscribes to, and its services — comes from the `srf/apps/<id>` service |

## 16. Comparison with ROS 2 (DDS)

| | SRF PeerNetwork | ROS 2 (DDS) |
|---|---|---|
| Configuration | one address (`host` / `servers`) | DDS vendor, domain ID, QoS XML, multicast network setup |
| Discovery | UDP beacon + direct address | SPDP/SEDP multicast (blocked on some networks) |
| Transport | everything on one TCP connection | UDP (RTPS) + retransmission, endpoints per topic |
| When nobody subscribes | not even serialized | publisher side still serializes |
| QoS propagation | depth · latch in every frame | endpoint matching (silently no data on mismatch) |
| Spreading across devices | relay + once-only via (origin, seq) | every participant connects directly to every other (N² connections) |
| Version mismatch | clear error right after connecting | silently incompatible |
| Access control | token (HMAC challenge) | SROS2 (certificates, permissions XML) |
| Encryption | none (run over a VPN) | possible with SROS2 |

Inter-process round-trip (64 B) measured on the same machine in the same container is **SRF 54 µs vs ROS 2 245 µs**; lossless throughput (1 KiB) is
**0.97 M msg/s vs 0.002 M msg/s**.

## 17. Limitations

- **No encryption** — the token is only access control. On public networks, run over a VPN or SSH tunnel.
- **One message ≤ 32 MiB** (`kMaxFrame`; fragments have the same cap; sized so a full-density 3D map cloud fits in one frame). The sender drops a larger frame (counted as dropped, one warning per peer) and keeps the connection. Split larger data yourself.
- **Strings inside messages** are `u16 length + bytes`; from 65535 bytes on, `u16 0xFFFF + u32 length + bytes` (`rpc_codec.hpp`). Peers built before this format cannot read such long strings.
- **Listens on IPv4** (listen socket is AF_INET). The connecting side can reach IPv6 addresses via `getaddrinfo`.
- **Beacons are broadcast** — visible only on the same subnet. For other networks, give the address directly.
- **At most 8 hops** (`kMaxHops`) for subscriptions, services and relayed requests.
- **No automatic topology** — each App connects where it is told (`servers`, `--robot auto` picks the robot itself). Keeping a slow link to one copy per topic is up to how Apps are connected ([section 9](#subscriptions-propagate--the-robot-sends-once)).
- **Duplicate-detection window of 4096** — an extremely late copy that hasn't returned while one origin advances 4096 sequence numbers may be received again (this doesn't happen with real-world loop latencies).

---

Related: [Engine concepts (topics, QoS, execution model)](README.md) · [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md) · [Recording and playback](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md) ·
[Web viewer (browser frames)](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web.md) · [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf/blob/main/README.md)

Source: [`include/srf_engine/net/`](../include/srf_engine/net/) · [`src/net/`](../src/net/) · tests [`tests/test_net.cpp`](../tests/test_net.cpp)
