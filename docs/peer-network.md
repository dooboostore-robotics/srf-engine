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
network.token = srf_engine::net::read_token_file("secrets/token");   // optional: only peers that know it may attach
srf_engine::App app(create_nodes, network);
```

### PC (connecting side)

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "pc";
network.add_server("192.168.0.12", 9000, srf_engine::net::read_token_file("secrets/robot.token"));  // that robot's token; reconnects every 1 s when dropped
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive the remote cmd_vel under a different local name
srf_engine::App app(create_nodes, network);
```

### Look at it from the command line

```bash
srf app list                                 # SRF apps on the same network (UDP beacon) and behind them
srf topic list --robot auto                  # auto-connect to the only robot and list topics
srf topic echo scan --robot 192.168.0.12:9000
srf service call prompt/submit "put the can in" --robot 192.168.0.12:9000 --timeout 60
srf topic hz odom --robot auto --token-file secrets/robot.token  # a robot with a token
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
    A->>B: __hello  version=12, nonce=Na(128-bit), auth=1, name=pc, id=…
    B->>A: __hello  version=12, nonce=Nb, auth=1, name=robot, id=…
  end
  Note over A,B: different version → disconnect immediately<br/>"상대 v3, 이쪽 v4 — 같은 srf 버전으로 빌드하라"<br/>(peer v3, local v4 — build both with the same srf version)
  A->>B: __auth  proof (role "connect")
  Note over B: constant-time compare → ready if it matches. Only then:
  B->>A: __auth  proof (role "accept")
  Note over A,B: proof = HMAC(HMAC(token, "srf link"), role · version · both ids · both nonces)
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
  R["robot: announce_loop<br/>every 1 s"] -- "UDP broadcast :9099" --> L["srf app list / --robot auto<br/>listen for 2 s"]
  R -- "UDP 127.0.0.1:9099" --> L
  L --> D["merge duplicates by App id<br/>(keep the real address over loopback)"]
  D --> C["connect over TCP"]
```

- `srf app list` collects beacons for 2 s, attaches to the Apps it can and adds the Apps behind them. An App it cannot attach to (token, protocol version) still gets a line with the reason.
- `--robot auto` connects to the app it found **if there is exactly one**.
- To turn it off use `announce = false`; to change the port use `discovery_port`.
- **Topic discovery after connecting**: each peer's `__discover` (topic name → type) is kept. `srf topic list` and `srf bag record -a`
  call `request_remote_topics()` to send `__discover_request` and get the latest list again. A topic created after connecting is announced within 2 s, and Apps in the middle pass on names they had not heard.

## 5. Security

| Threat | SRF's response |
|---|---|
| Anyone connects and sends commands (`cmd_vel`) | **Token (optional)**: an App has one `token`. Whoever connects must know it, and it handles only what is confirmed with it, however many Apps it passed through ([below](#end-to-end-what-an-app-with-a-token-accepts)) |
| An App in the middle changes, forges, repeats or redirects messages | A tag per receiving App over the sender, the topic or service, a number and the content |
| Guessing the token from what goes over the network | Tokens have at least 32 characters (`openssl rand -hex 32` gives 64). The listening side shows no proof before the other side has |
| Filling the log or the memory with false requests | An App keeps nothing for a request that does not prove the token. At most 64 half-open sessions, dropped after 5 s. The same complaint is logged once in 10 s |
| Replaying an overheard response | A fresh 128-bit nonce per connection (`random_hex(16)`) — an old response doesn't match a new nonce |
| Overhearing the token itself | Tokens and keys **never go over the network** — only HMAC results do |
| Recovering the token from comparison timing (timing attack) | Constant-time comparison (`srf_engine::hash::equal`) |
| Only one side sets a token and silently connects unauthenticated | A connection where only one side has a token is **rejected**, with the reason in the log of both Apps |
| A different version misinterprets frames | Protocol version in hello; on mismatch, disconnect with a clear message |
| Blowing up memory with a huge length | Frame length ≤ 32 MiB (`kMaxFrame`); a message put together from fragments, and an unpacked one, ≤ `max_message_size`. Memory grows with the bytes that have arrived, not with the length written in the header |
| A slow peer blocks the publisher forever | Send-queue cap (4096 frames · 64 MiB) + frames that can't be dropped wait at most 2 s ([section 8](#8-send-scheduling--two-queues-per-peer)) |

```mermaid
sequenceDiagram
  participant A as A (token=T)
  participant B as B (token=T)
  B->>A: hello (nonce = Nb)
  A->>B: hello (nonce = Na)
  A->>B: __auth proof("connect")   (T is never sent)
  B->>B: compare in constant time — wrong: disconnect with "토큰이 맞지 않는다" (token mismatch)
  B->>A: __auth proof("accept")
```

**What it does not do yet**. An App with a token logs this when it starts.

- **Camera images and point clouds can be forged** (`Image`, `PointCloud2`). They are sent only to Apps that know the token, but carry no tag, because hashing them costs too much with the hash used now. An App in the middle, or one that knows the sender's id, can put its own in their place. Every other topic, map and scan included, has a tag.
- **Nothing is encrypted.** An App in the middle and anyone on the same network can read everything. On networks others can see (public Wi-Fi, the internet), use an encrypted path such as WireGuard, Tailscale or an SSH tunnel.
- **Dropping and delaying cannot be prevented.** A held-back velocity command dies by its `lifespan` ([QoS](README.md)); a number skipped in the sequence is accepted for one second only.
- **Who knows the token is trusted fully**, and Apps that know the same token can pretend to be each other's App.
- App names, ids and links (`srf/apps`), topic and service names, and clock offsets are not confirmed.
- An App **without** a token handles what anyone sends.

### Tokens: one per listening App, in a file

- An App has **one token of its own** (`PeerNetworkOptions::token`): what others must know to connect to it.
- For **each server it connects to** it gives that server's token (`add_server(host, port, token)`). Two servers can have different tokens. Without one it connects unauthenticated; its own token is never used instead. A server that wants a token then refuses, and the log says so.
- For **an App it reaches through others** it gives that App's token (`add_app("robot", token)`, `network.apps`).
- A token is at least 32 characters long; a shorter one is an error.

```bash
mkdir -p secrets && (umask 077; openssl rand -hex 32 > secrets/token)     # make one (readable by you only, mode 600)
```

The App code reads it, either with `net::read_token_file(path)` or from `app.yaml` ([AppConfig](README.md#app-settings-appconfig-usually-configsappyaml)). A missing, empty, short or multi-line file is an error, never "no token". A file other users can read gives a warning. Command lines take `--token-file FILE`; there is no `--token` and no environment variable, because both can be read by others. The token itself never appears in logs, errors, `srf/apps` or parameters, only whether there is one. Keep `secrets/` out of git.

To change a token: write the new file on the App it belongs to and restart it (its peers are cut off), then put the new token on each App that talks to it and restart those. An App reads its token files once, at start.

### End to end: what an App with a token accepts

The token is the door of the App it belongs to. An App **with** a token handles only what is confirmed with **that** token: topics, subscriptions, services, actions and parameters, whether they come over a direct connection or through several other Apps. The Apps in the middle do not need the token and cannot use it.

| Robot (own token `T`) | |
|---|---|
| receives a command or a call from an App that knows `T` | handled |
| … from an App that does not | dropped; a call gets an error that says which setting is missing |
| publishes a topic | sent only to subscribers that know `T` |
| connects to a server with the **server's** token | that server can answer the robot's calls, and send topics the robot subscribed to *as that App's* (`subscribe(topic, callback, qos, net::app_named("center"))`). It cannot drive the robot: for that it needs `T`. An App that only shows things (a viewer) sets `receive_from_known_apps` and takes every topic of the Apps whose token it has |

So each App that commands a robot is given that robot's token:

```yaml
# app.yaml of the control center: its own door, and the keys of the robots
network:
  token_file: ../secrets/center.token
  apps:
    pak: ../secrets/pak.token            # every App named pak
    "pak#e2a643": ../secrets/one.token   # only this one
    "#e2a643": ../secrets/one.token      # only this one, whatever its name
```

> **Quote keys that start with `#`.** In YAML an unquoted `#e2a643: …` is a comment: the line disappears. When `apps` ends up empty, loading fails with an explanation, but one missing line among others is not noticed.

- Use names. An id changes each time that App starts.
- When several entries fit one App: the token used to connect to it (`servers`) comes first, then `apps` with an id, then `apps` with only a name; among equals, the first.
- When you give a token for an App that has none, or a wrong one, nothing is exchanged with it, and the log says why. It never falls back to unconfirmed messages.

**How it works.** For each App whose token it knows, an App opens a session, passed on by the Apps in the middle. It has the shape of TLS 1.3 with a pre-shared key: two fresh nonces, both ids and the token give both sides the proof that the other knows the token, and one key per direction. Every message then carries, for each receiving App, a session number, a sequence number and the first 16 bytes of HMAC-SHA256 over the kind, the topic or service name, the sequence number and the hash of the content (as the per-receiver MACs of DDS Security). Subscriptions travel inside the session, so an App without the token does not receive topics.

```mermaid
sequenceDiagram
  participant V as viz (knows T)
  participant H as App in the middle
  participant R as robot (token T)
  V->>H: open: nonce, proof
  H->>R: (passed on)
  R->>V: accept: nonce, proof
  V->>R: my subscriptions + tag
  R->>V: scan + tag for viz
  V->>R: cmd_vel + tag for robot
```

- An App that restarts gets a new id, and the others open a new session by themselves within a second or two of seeing it. Messages of the old session are worthless.
- Both sides repeat their subscriptions every 2 s. A session that is silent for 10 s is dropped.
- Cost: hashing on this scale is about 15 ms per MB on a PC. `cmd_vel` takes some 10 µs per receiving App on each side. Apps without tokens pay nothing.
- Code and tests: [`session.hpp`](../src/net/session.hpp), [`test_session.cpp`](../tests/test_session.cpp) (with a middle App that changes, strips, repeats and stores messages).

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
| 3 | `kFramePeerTopic` | **peer topic** | 43-byte header + message ([6.2](#62-peer-topic-header-43-bytes)) |
| 4 | `kFramePeerControl` | peer control | text (line-based) ([6.4](#64-control-messages)) |
| 5 | `kFrameRpcRequest` | service request | RPC envelope ([6.5](#65-rpc-envelope)) |
| 6 | `kFrameRpcResponse` | service response | RPC envelope |
| 7 | `kFrameActionEvent` | action feedback/result | action event ([6.6](#66-action-events)) |
| 8 | `kFramePeerFragment` | fragment of a large frame | fragment header + part of the original payload ([6.7](#67-fragments)) |
| 9 | `kFramePeerTopicPacked` | **peer topic, compressed body** | QoS header + options + zstd frame ([6.2b](#62b-compressed-peer-topic-type-9)) |
| 10 | `kFrameSession` | session with an App that has a token | u64 from · u64 to · u8 hops · u8 scheme (1) · u8 step (1 open · 2 accept · 3 subscriptions · 4 refuse) · content |

A topic or action event sent to **chosen Apps** (publishing to an App, or a topic of an App with a token) has them in the topic field: `topic \0` + one `u64 app id` per receiver + one 28-byte tag per receiver (`u32 session · u64 number · 16 bytes`; number 0 = no tag). An App in the middle passes it only towards the Apps listed.

The browser (WebSocket) uses the same definition minus `length` — the numbers are assigned in one place only ([`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp))
so they never collide.

### 6.2 Peer topic header (43 bytes)

```
┌────────────┬───────────────┬────────────────────┬──────────────┬──────────────────────┐
│ u16 depth  │ u8 durability │ u64 origin         │ u32 seq      │ message (kind codec) │
│ 0=KEEP_ALL │ 1=latched     │ first publisher ID │ per origin   │                      │
└────────────┴───────────────┴────────────────────┴──────────────┴──────────────────────┘
```

- **depth · durability = the publisher's QoS as is**. The receiver does not guess QoS from the topic name; it republishes with these values.
  The send queue also holds at most this depth of the same topic ([section 8](#8-send-scheduling--two-queues-per-peer)).
- After seq come three f64: **sent** (the publisher's system time when it published), **lifespan** and **deadline** (seconds, 0 = none; [QoS](README.md#lifespan-and-deadline)). The receiver turns `sent` into an age with the clock offset of the App that published it.
- The last field is **u32 node**: which node of that App published it. 0 = none (`context().topics()`, or an App that republishes another App's message). The App numbers its (node, class) pairs from 1 and never reuses a number; `__nodes` ([6.4](#64-control-messages)) tells what a number means, before the first frame that uses it. App, node and topic together do the work of the publisher GID of ROS 2.
- **origin · seq** = a random 64-bit ID of the process that first published it, and a sequence number within that process. Relaying never changes them ([section 9](#9-spreading-across-the-fleet--relaying-and-loop-prevention)).

### 6.2b Compressed peer topic (type 9)

Lossless, and on by default (`compression_level` 1). Used when the body is at least `compression_min_size` and the result is smaller. The QoS header stays in clear, so queues and Apps in the middle read it without unpacking.

```
┌────────────────────┬──────────────┬──────────────────────┬──────────────────────────────────┐
│ QoS header (43 B)  │ u8 n_options │ n × (u8 key,         │ zstd frame of the body           │
│ as in 6.2          │ 0 or 3       │      u32 value)      │ (holds raw size and a checksum)  │
└────────────────────┴──────────────┴──────────────────────┴──────────────────────────────────┘
  options (arrays only): key 1 = where the array starts in the body · 2 = record width (bytes) · 3 = word size (1, 2, 4)
```

Point clouds and raw images are **rearranged** before zstd, so that it finds what repeats. The array inside the message is a row of records (a point: `point_step` bytes; a pixel: `step / width` bytes). Each word of a record is replaced by its difference from the same word of the record before (integers, so NaN and every other bit pattern survive), zigzag-folded, and then all first bytes are stored together, all second bytes, and so on. The bytes before the array and after its last whole record stay as they are. Word size: 4 for points, 2 for `16UC1` · `mono16`, 4 for `32FC1` · `64FC1`, 1 for `rgb8` and the like, and 1 when the record width is not a multiple of it.

- Images whose `step` is 0 (`jpeg`: the bytes of a file, not pixels) are never compressed again. Depth images travel as plain `16UC1` inside this frame; the `16UC1;zlib` encoding is only for the browser and bags.
- **An App in the middle does not unpack**: it passes the frame on as it came, and unpacks only what it keeps itself (topics it subscribes to, latched values) or what goes to a peer that has compression off.
- One compression is shared by all peers a frame goes to. It runs on the publishing thread, outside the network's locks. (A frame that arrived uncompressed is compressed by the App in the middle when it passes it on.)
- The receiver refuses a frame whose raw size is over `max_message_size` (256 MiB), whose options do not fit the message, or whose zstd checksum is wrong. Only that frame is dropped, with a warning; the link stays, because the sender may be an App far behind the peer.
- Peers that say `pack=none` in their hello (`compression_level` 0) are sent type 3 instead.

Measured with real D435 data tiled to 640 × 360 (cloud 3.7 MB at 10 Hz, depth and raw colour at 30 Hz, all at once), old and new build side by side on one PC that was busy with other builds (load 13–19 on 24 threads, two runs). Median time from publish to callback:

| | off | zlib 5 (up to v12) | now |
|---|---|---|---|
| cloud · depth · colour, direct | 2 · 0.5 · 0.5 ms | 177 · 25 · 37 ms (cloud only 6.8 Hz) | 25–27 · 3 · 6 ms |
| the same through a router | 4 · 0.9 · 1 ms | 1564 · 1435 · 1450 ms (4 Hz) | 27–34 · 4–5 · 7–9 ms |
| three viewers | 3 · 0.6 · 0.7 ms | 185 · 31 · 42 ms (cloud 7 Hz) | 26–40 · 3–5 · 6–10 ms |
| publisher CPU, 1 / 3 viewers | 4 / 11 % | 249 / 258 % | 33–35 / 38–57 % |
| router CPU | 5 % | 101 % | 2–3 % |
| cloud alone over a 200 Mbit/s link | 789 ms, 6.7 Hz | 258 ms, 7.2 Hz | 96–118 ms, 10 Hz |
| 640 KB cloud at 10 Hz over 50 Mbit/s | 219 ms | 91 ms | 59 ms |

The body shrinks to 52 % (cloud), 41 % (depth) and 54 % (colour). For a 3.7 MB cloud that saves time on any link slower than about 700 Mbit/s (calculated from the numbers above); on one PC or a faster wire it costs about 20 ms per cloud, and `compression_level = 0` avoids that.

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

Kinds 20 (`DiagnosticStatus`), 21 (`PointCloud2`), 22 (`NavSatFix`), 23 (`CameraInfo`) and 24 (`nvblox_msgs/Mesh`) are SRF types too. Kinds 1~63 are reserved for SRF. **Register** your message **once** under a number in 64~255 and the network, bag and web all understand it (peers must use the same number):

```cpp
struct BatteryState { double voltage = 0; double percent = 0; };
SRF_MESSAGE_NAME(BatteryState, "my_robot/BatteryState")
srf_engine::net::register_topic_type<BatteryState>(
    64,
    [](srf_engine::net::RpcWriter& w, const BatteryState& m) { w.f64(m.voltage); w.f64(m.percent); },
    [](srf_engine::net::RpcReader& r, BatteryState& m) { m.voltage = r.f64(); m.percent = r.f64(); return true; });
```

Pass a fourth function, `to_json(std::string& out, const T&)`, to show the content in the viewers and `srf topic echo` and to export it from a bag. Use the field names of the message. A byte array is shown by size only, with `net::json_bytes(size)`: `"data": "<921600 bytes>"`, as the built-in `Image` and `PointCloud2` do.

A type without a codec **still works locally**; if a remote peer subscribes to that topic, it warns once ("토픽 코덱이 없어 원격으로 보내지 않는다" — no topic codec, not sending remotely).

### 6.4 Control messages

`type=4`, `topic` is the control name, the payload is text split by `\n`.

| topic | Content | When |
|---|---|---|
| `__hello` | `srf` / `version=` / `nonce=` / `auth=0\|1` / `name=` / `id=` (App id) / `pack=zstd\|none` (compression) | both sides, right after connecting |
| `__auth` | proof of the token ([handshake](#handshake-sequence)) | after hello, when a token is used: first the connecting side, then the listening side |
| `__apps` | one `app id TAB name` per line | right after ready (before the lists below), and when a new App is heard of |
| `__nodes` | one `app id TAB number TAB node TAB class` per line | right before ready (all that are known), and before the first frame with a new number. Passed on when new; a number once known is not changed. At most 16384 are kept, those of an App no longer reachable are dropped |
| `__discover` | one `topic TAB type name` per line | right after ready, on request, and every 2 s if there are new topics |
| `__ping` | sender's steady time (ns) | right after ready, then every 2 s |
| `__pong` | the ping's text, then the receiver's system time when it arrived and when it answers (`sim` instead when the App runs on simulated time) | answer to `__ping`; gives the round trip and the clock offset |
| `__clocks` | one `app id, offset, uncertainty, hops` per line | every 2 s: clock offsets of the Apps behind this one ([clock-sync.md](clock-sync.md)) |
| `__discover_request` | (none) | when the latest topic list is needed |
| `__subscribe` | one `topic TAB hops TAB app id` per line: the App that subscribes (including the original names from receive_remap). `srf/session` is in every list and gives the way to that App. An App with a token lists nothing else here | right after ready, and whenever subscriptions change |
| `__services` | one `service TAB hops TAB app id` per line: the App that serves it | right after ready, and whenever services change |

### 6.5 RPC envelope

```
u32 request_id · u8 status (0 request · 1 ok · 2 error · 3 still moving) · u8 packed · str request_type · str response_type ·
u32 payload_len · payload (request/response message) · str error ·            (str = u32 length + bytes)
u8 hops · u64 target App (0 = any owner) · u64 calling App · u8 tag length (0 or 28) · tag
```

`packed` = 1: the payload is a zstd frame, under the same two settings as topics ([6.2b](#62b-compressed-peer-topic-type-9)) but without the rearranging. A payload of 1 MiB or more is first tried on 64 KiB from its middle and sent as it is when that saves less than 3 % (PNG, archives). `max_message_size` limits the unpacked size on both sides, the tag covers the unpacked payload, and an App in the middle passes the payload on without unpacking it (it unpacks only for a peer that has compression off).

Measured on one PC (`compression_level` 0 → 1): a 111 MB `surface.ply` shrinks to 62 % and takes 0.72 → 1.34 s, so it saves time on links slower than about 500 Mbit/s; a 110 KB `map.pgm` shrinks to 7 %; 42 MB of PNG takes 0.27 → 0.25 s (noise). Round trip of a small call: 20 B and 900 B unchanged (0.03 ms), 2 KB 0.03 → 0.07 ms, 20 KB 0.05 → 0.25 ms.

### 6.6 Action events

```
str goal_id · u8 has_feedback · u8 has_result · u32 len · feedback · u32 len · result · u8 status
```
The topic name is `<action>/_action/event`, so the codec (goal · feedback · result encoders) is looked up by action name.

### 6.7 Fragments

```
u32 id · u32 offset · u32 total · u8 original type · original payload[offset, offset+64KiB)
```
Only for frames larger than `fragment_threshold`. The receiver appends them in order (TCP) and hands over the whole message once: one publish, one callback, also for a map of 100 MB. If an offset doesn't line up, or a newer message of that topic starts, it drops that fragment set. `PeerNetwork::incoming()` tells how much of a message has arrived (for a progress display).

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
| **Latched messages waiting to go out are never dropped for lack of room**, only replaced by a newer one of the same topic and App (also half sent); their bytes are not counted in the cap, since at most `depth` of each wait | A map, mesh or `robot_description` missed once does not come again |
| **Fragmenting large frames**: anything over `fragment_threshold` is split into 64 KiB fragments; each loop does "all small frames → one fragment", and the kernel keeps at most 128 KiB unsent (`TCP_NOTSENT_LOWAT`, Linux) | Even while a 1 MiB camera image is being sent, `cmd_vel` waits for about 200 KiB of the link instead of the whole image: with a 4 MB message on a 1 MB/s link 0.24 s, before 1.6 s (median) |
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

A peer's `__subscribe` to each neighbour lists its own subscriptions **plus every other neighbour's** (split horizon), each with the subscribing App and a hop count, and is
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

### Who may talk to whom — `relay`, `relay_filter`

An App can join the Apps connected to it. That is off by default, because with several robots it is dangerous: one robot's `cmd_vel` drives the others. Two options of the App in the middle decide what it passes on:

| `relay` | `relay_filter` | Passed on |
|---|---|---|
| `false` (default) | ignored (a warning is logged) | nothing |
| `true` | empty | everything, between all Apps |
| `true` | `{"viz"}` | only when the sending **or** the receiving App is in the list: robot ↔ viz works, robot ↔ robot is blocked. A robot that connects later is blocked too, without changing the list |

- It covers topics, latched values, subscriptions, services, parameters and actions alike.
- **What tells Apps apart always passes**, whatever the two options say: names and ids, the `srf/apps` topic and `srf/apps/<id>` service (topic lists, endpoints, links) and clock offsets. The options keep commands from mixing; they do not hide who is there.
- The decision looks at the App that first published or called and the App that finally receives, not at the direct neighbours. So a chain of such Apps (viz – router – router – robot) works the same; every App in the chain needs the option that lets the pair through.
- Entries are written like every App selection (below). An entry with an id stops matching when that App restarts; the log says so when no reachable App matches it.
- An entry between slashes is a regular expression for the **whole** App name (`std::regex_match`, ECMAScript): `"/robot.*/"` lets `robot1` through but not `my-robot1`; for a part of a name write `"/.*viz.*/"`. An empty or wrong one, or one with a back-reference, stops the App at start with an error that quotes it. Names over 256 bytes never match one. An App whose name itself begins and ends with `/` is written as `"/\/name\//"`.
- Only `relay_filter` takes a regular expression. Where a token or a receiver is chosen (`network.apps`, `to`, `from`) such text is just a name: Apps name themselves, so a wide match there would use a token with the wrong App.
- It chooses routes, it is not security: names are what each App says about itself.
- To run only such a middle App, without nodes or a screen: `srf app run router --relay-filter viz` ([srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md)).
- Tests: [`tests/test_app_select.cpp`](../tests/test_app_select.cpp).

### Choosing an App — `name`, `name#id`, `#id`

| Text | Means |
|---|---|
| `pak` | every App named `pak` |
| `pak#e2a643` | the App named `pak` whose id starts with `e2a643` |
| `#e2a643` | the App whose id starts with `e2a643` |

- `net::parse_app(text)` reads it into an `AppFilter`, `net::app_tag(name, id)` writes it. They are the only reader and writer; `relay_filter`, the `srf` command and the viewers use them.
- The id is at least 6 hexadecimal digits. Shown ids have 6, more when two known Apps would look the same. A command whose id fits two Apps is refused with the candidates.
- The id is new every time an App starts, so a written `name#id` stops matching after a restart. Use the name in files.
- An App name cannot contain `#`: creating such a Context throws.
- In a shell and in YAML a `#` at the start of a word begins a comment: quote it (`'#e2a643'`).
- `node.publish(topic, message, qos, to)` and `services().call<Req, Res>(name, request, to)` reach Apps behind a relay too: the frame carries the id of the receiver, and Apps in the middle pass it only towards that App.

### Which App and node sent it

Every App has a name and an id:

- `Context::name()`: `Options::name`, which is the same as `network.name`. Set either one and the other takes its value; if you set both, each keeps its own.
- `Context::id()`: a random non-zero 64-bit value, made when the Context is created. It is the `origin` written into every topic frame, and relays keep it, so it always names the App that first published.

Every hello carries `name=` and `id=`; a hello without a non-zero `id=` is rejected.

- **Inside a subscription callback, a service handler or an action's execute**, `srf_engine::net::message_origin()` (`srf_engine/net/origin.hpp`) returns the sender as `{id, name, node, node_class}`:
  - `id == 0` (`!remote()`): the message was published or the call was made inside this App.
  - The name is known for Apps reached through a relay too (`__apps`). It is empty for an App never heard of.
  - `node` and `node_class`: the node that published the topic message and its C++ class with namespaces (`srf_mux::TwistMuxNode`, the form of `plugin_name` in ROS 2), also for messages of this App and through relays. Empty in service handlers and actions, and for messages published without a node.
  - What a callback publishes is its own App's and node's, not the sender's of the message it handles.
  - A class is known once the constructor has finished. A node created outside `App` whose base class publishes in its constructor shows that base until it next publishes through `Node` (its diagnostics do, every 5 s).
  - For services, the sender is the App that made the call, also through relays.
- **Connected Apps**: `peer_network()->peers()` returns `{name, id, endpoint}` for each.

```cpp
node.subscribe<msgs::Twist>("cmd_vel", [&](const msgs::Twist& cmd) {
  const auto from = srf_engine::net::message_origin();
  if (from.remote() && from.name != "teleop_viz") return;  // only this App, or local nodes
  drive(cmd);
});
```

The name, id, node and class are what the sender says about itself; every App on the network can read them, as it can the topic names. They are good for display, logs and guarding against mistakes. They are not authentication: a token proves only "someone who knows the token".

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
  PA-->>N: response (within rpc_timeout_sec of the last sign of life, default 5 s)
```

- **Type safety**: request and response type names are sent along; if they don't match the receiver's service types, it returns a `service request type mismatch` error.
  If the response type isn't registered: `service response type is not registered`.
- **Timeout**: `rpc_timeout_sec` (default 5 s) without a sign of life. While a large request or answer (over `fragment_threshold`) is on its way or queued, also between Apps behind a relay, the sending App tells the waiting one every 0.2 s and the count starts again; when the link stalls or breaks the call fails `rpc_timeout_sec` later. A request or answer over `max_message_size` is refused with that reason. Raise it for slow services like an LLM (`srf service call … --timeout 60`).
  Late responses are silently dropped.
- **Actions**: the same `ActionServer` / `ActionClient` API. On the network they travel as the `<action>/send_goal` and `<action>/cancel_goal` **services** +
  `<action>/_action/event` **event frames** (feedback, result). Each action name needs a registered codec (goal · feedback · result) to go remote.
- **Parameters**: the standard parameter services such as `<node>/get_parameters` and `set_parameters` take the same path (the web viewer's parameter panel).
- **Who called**: the request carries the calling App's id, so `message_origin()` in the handler names it also through relays.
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
| Large frame (`> fragment_threshold`) | | large queue, 64 KiB fragments | if KEEP_LAST, large ones dropped first (latched: never, only replaced) | yes | |

## 12. Validation — what is checked and dropped

| Check | On failure |
|---|---|
| Protocol version (hello) | disconnect + "상대 vX, 이쪽 vY — 같은 srf 버전으로 빌드하라" (peer vX, local vY — build both with the same srf version) |
| Any other frame before hello/auth | disconnect ("인증 전에 데이터를 보냈다" — sent data before authentication / "프로토콜 버전을 알리지 않았다" — did not announce a protocol version) |
| Token settings match on both sides, HMAC is correct | disconnect |
| Frame length ≤ 32 MiB (`kMaxFrame`), or ≤ 4 KiB before ready; topic length fits inside the frame | drop that connection (read failure) |
| Packed frame (type 9): size over `max_message_size`, options that do not fit the message, or zstd checksum mismatch | drop the frame, with a warning (a broken body is never delivered) |
| Peer topic header at least 43 bytes | drop the frame |
| Already-seen (origin, seq) · my own origin | drop the frame (`duplicates_dropped`) |
| Codec exists for kind, decode succeeds | drop the frame |
| Topic type matches the local one | pinned to the first type used — mismatch throws (same as the local rule) |
| Service request/response types | error response |
| Fragment order (offset) · total length ≤ `max_message_size` | drop that fragment set (too long: with a warning) |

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
| `name` | `"srf"` | name carried in the beacon and hello (shown by `srf app list`). No `#` |
| `host` | `""` | address to listen on. Empty means incoming connections are not accepted (`"0.0.0.0"` = all interfaces) |
| `port` | `0` | port to listen on. 0 means an ephemeral port (check with `port()`) |
| `servers` | `[]` | servers to connect to, each with its own token: `add_server(host, port, token)`, or just `"host:port"` |
| `receive_remap` | `{}` | remote topic name → local name |
| `relay` | `false` | join the Apps connected to this one: pass on topics, subscriptions, services and actions between them. Off, this App talks only to its direct peers. `srf app run router` and a viewer with `--peer-port` turn it on ([section 9](#who-may-talk-to-whom--relay-relay_filter)) |
| `relay_filter` | `[]` | with `relay`: pass on only when the sending or the receiving App is in this list (`"viz"`, `"viz#e2a643"`, `"#e2a643"`, or a regular expression for the whole name: `"/robot.*/"`). Empty = all |
| `rpc_timeout_sec` | `5.0` | how long to wait for a remote service without a sign of life; time in which a large request or answer is moving does not count |
| `token` | `""` | this App's own token (32 characters or more): only what is confirmed with it is handled ([section 5](#end-to-end-what-an-app-with-a-token-accepts)) |
| `apps` | `[]` | tokens of Apps reached through others: `add_app("pak", token)` |
| `receive_from_known_apps` | `false` | for an App with a token that only shows things (the viewers set it): also receive topics confirmed only with the *sender's* token. Off, such topics reach only subscriptions that name the App |
| `compression_level` | `1` (0 = off) | lossless compression of each topic body and each service request or answer on the link, as a zstd level ([6.2b](#62b-compressed-peer-topic-type-9)). A link where either side has 0 is not compressed in either direction |
| `compression_min_size` | `1024` | topic, request and answer bodies smaller than this (bytes) are not compressed |
| `fragment_threshold` | `128 * 1024` | frames larger than this are split into 64 KiB fragments. `0` = only what does not fit in one frame |
| `max_message_size` | 256 MiB | largest message sent or received, before packing. A larger one is not sent, with an error in the log and in `network/lost` on `diagnostics` |
| `socket_send_buffer` | `0` (OS default) | kernel send buffer (e.g. `128 * 1024`; enable together with fragmenting) |
| `clock_warn_sec` | `0.05` | another App's clock is reported as off beyond this many seconds ([clock-sync.md](clock-sync.md)) |
| `announce` | `true` | UDP beacon every 1 s |
| `discovery_port` | `9099` | beacon port |

## 15. Diagnostics and troubleshooting

| Symptom | Check |
|---|---|
| Robot doesn't show up | `srf app list` — are beacons arriving? Broadcasts don't cross subnets → give the address directly with `--robot host:port` |
| "프로토콜 버전이 다르다" (protocol version differs) | build both sides from the same srf commit |
| "서버가 토큰을 요구하는데 …" (the server wants a token) / "토큰이 맞지 않는다" (token mismatch) | give that server's token: `--token-file`, or `token_file` of that entry in `network.servers` |
| "… 은 토큰이 있는 App 이다" (that App has a token), or its topics never arrive | give its token: `--token-file` when connecting to it directly, `network.apps` when it is behind another App |
| Topic doesn't arrive | `srf topic info -v <topic>`: who publishes, who subscribes, with which QoS, and what the subscriber dropped. Is it in `srf topic list --robot …`? Does my process **subscribe** to it? For a user type, is `register_topic_type` called on both sides (same kind)? Look for the "토픽 코덱이 없어" (no topic codec) warning in the log |
| Stamps look old or from the future, TF between two PCs fails | the clocks differ: see `시계` on the viewer's Apps screen and [clock-sync.md](clock-sync.md) |
| Works directly but not through an App in the middle | that App's `relay` / `relay_filter` (`srf app info <app>`) |
| Service timeout | Does a chain of connected Apps reach the process hosting the server (`srf app graph` shows the links)? For slow services, `rpc_timeout_sec` / `--timeout` |
| Robot Wi-Fi saturates with several viewers | Each directly connected subscriber gets its own copy. Connect one wired App to the robot and the viewers to it ([section 9](#subscriptions-propagate--the-robot-sends-once)) |
| Commands are slow (together with a camera) | Is `fragment_threshold` switched off (`0`)? Off Linux, also set `socket_send_buffer` |
| "보내기 큐가 가득 차 KEEP_ALL 프레임을 버린다" (send queue full, dropping KEEP_ALL frame) | the peer hasn't received for over 2 s — check the link and the peer's CPU |
| Lots of traffic in a loop topology | Normal: the same message arrives by several paths and is dropped (`duplicates_dropped`). Use a star topology to reduce it |
| Want to see what's flowing | `SRF_PEER_DEBUG=1` (logs subscription lists), `srf topic hz/echo`, `srf bag record -a` |
| Which Apps are up and how they are linked | `srf app list`, `srf app graph`. Every App announces itself on the `srf/apps` topic every 2 s (name, id, links with rtt, rates and queue sizes). The full info — the topics it publishes and subscribes to, and its services — comes from the `srf/apps/<id>` service |

## 16. Comparison with ROS 2 (DDS)

| | SRF PeerNetwork | ROS 2 (DDS) |
|---|---|---|
| Configuration | one address (`host` / `servers`) | DDS vendor, domain ID, QoS XML, multicast network setup |
| Discovery | UDP beacon + direct address | SPDP/SEDP multicast (blocked on some networks) |
| Transport | everything on one TCP connection | UDP (RTPS) + retransmission, endpoints per topic |
| When nobody subscribes | not even serialized | publisher side still serializes |
| QoS propagation | depth · latch · lifespan · deadline in every frame | endpoint matching (silently no data on mismatch) |
| Spreading across devices | relay + once-only via (origin, seq) | every participant connects directly to every other (N² connections) |
| Version mismatch | clear error right after connecting | silently incompatible |
| Access control | one token per App, confirmed end to end | SROS2 (certificates, permissions XML) |
| Encryption | none (run over a VPN) | possible with SROS2 |

Inter-process round-trip (64 B) measured on the same machine in the same container is **SRF 54 µs vs ROS 2 245 µs**; lossless throughput (1 KiB) is
**0.97 M msg/s vs 0.002 M msg/s**.

## 17. Limitations

- **No encryption**, and images and point clouds can be forged ([section 5](#5-security)). On public networks, run over a VPN or SSH tunnel.
- **One message ≤ `max_message_size`** (256 MiB before packing). Publish it whole; the network splits it and puts it together. Each App on the way holds a latched message packed (a map of 4.8 M triangles: 34 MB). What could not be sent is counted: `lost` of each link in the graph, and `network/lost` on `diagnostics` (WARN when it grew).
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
