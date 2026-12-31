English · [한국어](peer-network_KO.md)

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
// Security is off by default: anyone on the network may attach and send commands. With keys, only listed Apps attach (section 5)
srf_engine::App app(create_nodes, network);    // done. topics, services and actions now cross the network
```

This document follows the code directly ([`net_peer.cpp`](../src/net/net_peer.cpp), [`send_queue.hpp`](../src/net/send/send_queue.hpp), [`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp),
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
network.security = true;    // only the Apps below may attach (section 5)
network.secret_key = srf_engine::net::read_secret_key_file("secrets/robot.key");   // this App's key
network.add_client("pc", "mC4v…8Xs=");                                      // and who may attach: the name and public key of each App
srf_engine::App app(create_nodes, network);
```

### PC (connecting side)

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "pc";
network.security = true;    // on both sides, or they do not attach
network.secret_key = srf_engine::net::read_secret_key_file("secrets/pc.key");
network.add_server("192.168.0.12", 9000, "mC4v…8Xs=");  // that robot's public key; reconnects every 1 s when dropped
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive the remote cmd_vel under a different local name
srf_engine::App app(create_nodes, network);
```

### Look at it from the command line

```bash
srf app list                                 # SRF apps on the same network (UDP beacon) and behind them
srf topic list --server auto                  # auto-connect to the only App and list topics
srf topic echo scan --server 192.168.0.12:9000
srf service call prompt/submit "put the can in" --server 192.168.0.12:9000 --timeout 60
srf topic hz odom --server auto --secret-key-file secrets/pc.key --server-public-key mC4v…8Xs=  # an App that lists its clients
```

See the [srf command docs](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md) for all commands.

## 3. Connection lifecycle

```mermaid
stateDiagram-v2
  [*] --> Connected: connect() succeeds / accept()
  Connected --> HelloExchange: both sides send __hello immediately
  HelloExchange --> Rejected: version differs · security on one side only · encryption on one side only · data before hello
  HelloExchange --> Auth: keys in use
  HelloExchange --> ready: no keys
  Auth --> ready: both sides proved their key
  Auth --> Rejected: name not listed · another key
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
    A->>B: __hello  version=20, auth=1, name=pc, id=…, encrypt=1, key=(public)
    B->>A: __hello  version=20, auth=1, name=robot, id=…, encrypt=1, key=(public)
  end
  Note over A,B: different version → disconnect immediately<br/>"상대 v19, 이쪽 v20 — 같은 srf 버전으로 빌드하라"<br/>(peer v19, local v20 — build both with the same srf version)
  A->>B: __auth 1  (Noise IK, only the holder of B's key can read it)
  Note over B: is this name listed with this key? If not, disconnect without an answer
  B->>A: __auth 2  (proves B's key)
  A->>B: __auth 3  (proves that A is here now, not a recording) — from here on encrypted
  Note over A,B: without keys the three __auth messages are left out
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
- **Changing servers while running**: `add_server`, `remove_server`, `move_server`, `connect_server` and `disconnect_server` of `PeerNetwork`, or from another App the services of [the `app` node](nodes/app.md). Until the next restart; app.yaml stays as it is.
- **Reconnect**: a server is reconnected every 1 s when dropped, or another one takes its place ([`fallback`](#when-a-server-fails--fallback)). Reconnecting starts over from the handshake — latched topics (map, robot model)
  arrive again too. The listening side simply accepts the new connection.
- **Disconnect handling**: when the read thread sees a failure it `shutdown`s the socket (waking the write thread) and moves the peer to the "retired" list.
  The reaper thread joins both threads, removes the peer from the list, and only then closes the fd (so a thread still writing never writes to a reused fd number).

## 4. Discovery

A listening app (`host` set) sends a beacon to **UDP 9099 every 1 s** — once as broadcast (255.255.255.255), once to loopback for the same machine. An app open only to this machine (`host: 127.0.0.1`) sends it to loopback only.

```
srf-beacon
version=7
name=robot
port=9000
auth=1
```

```mermaid
flowchart LR
  R["robot: announce_loop<br/>every 1 s"] -- "UDP broadcast :9099" --> L["srf app list / --server auto<br/>listen for 2 s"]
  R -- "UDP 127.0.0.1:9099" --> L
  L --> D["merge duplicates by App id<br/>(keep the real address over loopback)"]
  D --> C["connect over TCP"]
```

- `srf app list` collects beacons for 2 s, attaches to the Apps it can and adds the Apps behind them. An App it cannot attach to (keys, protocol version) still gets a line with the reason.
- `--server auto` connects to the app it found **if there is exactly one**.
- To turn it off use `announce = false`; to change the port use `discovery_port`.
- **Topic discovery after connecting**: each peer's `__discover` (topic name → type) is kept. `srf topic list` and `srf bag record -a`
  call `request_remote_topics()` to send `__discover_request` and get the latest list again. A topic is announced when its App first publishes it (new ones are gathered for 20 ms), at the latest 2 s after it was created, and relay Apps pass on names they had not heard.

## 5. Security

Security is one switch, `network.security` in app.yaml (`PeerNetworkOptions::security`), and it is **off by default: anyone on the same network can attach and send commands**. An App that listens beyond this PC says so in one warning when it starts.

| `security` | Who may attach | Connections |
|---|---|---|
| `true` | only the Apps in `clients`. **An empty list lets nobody in**; the App starts and says so in the log | both sides prove their keys, encrypted |
| `false`, or not written | anyone who reaches the port, and anyone may send commands. The log says "보안 꺼짐" (security off), as a warning when the App listens beyond this PC | not confirmed, plain text |

- Off, the keys and lists in the file are not used, but they may stay there, so the switch can be turned back on. An App that has `secret_key_file`, `clients`, `apps` or `encrypt` written, even empty (`clients: []`), or a server's `public_key`, but no `security` line does not start and says why (`add_server` with a key in a running App throws the same error): write `true` or `false`, so that nobody believes a door is locked that is not.
- **Both sides must agree.** An App that is on and one that is off do not attach to each other, and both logs say which side is off. Nothing is lowered silently. A relay is no exception: a router between Apps that are on needs a key and a `clients` list too.
- On, every server needs its `public_key`; one without it is an error at start that names the server.
- There is no exception for 127.0.0.1: a viewer or router on this PC may pass on what comes from outside.
- **Security is per App, by intent.** An App in `clients` may do everything: there are no permissions per topic, service or action.
- A program that only attaches (the `srf` commands, a viewer without `--peer-port`) goes by what it is given: on when it gets a key (`--secret-key-file`, `--server-public-key`, `--app-public-key`) or `--config` has any of these fields, off when it gets none. A program that opens a door (`srf app run router`, a viewer with `--peer-port`) follows the rule above; `--security on|off` overrides the file.

- With security off there is no remote shell, and of the services of the [`app` node](nodes/app.md) only `app/add_server` is there: anyone who reaches the App may ask it to connect to one more App, such as their viewer. Removing or moving servers, fallbacks and the relay need security on.

To turn it on, for each robot:

1. On the robot: `srf key new secrets/robot.key`. The secret key stays there; only the public key it prints travels.
2. On the PC: `srf key new secrets/pc.key`. Write its public key into `clients` in the robot's app.yaml.
3. Write the robot's public key as `public_key` into `servers` in the PC's app.yaml.
4. Write `security: true` and `secret_key_file` into both, and start both again. With only one side on they do not attach.

With security on, every App has a **key pair**, as with SSH, and the listening App lists who may attach.

### Keys: one pair per App

```bash
srf key new secrets/robot.key    # on the machine it is for; prints the public key
srf key show secrets/robot.key   # prints the public key again
```

- The **secret key** stays in that one file (one line, `secret_key:…`, mode 600; the App refuses to start when others can read it). It is never sent, never copied to another machine, and never appears in logs, errors, `srf/apps`, parameters or on a command line. Keep `secrets/` out of git.
- The **public key** (44 characters, `mC4v…8Xs=`) is not a secret. It goes into the yaml of the other side. A secret key written there by mistake is refused, without printing it.
- The Apps of one machine and user can share one key file.

```yaml
# app.yaml of the robot
network:
  secret_key_file: ../secrets/robot.key
  security: true                             # off when not written. false: anyone may attach, the rest is not used
  clients:                                   # who may attach. Empty: nobody
    - {name: pc, public_key: "mC4v…8Xs="}
    - {name: "/srf_.*/", public_key: "mC4v…8Xs="}                       # srf commands and viewers of that PC
    - {name: viz, public_key: ["mC4v…8Xs=", "mC4v…8Xs="]}               # the same App on two machines
```
```yaml
# app.yaml of the PC
network:
  secret_key_file: ../secrets/pc.key
  security: true                                                        # on both sides, or they do not attach
  servers:
    robot: {host: 192.168.0.12, port: 9100, public_key: "mC4v…8Xs=", connect: true}
  apps:                                                                 # Apps reached through others
    pak: "mC4v…8Xs="
```

- **The first line whose name fits decides.** `name` is one text or a list: `["viz", "/srf_.*/"]`. A name between slashes is a [regular expression](#choosing-apps-and-nodes) for the whole name. When the key is not one of that line's keys the App is refused, and lines further down are not tried. Put exact names above wide expressions; an exact name hidden by a line above it is an error at start.
- `{name: "/.*/", public_key: …}` alone means: every App that has this key, whatever its name. That is one key for one machine, and one line of yaml.
- **To throw an App out**, delete its line and restart the listening App. The others are not affected and nothing has to be copied around.
- An unknown name and a wrong key look the same from outside. The reason is in the log of the listening App, with the public key the other side used. Compare that with `srf key show` on that machine before adding it; do not copy it from the log blindly.
- A server whose key differs from the `public_key` written for it is refused. The log names the server and the public key it showed, never the value written in the yaml: that could be a secret key put there by mistake.
- Command lines take `--secret-key-file FILE` and `--server-public-key mC4v…8Xs=`.

**Files from before protocol 19** do not open as they are. The keys themselves stay the same, so nobody needs a new one. On every machine:

1. Stop the App.
2. Install the new version. Do this on all machines: versions do not mix, and the old `srf` does not read the changed file.
3. Change the word in front of the secret key. This does not show the key and keeps the mode of the file: `sed -i 's/^srf-secret-key:/secret_key:/' secrets/robot.key`
4. In `app.yaml` rename `key_file` to `secret_key_file`, and take `srf-key:` off the front of every public key.
5. `srf key show secrets/robot.key` prints the public key: it must be the one the other machines have in their yaml. Then start the Apps.

From making the keys to being attached:

```mermaid
sequenceDiagram
  participant V as laptop
  participant R as robot
  Note over V,R: once: make a key on each side with srf key new<br/>the secret key stays in that machine's secret_key_file
  V-->>R: the laptop's public key goes into the robot's list (clients)
  R-->>V: the robot's public key goes into the laptop's settings (servers)
  Note over V,R: every time they attach
  V->>R: my name, and proof that the key is mine
  alt name and key match the list
    R->>V: proof that I am that robot
    Note over V,R: attached, encrypted from here on
  else not in the list, or another key
    R-xV: closes the connection
    Note over R: its log says why
    Note over V: log: closed without being accepted,<br/>check clients
  end
```

### What is protected

| Threat | SRF's response |
|---|---|
| Anyone connects and sends commands (`cmd_vel`) | `clients`: only listed Apps attach, and only what they sent is handled, however many Apps it passed through ([below](#end-to-end-what-an-app-with-clients-accepts)) |
| A listed App (a phone) calls itself another one (`pc`) | The name belongs to its line's keys. The id an App uses is tied to the name it proved, so it cannot speak as another App's id either. Half of an id comes from the App's public key, and an App that attaches with an id that does not fit its key is refused |
| A listed App announces an App that does not exist as `robot` | A call to `robot` goes to the one whose key is confirmed |
| A listed App asks and never reads the answers | The connection is closed when 4096 control frames (or 16 MiB of them) wait |
| A fake server at the robot's address | It cannot prove the robot's key: nothing is sent to it, not even this App's name |
| Reading the network | A confirmed connection is encrypted (`encrypt`, on by default). Still visible: addresses, sizes and timing, the UDP beacon, and the name, id and public key in `__hello` |
| Changing, dropping, repeating or reordering bytes on the way | The connection breaks, and is made again (with `encrypt`; see below for `encrypt: false`) |
| Switching the encryption off on the way | Both hellos are part of what is proved. Different `encrypt` settings are refused, never lowered |
| Recording today, stealing a key file later | The keys of each connection are made fresh and thrown away, so recordings stay closed |
| A relay App changes, forges, repeats or redirects messages | A tag per receiving App over the sender, the topic or service, a number and the content |
| Replaying a recorded connection or session | The one who opens must answer a fresh key of the other side before anything counts |
| Filling the log or the memory with false requests | An App keeps nothing for a request from an App that is not listed. At most 64 half-open sessions per line, dropped after 5 s. The same complaint is logged once in 10 s |
| Blowing up memory with a huge length | Frame length ≤ 32 MiB (`kMaxFrame`); a message put together from fragments, and an unpacked one, ≤ `max_message_size`. Memory grows with the bytes that have arrived, not with the length written in the header |
| A slow peer blocks the publisher forever | Send-queue cap (4096 frames · 64 MiB) + frames that can't be dropped wait at most 2 s ([section 8](#8-send-scheduling--two-queues-per-peer)) |

**What it does not do.** An App with security on logs the first two when it starts.

- **A relay App reads everything it passes on.** Encryption is between neighbours: a router decrypts and encrypts again. Run it on a machine you trust.
- **A relay App can change the content of camera images and point clouds** (`Image`, `PointCloud2`). Their tag covers who sent them, topic, number and time, but not the pixels or points, because hashing those costs too much. Between neighbours the encryption protects them. Every other topic, map and scan included, is covered whole.
- **Dropping and delaying cannot be prevented.** A held-back velocity command dies by its `lifespan` ([QoS](README.md)); a number skipped in the sequence is accepted for one second only.
- **Whoever has a key file is that App.** Apps that share a key, or a line, can pretend to be each other, id included. There are no permissions per topic, on purpose: security is per App, and a listed App may do everything.
- App names, ids and links (`srf/apps`), topic and service names, and clock offsets are not confirmed.
- **With `encrypt: false`** the handshake still proves the keys, but the bytes after it are open. Someone on the network path can then do what a relay App can: read everything, change the content of images and point clouds, drop and delay, and announce false App names, links, topics and services. Forging a command, a call or a subscription is still not possible: those carry tags.
- With `security: false` an App handles what anyone sends.

### End to end: what an App with `clients` accepts

An App with security on handles only what comes, confirmed, from an App in that list: topics, subscriptions, services, actions and parameters, whether they come over a direct connection or through several other Apps. The relay Apps have keys and lists of their own, for who may attach to them, but cannot forge what they pass on.

| Robot (with `clients`) | |
|---|---|
| receives a command or a call from a listed App | handled |
| … from any other App | dropped; a call gets an error that says which setting is missing |
| publishes a topic | sent only to listed subscribers |
| connects to a server | that server can answer the robot's calls, and send topics the robot subscribed to *as that App's* (`subscribe(topic, callback, qos, net::app_named("center"))`). It cannot drive the robot: for that it must be in the robot's `clients`. An App that attaches in order to see and command (a viewer, a detector) sets `trust_known_apps` and exchanges topics with every App whose public key it has |

With a router in the middle there are three lists: the router's `clients` say who may attach to it, each robot's `clients` say who may command it, and the viewer's `apps` hold the robots' public keys.

> **Quote keys that start with `#`.** In YAML an unquoted `#e2a643: …` under `apps` is a comment: the line disappears. When `apps` ends up empty, loading fails with an explanation, but one missing line among others is not noticed.

- Use names. An id changes each time that App starts.
- When several entries fit one App: the public key used to connect to it (`servers`) comes first, then `apps` with an id, then `apps` with only a name; among equals, the first.

**How it works.** Connections and sessions use the same handshake, `Noise_IK_25519_ChaChaPoly_SHA256` ([Noise Protocol Framework](https://noiseprotocol.org/noise.html), the pattern WireGuard builds on), put together from [libsodium](https://doc.libsodium.org/) functions and checked against a published test vector. For each App whose public key it knows, an App opens a session, passed on by the relay Apps; it gives one key per direction. Every message then carries, for each receiving App, a session number, a sequence number and the first 16 bytes of HMAC-SHA256 over the kind, the topic or service name, the sequence number and the hash of the content (as the per-receiver MACs of DDS Security). Subscriptions travel inside the session, so an App that is not listed does not receive topics.

```mermaid
sequenceDiagram
  participant V as viz
  participant H as relay App
  participant R as robot (lists viz)
  V->>H: open (to the robot's key)
  H->>R: (passed on)
  R->>V: accept (to viz's key)
  V->>R: my subscriptions + tag
  R->>V: scan + tag for viz
  V->>R: cmd_vel + tag for robot
```

- An App that restarts gets a new id, and the others open a new session by themselves within a second or two of seeing it. Messages of the old session are worthless.
- Both sides repeat their subscriptions every 2 s. A session that is silent for 10 s is dropped.
- Cost of the tags: hashing on this scale is about 5 ms per MB on a PC. Encryption is about 1 ms per MB of what is really sent (after compression), once on each side, and twice in an App that relays. Measured with two Apps on one PC, 30 messages a second, share of one core: 60 kB that does not compress 0.7 % → 1.1 % (sender) and 0.2 % → 0.4 % (receiver); a 0.9 MB raw image and a 3.7 MB cloud cost 20–80 % (sender), nearly all of it encoding and compression, and encryption was lost in the noise (these were patterns that compress well: data that does not compress costs the 1 ms per MB above). Not measured on a Raspberry Pi. Apps with security off pay nothing.
- Code and tests: [`noise.hpp`](../src/net/noise.hpp), [`session.hpp`](../src/net/session.hpp), [`test_noise.cpp`](../tests/test_noise.cpp), [`test_encryption.cpp`](../tests/test_encryption.cpp) (a wire that listens, changes and replays), [`test_session.cpp`](../tests/test_session.cpp) (a middle App that changes, strips, repeats and stores messages).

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
| 10 | `kFrameSession` | session with an App that has `clients` | u64 from · u64 to · u8 hops · u8 scheme (2: Noise IK) · u8 step (1 open · 2 accept · 3 subscriptions · 4 refuse) · content |

A topic or action event sent to **chosen Apps** (publishing to an App, or a topic of an App with `clients`) has them in the topic field: `topic` (+ `\1` and the entry, for each entry of a [choice that names a node](#choosing-apps-and-nodes)) + `\0` + one `u64 app id` per receiver + one 28-byte tag per receiver (`u32 session · u64 number · 16 bytes`; number 0 = no tag). A relay App passes it only towards the Apps listed, with the entries unchanged; the receiving App gives it only to the subscriptions of the nodes they name.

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
- The last field is **u32 node**: which node of that App published it. 0 = none (`context().topics()`, or an App that receives a message and publishes it again itself). A relay passes the number on unchanged. The App numbers its nodes (name, class and id) from 1 and never reuses a number; `__nodes` ([6.4](#64-control-messages)) tells what a number means, before the first frame that uses it. App, node and topic together do the work of the publisher GID of ROS 2.
- **origin · seq** = a random 64-bit ID of the process that first published it, and a sequence number within that process. Relaying never changes them ([section 9](#9-spreading-across-the-fleet--relaying-and-loop-prevention)).

### 6.2b Compressed peer topic (type 9)

Lossless, and on by default (`compression_level` 1). Used when the body is at least `compression_min_size` and the result is smaller. The QoS header stays in clear, so queues and relay Apps read it without unpacking.

```
┌────────────────────┬──────────────┬──────────────────────┬──────────────────────────────────┐
│ QoS header (43 B)  │ u8 n_options │ n × (u8 key,         │ zstd frame of the body           │
│ as in 6.2          │ 0 or 3       │      u32 value)      │ (holds raw size and a checksum)  │
└────────────────────┴──────────────┴──────────────────────┴──────────────────────────────────┘
  options (arrays only): key 1 = where the array starts in the body · 2 = record width (bytes) · 3 = word size (1, 2, 4)
```

Point clouds and raw images are **rearranged** before zstd, so that it finds what repeats. The array inside the message is a row of records (a point: `point_step` bytes; a pixel: `step / width` bytes). Each word of a record is replaced by its difference from the same word of the record before (integers, so NaN and every other bit pattern survive), zigzag-folded, and then all first bytes are stored together, all second bytes, and so on. The bytes before the array and after its last whole record stay as they are. Word size: 4 for points, 2 for `16UC1` · `mono16`, 4 for `32FC1` · `64FC1`, 1 for `rgb8` and the like, and 1 when the record width is not a multiple of it.

- Images whose `step` is 0 (`jpeg`: the bytes of a file, not pixels) are never compressed again. Depth images travel as plain `16UC1` inside this frame; the `16UC1;zlib` encoding is only for the browser and bags.
- **A relay App does not unpack**: it passes the frame on as it came, and unpacks only what it keeps itself (topics it subscribes to, latched values) or what goes to a peer that has compression off.
- One compression is shared by all peers a frame goes to. It runs on the publishing thread, outside the network's locks. (A frame that arrived uncompressed is compressed by the relay App when it passes it on.)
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

Kinds 20 (`DiagnosticStatus`), 21 (`PointCloud2`), 22 (`NavSatFix`), 23 (`CameraInfo`), 24 (`srf_msgs/Mesh`), 25 (`srf_msgs/ServiceEvent`), 26 (`lifecycle_msgs/TransitionEvent`), 27 (`Joy`), 28 (`JoyFeedback`), 29 (`BatteryState`) and 30 (`srf_msgs/Audio`) are SRF types too. Kinds 1~63 are reserved for SRF. **Register** your message **once** under a number in 64~255 and the network, bag and web all understand it (peers must use the same number):

```cpp
#include "srf_engine/net/topic_codec.hpp"

struct BatteryState { double voltage = 0; double percent = 0; };
SRF_MESSAGE_NAME(BatteryState, "my_robot/BatteryState")

void register_messages() {  // call it once, before the App is created
  srf_engine::net::register_topic_type<BatteryState>(
      64,
      [](srf_engine::net::RpcWriter& w, const BatteryState& m) { w.f64(m.voltage); w.f64(m.percent); },
      [](srf_engine::net::RpcReader& r, BatteryState& m) { m.voltage = r.f64(); m.percent = r.f64(); return true; });
}
```

Pass a fourth function, `to_json(std::string& out, const T&)`, to show the content in the viewers and `srf topic echo` and to export it from a bag. Use the field names of the message. A byte array is shown by size only, with `net::json_bytes(size)`: `"data": "<921600 bytes>"`, as the built-in `Image` and `PointCloud2` do.

A type without a codec **still works locally**; if a remote peer subscribes to that topic, it warns once ("토픽 코덱이 없어 원격으로 보내지 않는다" — no topic codec, not sending remotely).

### 6.4 Control messages

`type=4`, `topic` is the control name, the payload is text split by `\n`.

| topic | Content | When |
|---|---|---|
| `__hello` | `srf` / `version=` / `auth=0\|1` / `name=` / `id=` (App id) / `pack=zstd\|none` (compression) / `encrypt=0\|1` / `key=` (public key it claims, for the log; `__auth` proves it) | both sides, right after connecting |
| `__auth` | the three handshake messages ([handshake](#handshake-sequence)) | after hello, when keys are used: connecting side, listening side, connecting side |
| `__apps` | one `app id TAB name` per line | right after ready (before the lists below), and when a new App is heard of |
| `__nodes` | one `app id TAB number TAB node id TAB node TAB class` per line | right before ready (all that are known), and before the first frame with a new number. Passed on when new; a number once known is not changed. At most 16384 are kept, those of an App no longer reachable are dropped |
| `__discover` | one `topic TAB type name` per line | right after ready, on request, 20 ms after the first message of a new topic, and every 2 s if there are new topics |
| `__ping` | sender's steady time (ns) | right after ready, then every 2 s |
| `__pong` | the ping's text, then the receiver's system time when it arrived and when it answers (`sim` instead when the App runs on simulated time) | answer to `__ping`; gives the round trip and the clock offset |
| `__clocks` | one `app id, offset, uncertainty, hops` per line | every 2 s: clock offsets of the Apps behind this one ([clock-sync.md](clock-sync.md)) |
| `__discover_request` | (none) | when the latest topic list is needed |
| `__subscribe` | one `topic TAB hops TAB app id [TAB Apps]` per line: the App that subscribes (including the original names from receive_remap). `srf/session` is in every list and gives the way to that App. An App with `clients` lists nothing else here | right after ready, and whenever subscriptions change. The Apps at the end are those the subscription wants (`receive_from`, `from`): another App does not send. Empty means all |
| `__services` | one `service TAB hops TAB app id` per line: the App that serves it | right after ready, and whenever services change |

### 6.5 RPC envelope

```
u32 request_id · u8 status (0 request · 1 ok · 2 error · 3 still moving) · u8 packed · str request_type · str response_type ·
u32 payload_len · payload (request/response message) · str error ·            (str = u32 length + bytes)
u8 hops · u64 target App (0 = any owner) · u64 calling App · str calling node ("" = without a node) · u64 id of that node ·
str chosen node ("" = only an App was chosen, else the entries) · u8 tag length (0 or 28) · tag
```

`packed` = 1: the payload is a zstd frame, under the same two settings as topics ([6.2b](#62b-compressed-peer-topic-type-9)) but without the rearranging. A payload of 1 MiB or more is first tried on 64 KiB from its middle and sent as it is when that saves less than 3 % (PNG, archives). `max_message_size` limits the unpacked size on both sides, the tag covers the unpacked payload, and a relay App passes the payload on without unpacking it (it unpacks only for a peer that has compression off).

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

The subscription goes first, then the messages, here through a relay App:

```mermaid
sequenceDiagram
  participant R as robot
  participant H as relay App
  participant V as laptop
  Note over R: no App subscribes:<br/>nothing is sent
  V->>H: subscribe to scan
  H->>R: subscribe to scan (for the laptop)
  Note over R,V: from now on, each time the robot publishes scan
  R->>H: scan, once
  H->>V: passed on as it came
```

Inside the sending App:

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

- **One copy per link.** An App that is reached over two links gets the message over one of them, the shortest. Of equally short ones the link that also carries other subscribers is taken, so that they share one frame ([two servers](#two-servers--one-copy-and-the-other-takes-over)).
- **Free when nobody is watching**: with no subscribed peer, it doesn't even encode. Leave the camera on, and if no viewer is watching, network traffic is 0.
- **Encode once, many peers**: the frame is shared via `shared_ptr` — ten peers still means one serialization.
- **Peers whose list hasn't arrived yet** (before `__discover`) get it anyway — so values sent right after connecting aren't missed.
- **Latched (TransientLocal)**: values that must reach late joiners, like the map, robot model and `tf_static`. The last frames, up to the publisher's depth,
  are remembered and resent **the moment a peer newly subscribes** to that topic. Topics where each publisher sends a different message, like `tf_static`, all stay within the depth.
  Only the App that published a latched value keeps it, and sends it to each new subscriber, also through relay Apps. A late subscriber never receives values of a robot that is gone. What had already arrived is still delivered to the callback, also a command of an App that has just left (as in DDS); what gone Apps left waiting is limited to one queue depth for each node name, and for commands (depth 1) to one for all of them together. With `KEEP_ALL` nothing is dropped.
  The depth counts for each node by itself: when two nodes of one App publish the same latched topic, a late subscriber gets the last value of **both**, in the order they were published, as in ROS 2. The value of a node that is gone stays until its App leaves. What is published without a node counts as one.
  When a link on the way to a subscriber breaks, the publisher sends its latched values again: over another link at once, otherwise when the subscriber is back (with security on within 2 s). It notices when the subscriber can no longer be reached over a neighbour, or only over more hops. An App that has them already drops them.
  A latched message published `to` chosen Apps waits for those Apps; the depth counts for each choice by itself. An App that fits several choices may get only the newest of them.
- **receive_remap**: the remote `cmd_vel` is received locally as `cmd_vel_teleop` (when subscribing, it asks for the original name).
- **Latched, with security on**: also sent again when the publisher's own session with the subscriber opens. Until then the subscriber may have dropped them, not knowing yet that the publisher is on its list.
- **The newest latched value stays**: while a large map is on its way to a new subscriber again, a newer one may overtake it. A value that comes after `depth` newer ones of the same node is dropped.
- **What is not latched does not wait**: with security on, a message published before the two Apps have confirmed each other is lost, also with `KEEP_ALL` and also when `get_subscription_count()` is already 1.
- **A service call right after connecting** waits until each directly connected App has sent its list of services, then goes out once or ends with `no peer serves`. An action goal sends its App's subscriptions first, so its feedback and result are not lost.
- **With `executor_threads = 0`** callbacks run on the thread that reads the connection: a remote service called inside one never gets its answer and ends with a timeout. Give the `Context` threads, or call from another thread.
- **With `security: false`**, an attached App can publish under another App's name with a high sequence number and so block that App's latched values. With security on it cannot.

## 8. Send scheduling — two queues per peer

Each peer has **one read thread, one write thread**, and two send queues.
The rules are in one class, [`SendQueue`](../src/net/send/send_queue.hpp), which knows no socket and no lock: `Peer` asks it for a place (`offer`) and for what goes next (`next`). Tests: [`test_send_queue.cpp`](../tests/test_send_queue.cpp) without a connection, [`test_send_order.cpp`](../tests/test_send_order.cpp) with one.

```mermaid
flowchart LR
  subgraph publish thread
    F["frame"] --> D{"queue empty and<br/>≤ 64 KiB and<br/>20 µs since the last direct write?"}
  end
  D -- "yes (fast path)" --> NB["write to the socket right away, non-blocking<br/>(no delay for waking the write thread)"]
  NB -- "socket buffer full, partial write" --> PEND["remaining bytes = pending<br/>(go out first)"]
  D -- "no" --> K{"KEEP_LAST and<br/>depth frames of this topic already waiting?"}
  K -- "yes" --> DROP["drop the oldest, the next one of the topic<br/>(or this frame) takes its place in the queue"] --> PUSH
  K -- "no" --> PUSH{"size > fragment_threshold<br/>or this topic already in bulk?"}
  PUSH -- "small" --> SMALL["small queue (queue)"]
  PUSH -- "large" --> BULK["large queue (bulk)"]
  subgraph write thread loop
    W1["1. wait until the kernel has room,<br/>then pending"] --> W2["2. up to 16 KiB of the small queue (one sendmsg)<br/>without what outlived its lifespan"] --> W3["3. when the small queue is empty, or after 128 small frames or 128 KiB of them:<br/>one 32 KiB fragment from the large queue"]
  end
  SMALL --> W2
  BULK --> W3
  PEND --> W1
```

The rules, one by one:

| Rule | Why |
|---|---|
| **KEEP_LAST topics wait only up to the publisher's depth** — beyond that the oldest is dropped | Velocity commands (`QOS_COMMAND`, depth 1) send **only the latest**. Stale commands don't pile up on a slow link |
| **The place in the queue stays**: when the oldest is dropped, the next one of the topic moves to its place, also when another node of the App published it (when there is none, the new frame itself), and the new frame goes to the back. The order inside a topic does not change: with security on, its stamps are numbered per topic, and a message overtaken for longer than a second would be refused | A topic published more often than the queue empties would always be back at the end and never go out. Only one frame of each topic holds a place, so a service call behind them waits for one of each topic, not for `depth` of each. A frame can now go out before a call or a message of another topic that was sent earlier |
| **Small latched messages of one node keep the order they were published in**: they move up together, and the new one takes the last of their places. When they would overtake the same topic of another node, they keep their places and the new one goes to the back | Who sees the name of an E-STOP press has seen its level before |
| **A frame leaves the queue as late as possible**: the write thread first waits until the kernel has room, takes at most 16 KiB of small frames, and the kernel keeps about 32 KiB unsent (`TCP_NOTSENT_LOWAT`, Linux and macOS) | What has left the queue cannot be replaced by a newer one or dropped. With 60 topics on a 100 kB/s link a command was up to 3.4 s old on arrival, now 1.5 s, of which 0.9 s is the test link itself |
| **A KEEP_LAST frame that outlived its `lifespan` in the queue is not sent** | The sender knows its age exactly. A late `cmd_vel` does not leave, also when the receiver cannot tell its age |
| A frame never moves in front of the name of its node or of a new session | The receiver could not read it |
| **Counted per topic and sending App**, and per node when the depth is over 1 or the topic is latched | On a relay, `tf` of one robot doesn't push out that of another, and a node that sends much doesn't push out another node. A command (depth 1) stays one per App: only the latest of that App may move a robot |
| **Whole-queue cap of 4096 frames · 64 MiB** — when full, droppable frames (KEEP_LAST) go first, large queue first | Memory doesn't grow without bound when the peer is slow |
| **Control frames (names, subscriptions, services) always get a place** | They go out once, when something changes. One that is lost would hide a service or a subscription for good. When 4096 of them (or 16 MiB) wait, the other side does not read: the connection is closed, and a new one starts with the full lists |
| **Frames that can't be dropped (KEEP_ALL topics, RPC) make the publisher wait up to 2 s** — if there's still no room, drop and warn | Tries not to lose data, like ROS reliable KEEP_ALL, but a dead peer never blocks the publisher forever |
| **Small frames are batched into one `sendmsg`** (only headers are gathered; payloads aren't copied) | Fewer system calls |
| **Fast path**: if the queue is empty, the publishing thread writes directly, non-blocking. But within 20 µs of the last direct write, it goes to the queue (a burst is in progress) | Minimal latency for a single message, batching during bursts |
| **Latched messages waiting to go out are never dropped for lack of room**, only replaced by a newer one of the same topic and node (also half sent); their bytes are not counted in the cap, since at most `depth` of each wait (nodes after the first 16384 of an App count as one) | A map, mesh or `robot_description` missed once does not come again |
| **Fragmenting large frames**: anything over `fragment_threshold` is split into 32 KiB fragments; a fragment goes when the small queue is empty, or after 128 small frames or 128 KiB of them | Even while a 1 MiB camera image is being sent, `cmd_vel` waits for about 100 KiB of the link instead of the whole image: with a 4 MB message on a 1 MB/s link 0.11 s, whole 1.6 s (median). And the other way: camera images below the threshold wait in the small queue, and a map, a mesh or a large answer still gets about a fifth of a full link |
| If the same topic is already in the large queue, it lines up behind it. A large message starts only when no earlier one of its topic is left in the small queue, nor a name of a node or a session that was there when it lined up. It does not wait for later ones (with security on, a session frame goes out every 2 s), and a newer message that takes its place does not begin to wait again | Order within a topic is preserved, and a small message of the topic between two fragments would make the receiver drop the large one |
| `TCP_NODELAY` · 1 s send timeout · `socket_send_buffer` (optional) | Nagle doesn't hold back small commands. A smaller kernel buffer means less waiting behind large data |

Slow-link measurement (100 Mbps, camera at 10 fps): with fragmenting + a small socket buffer, command round-trip **p99 drops from 87 ms to 30 ms** (but the median goes from 0.15 to 19 ms).
Measured in a container before the kernel limit above (`TCP_NOTSENT_LOWAT`) was there. Fragmenting is on by default now; only the small buffer (`socket_send_buffer`) is off.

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

**The wanted Apps travel with it.** What `node.receive_from({"pak"})` or `subscribe(…, from)` chooses is written into the list, and a relaying App hands it on, so an App that nobody chose does not send at all. The choices of the subscriptions of one App are joined. Choosing an App again brings its latched values again. A choice of a node is told as its App; the node is sorted out on arrival.

```mermaid
flowchart LR
  A["robot A<br/>(Wi-Fi)"] -->|"camera, once"| B["PC B<br/>(wired)"]
  B -->|"camera"| C["PC C"]
  B -->|"camera"| D["PC D"]
```

This is how to keep a slow link (the robot's Wi-Fi) from carrying the same data once per viewer: **connect only one App to the robot, and
connect the rest to that App.** If C is connected to both A and B, A sends to C directly, not through B: each subscriber costs A's link one copy.

### Two servers — one copy, and the other takes over

```mermaid
sequenceDiagram
  participant R as robot
  participant S1 as server 1
  participant S2 as server 2
  participant V as laptop
  Note over R,V: robot and laptop are connected to both
  R->>S1: scan, once
  S1->>V: passed on
  Note over S1: server 1 goes away
  Note over R: the connection closes: change at once<br/>only silence: change after 1 to 3 s
  R->>S2: scan, once
  S2->>V: passed on
```

Apps may be connected to two servers S1 and S2 at once. What B publishes leaves B once and reaches Q once:

- Viewer W is only on S2: Q and W are both served through S2, with one frame from B.
- S1 goes away: B uses S2 as soon as it sees the connection close. A server that loses power closes nothing; a link that has been silent for 3 s (every link is asked every 2 s) is used only when there is no other. Messages sent into the dead link in between are lost, latched ones are sent again when the link breaks.
- Measured on one PC, a topic at about 100 Hz: a server that closes, 110–180 ms of silence and nothing lost; a server that freezes (as without power), about 2 s of silence and 186–198 of about 890 messages lost. The same with `security` on and off. The 2 s can be anything from 1 to 3 s: it depends on when the server was last heard.
- Test: [`tests/test_two_servers.cpp`](../tests/test_two_servers.cpp) counts the bytes on every link and the messages lost.

### What about loops? — exactly once

When the links form a loop (A–B–C–A), a message could arrive by two paths or **circle forever**. When a subscriber can be reached over two links the frame names its receivers and takes one path to each. While links and subscriptions are still changing a second copy can appear, so every frame also carries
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
- `PeerNetwork::duplicates_dropped()` reports how many were dropped. It stays at 0 while the links stay as they are, in a loop too.
- Test: [`net_peer_relay_chain_and_ring_deliver_once`](../tests/test_net.cpp) — in chain and ring, 3 messages arrive exactly
  3 times in each process, and nothing had to be dropped.
- Only the same topic isn't sent back to the peer it came from — **replies and state** produced by that message do go to the sending peer
  (e.g. a `status` topic published after receiving a remote command).

> Services, actions and parameters are routed through middle peers too — see [section 10](#10-services--actions--parameters-rpc).

### Who may talk to whom — `relay`

An App can join the Apps connected to it. That is off by default, because with several robots it is dangerous: one robot's `cmd_vel` drives the others. The relay App decides what it passes on, in its app.yaml (`network.relay`) or in code (`PeerNetworkOptions::relay`):

```yaml
network:
  relay:
    enabled: true
    filter:                # left out: everything
      apps: [viz]          # what these Apps send or receive
      servers: true        # what goes to or comes from the servers this App is attached to
```

| `enabled` | `filter` | Passed on |
|---|---|---|
| `false` (default) | ignored | nothing |
| `true` | empty | everything, between all Apps |
| `true` | `apps: [viz]` | only when the sending **or** the receiving App is in the list: robot ↔ viz works, robot ↔ robot is blocked. A robot that connects later is blocked too, without changing the list |
| `true` | `servers: true` | only to and from the Apps at the places in [`servers`](#when-a-server-fails--fallback) this App is attached to. `servers: [leader1]` means the App that is at the place `leader1` **now**: after a fallback it is the other server, and the filter needs no change |

- It covers topics, latched values, subscriptions, services, parameters and actions alike.
- **What tells Apps apart always passes**, whatever the options say: names and ids, the `srf/apps` topic and `srf/apps/<id>` service (topic lists, endpoints, links) and clock offsets. The options keep commands from mixing; they do not hide who is there.
- The decision looks at the App that first published or called and the App that finally receives, not at the direct neighbours. So a chain of such Apps (viz – router – router – robot) works the same; every App in the chain needs the option that lets the pair through.
- The list is written like every [choice of Apps](#choosing-apps-and-nodes). An entry with an id stops matching when that App restarts; the log says so when no reachable App matches it.
- **While running**: `PeerNetwork::set_relay`, the service `app/set_relay` ([the `app` node](nodes/app.md)), `srf app relay APP on|off`.
- It chooses routes, it is not security: names are what each App says about itself.
- To run only such a relay App, without nodes or a screen: `srf app run router --relay-filter viz` ([srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md)).
- Tests: [`tests/test_app_select.cpp`](../tests/test_app_select.cpp), [`tests/test_fallback.cpp`](../tests/test_fallback.cpp).

### When a server fails — `fallback`

`servers` is a list of places with names that this App chooses. Each place may have other servers that take over when its server does not work:

```yaml
network:
  security: true
  secret_key_file: ../secrets/robot.key
  servers:
    leader1:                                   # a name of my own
      host: 192.168.0.10
      port: 9000                               # 9000 when left out
      public_key: "mC4v…8Xs="
      connect: true                            # attach at start. Left out: only the address is known
      fallback:                                # when leader1 does not work
        servers: [leader2]                     #   go there, in this order
        when:
          leave:                               #   when to leave
            silent: 3                          #     no word from it for 3 s (the default)
            slow: {over: 0.2, for: 10}         #     round trip above 0.2 s for 10 s (left out: slowness is not watched)
          next: 3                              #   try one server for 3 s (the default), then the next in the list
          return: 10                           #   back again once leader1 has been up for 10 s (left out: stay)
    leader2: {host: 192.168.0.11, public_key: "mC4v…8Xs="}   # no `connect`: known, not attached
```

```mermaid
flowchart LR
  R[robot] -->|place leader1| L1[leader1]
  R -.->|silent or slow| L2[leader2]
```

- **Silent** counts everything: not reachable, cut off, or attached but not answering (a computer that lost power). The App asks by itself three times within `silent`, so an idle server is not a silent one. Up to one more second is added at random, so that the Apps of one server do not all arrive at the next one together.
- **Slow** moves only to a server that is really faster: the App attaches to it, asks three times, and moves when each answer takes less than half of what it has now. Otherwise it stays and looks again after another `for`. A random part of the wait differs from App to App here too: when half of the Apps have left, the server may be fast enough for the rest.
- **One server after the other**: each is tried again every second for `next: 3` seconds before the next one gets its turn. Longer when a spare server needs time to start, shorter when there are many. When the App is still attached to a slow server it asks each only once.
- **Going back** is a choice. Without `return` the App stays where it went when leader1 comes back. With `return: 10` it goes back once leader1 has been up for 10 s without a break (plus a random part, so that not all return together), so a server that keeps restarting does not pull it to and fro. The new connection comes first here too: when leader1 only looks alive, the App stays. With `slow` written, leader1 must also answer within half of `over`. `srf app server return robot leader1` (or `PeerNetwork::return_server`) sends it back now.
- When leader2 fails as well, the App goes on to the next in the list, and after the last one to leader1 again.
- Only that place moves. Connections to other servers stay, and a server this App is attached to at another place already is skipped.
- Leaving a slow server loses nothing: the new connection is made first, then what waits for the old one goes out. What was on its way to a **dead** server is lost, as when any link breaks; the last latched values come again.
- **A server can tell the Apps attached to it where to go**: `network.fallback` of the server, with names from its own `servers`.

  ```yaml
  # app.yaml of leader1
  network:
    security: true
    servers:
      leader2: {host: 192.168.0.11, public_key: "mC4v…8Xs="}
    fallback: {servers: [leader2], when: {leave: {silent: 3}}}   # to every App attached to me: when I fail, go there
  ```

  The address and the public key go along, so the robots need to know only leader1. It goes before a `fallback` in the robot's own file, and only for the place where that server is. It is taken only from a server proved by its key (`security: true` on both sides): nobody else can send a robot away. The robot must be in the `clients` of leader2 as well. Write addresses that the robots can reach, not `127.0.0.1`.
- **While running**: `PeerNetwork::set_fallback`, `connect_server`, `disconnect_server`, `return_server`, or the services of [the `app` node](nodes/app.md). A changed `network.fallback` is told to the attached Apps at once.
- Where an App is now: `srf app info robot` (`leader1 192.168.0.10:9000 → 192.168.0.11:9000 (leader2)`), or the Apps panel of the viewer.
- Two servers that are attached to each other with `relay` keep robots together that ended up on different ones.
- Tests: [`tests/test_fallback.cpp`](../tests/test_fallback.cpp).

### Choosing Apps and nodes

Wherever Apps are chosen, the choice is a **list**, and one is chosen when **any** entry fits it. An empty list means all Apps. In an entry, what stands before the `:` is the App and what stands after it the node; without a `:` it is the whole App.

| Entry | Means |
|---|---|
| `pak` | every App named `pak` |
| `pak#e2a643` | the App named `pak` whose id starts with `e2a643` |
| `#e2a643` | the App whose id starts with `e2a643` |
| `/pa.*/` | every App whose **whole** name fits the regular expression (`std::regex_match`, ECMAScript): `robot1` fits `/robot.*/`, `my-robot1` does not; for a part of a name write `/.*viz.*/` |
| `pak:lidar_front` | the node `lidar_front` of `pak` |
| `pak:/lidar_.*/` | every node of `pak` whose whole name fits |
| `:lidar_front` | the node `lidar_front` of every App, this one too |
| `/pa.*/:lidar_front`, `/pa.*/:/lidar_.*/`, `pak#e2a643:lidar_front` | the same with any way to write the App |
| `pak:lidar_front#3f2a1c` | the node `lidar_front` of `pak` whose id starts with `3f2a1c`: this one run of it |
| `pak:#3f2a1c` | the node of `pak` whose id starts with `3f2a1c` |

```cpp
node.publish("cmd_vel_teleop", twist, srf_engine::QOS_KEEP_ALL, srf_engine::net::AppFilter{"pa23", "/pa.*/"});   // pa23 fits twice and still gets it once
node.subscribe<srf_engine::msgs::LaserScan>("scan", on_scan, srf_engine::QOS_SENSOR_DATA, srf_engine::net::AppFilter{"pak", "cam"});
node.subscribe<srf_engine::msgs::LaserScan>("scan", on_front, srf_engine::QOS_SENSOR_DATA, srf_engine::net::AppFilter{"pak:lidar_front"});   // not the scans of pak's lidar_rear
node.publish("cmd_vel", twist, srf_engine::QOS_CMD_VEL, srf_engine::net::AppFilter{"pak:base"});   // only the subscriptions of pak's node base
context.services().call<Request, Response>("save_map", request, srf_engine::net::AppFilter{"pak:map_saver"});   // an error when another node of pak serves it
client.send_goal(goal, on_feedback, srf_engine::net::AppFilter{"pak:arm"});
```
```yaml
relay: {enabled: true, filter: {apps: [pak, "/viz.*/"]}}   # whole Apps only
```
```bash
srf topic echo scan --server pak.local --app pak:lidar_front
```

Where a node may stand. Everywhere else it is an error that says so, at start or at the call; it is never read as the whole App.

| Where | A node |
|---|---|
| `subscribe(…, from)` | yes: only what that node published. `:lidar_front` and `pak:lidar_front` fit nodes of this App too; `pak` alone means another App |
| `srf topic echo`, `hz`, `relay` and `srf bag record` (`--app`) | yes: only what that node published |
| `publish(…, to)`, also from a browser page of the web viewer | yes: only the subscriptions of that node get it. A subscription made without a node (`context().topics()`) does not |
| `services().call(…, to)`, `send_goal(…, to)`, `cancel_all_goals(to)` | yes: the App part finds the App, and it answers with an error when another of its nodes serves that name |
| `app` of a request from a browser page | no: everything done for that request goes to the App |
| `network.clients`, `network.apps`, `relay.filter.apps` | no: keys, connections and relaying belong to an App. (`network.servers` and `fallback` name servers, not Apps) |

| Where | More than one App fits |
|---|---|
| `publish(…, to)`, `subscribe(…, from)` | all of them, once each |
| `relay.filter.apps`, `network.clients` (`name`, without `#id`), `network.apps` | each is judged by itself |
| `services().call(…, to)`, `send_goal(…, to)` | an error that names the candidates, because there can be only one answer. Also when two Apps have the same name: choose by id. An empty list takes the nearest App |
| `cancel_all_goals(to)` | **all of them**: stopping is never held back. True when any App canceled something; Apps that could not be told are in the log. An empty list takes the nearest App |
| `ClientGoalHandle::cancel()` | goes to the App that took the goal |

- An entry is one text, never cut at commas: `"/a{1,3}/"` is one regular expression. A yaml list, a repeated option of the `srf` command and a repeated query parameter of the web viewer are lists too.
- `net::AppFilter{"pak", "/pa.*/"}` reads the list, `net::parse_app(text)` one entry, and `net::app_tag(name, id)` writes one. An empty, unfinished (`"/pak"`) or wrong expression, or one with a back-reference, is an error that quotes it. Names over 256 bytes fit no expression.
- **With security off a name is only what the App says about itself**, so a wide expression in `to` can pick an App you did not mean. With security on the names are proved.
- `from` is judged where the message arrives: messages of other Apps still travel to this App and are dropped there.
- When an App loses power and starts again, its old connection would make two Apps of one name. The listening App asks the old connection when a new one with the same name and key (security off: same address) arrives, and closes it after 1–2 s of silence. An App that answers stays.
- The id is at least 6 hexadecimal digits. Shown ids have 6, more when two known Apps would look the same. A command whose id fits two Apps is refused with the candidates.
- The id is new every time an App starts, so a written `name#id` stops matching after a restart. Use the name in files.
- **A node is chosen by the name and id it gives itself.** That guards against mistakes; it is not security, also with keys on.
- `Node::id()` is a random 64-bit value, new at every start, so `#3f2a1c` is for a command typed now, not for a file. What is counted per node (`depth`, latched values) goes by the name: a node that starts again takes its old place.
- An entry sent to another App has at most 256 bytes, all of one message 4096, and when the choice names a node, no regular expression in it may contain `{`, because the other App runs them. Otherwise the publish or call throws `std::invalid_argument`; a subscription's `from` stays here and has no such limit.
- An App name cannot contain `#` or `:`, and neither can a node name; neither begins with `/`. Creating such a Context or node throws. A regular expression cannot contain `/:`, because the App ends there.
- In a shell and in YAML a `#` at the start of a word begins a comment: quote it (`'#e2a643'`). In a one-line YAML list also quote what starts with `:` or holds `,`, `[`, `]`, `{` or `}`: `[pak:lidar_front, ":lidar_front"]`.
- `node.publish(topic, message, qos, to)` and `services().call<Req, Res>(name, request, to)` reach Apps behind a relay too: the frame carries the id of the receiver, and relay Apps pass it only towards that App.

### Which App and node sent it

Every App has a name and an id:

- `Context::name()`: `Options::name`, which is the same as `network.name`. Set either one and the other takes its value; if you set both, each keeps its own.
- `Context::id()`: a non-zero 64-bit value, made when the Context is created: random, but with security on the last 8 of its 16 digits come from the App's public key and are the same at every start. It is the `origin` written into every topic frame, and relays keep it, so it always names the App that first published.

Every hello carries `name=` and `id=`; a hello without a non-zero `id=` is rejected.

- **Inside a subscription callback, a service handler or an action's execute**, `srf_engine::net::message_origin()` (`srf_engine/net/message_origin.hpp`) returns the sender as `{id, name, node, node_class, node_id}`:
  - `id == 0` (`!remote()`): the message was published or the call was made inside this App.
  - The name is known for Apps reached through a relay too (`__apps`). It is empty for an App never heard of.
  - `node` and `node_class`: the node that published the topic message and its C++ class with namespaces (`srf_mux::TwistMuxNode`, the form of `plugin_name` in ROS 2), also for messages of this App and through relays. In a service handler `node` is the node that called, of this App or another, and `node_class` is empty; in an action's execute it is the node that sent the goal. Both are empty for messages published or calls made without a node.
  - `node_id`: `Node::id()` of that node, 0 without a node. Shown as `lidar_front#3f2a1c`.
  - What a callback publishes is its own App's and node's, not the sender's of the message it handles.
  - A class is known once the constructor has finished. A node created outside `App` whose base class publishes in its constructor shows that base until it next publishes through `Node` (its diagnostics do, every 5 s).
  - For services, the sender is the App that made the call, also through relays.
- **Connected Apps**: `peer_network()->peers()` returns `{name, id, endpoint}` for each.

```cpp
node.subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& cmd) {
  const auto from = srf_engine::net::message_origin();
  if (from.remote() && from.name != "teleop_viz") return;  // only this App, or local nodes
  drive(cmd);
});
```

The name, id, node and class are what the sender says about itself; every App on the network can read them, as it can the topic names. They are good for display, logs and guarding against mistakes. They are not authentication, except in an App with `clients`: there the name of a message's App is the one it proved with its key. Node and class are always just what the App says.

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
  PB->>PB: RPC worker queue (max 256, oldest requests dropped on overflow; a CallbackGroup::Reentrant service has its own)
  PB->>S: check types → local call
  S-->>PB: response
  PB-->>PA: RpcResponse (request_id=42, status=ok)
  PA-->>N: response (within rpc_timeout_sec of the last sign of life, default 5 s)
```

- **Type safety**: request and response type names are sent along; if they don't match the receiver's service types, it returns a `service request type mismatch` error.
  If the response type isn't registered: `service response type is not registered`.
- **Timeout**: `rpc_timeout_sec` (default 5 s) without a sign of life. While a large request or answer (over `fragment_threshold`) is on its way or queued, also between Apps behind a relay, the sending App tells the waiting one every 0.2 s and the count starts again; when the link stalls or breaks the call fails `rpc_timeout_sec` later. A request or answer over `max_message_size` is refused with that reason. Raise it for slow services like an LLM (`srf service call … --timeout 60`).
  Late responses are silently dropped, and so are responses from another connection than the one the request went to.
- **With security on only Apps whose public key is known are called** (`servers` or `network.apps`). When only others offer the service the call fails, naming the App and what to add; nothing is sent to it. The same goes for actions. A topic published `to` such an App is not sent either, and the log says so.
- **Actions**: the same `ActionServer` / `ActionClient` API. On the network they travel as the `<action>/send_goal` and `<action>/cancel_goal` **services** +
  `<action>/_action/event` **event frames** (feedback, result). Each action name needs a registered codec (goal · feedback · result) to go remote.
- **Parameters**: the standard parameter services such as `<node>/get_parameters` and `set_parameters` take the same path (the web viewer's parameter panel).
- **Who called**: the request carries the calling App's id and node, so `message_origin()` in the handler names them also through relays.
- **What was called**: see [service events](#service-events).
- **Routed through middle peers**: `__services` lists the App's own services (hop 0) **plus every service its other neighbours advertise**
  (hop + 1), each with the owning App's id. A call goes to the neighbour with the fewest hops. Only an App's own services and subscriptions may say hop 0, and a line with a hop outside 0–8 is ignored, so a connected App is always the nearest way to itself. A peer that receives a request for a service it
  doesn't host relays it toward the owner with a fresh request id, and maps the response back to the caller. So in `A ← B ← C`, C can call A's
  services, send goals to A's actions and set A's parameters.
- **Action events** (feedback, result) carry `origin · seq` like topics, go only to subscribers and are relayed and deduplicated the same way.
- **Hop limit**: subscriptions and services farther than `kMaxHops` (8) aren't advertised, and a request isn't relayed more than 8 times, so
  nothing circles in a loop while advertisements settle.
- Test: [`net_peer_relays_subscriptions_services_and_actions_through_a_middle_peer`](../tests/test_net.cpp) (chain `A ← B ← C`) and
  [`net_peer_relay_ring_calls_service_once_and_late_subscriber_gets_latched`](../tests/test_net.cpp).

### Service events

Every service tells what happens to it on the topic `<service>/_service_event` (the name and `event_type` values of ROS 2 service introspection; one message type `srf_msgs/ServiceEvent` for all services). `srf bag` records these. The goals and cancels of actions are services too: `<action>/send_goal/_service_event`.

| `event_type` | Published by | Carries |
|---|---|---|
| `REQUEST_RECEIVED` | the App with the server | calling App and node, request |
| `RESPONSE_SENT` | the App with the server | the same `sequence_number`, answer, or `ok` = false and the error |
| `RESPONSE_RECEIVED` | the calling App, **only** when no server answered (none there, or `rpc_timeout_sec` passed) | `ok` = false and the reason, never the request |

- **Only when somebody listens**: without a subscription to that topic, and without a recorder in the App, nothing is built or sent.
- **Nobody waits for a slow listener**: when the send queue to a listening App is full, an event is left out instead of holding up the handler or the answer. How many were left out is counted per connection (`links[].events_lost` in `srf/apps`), and `srf bag` writes the number into the recording.
- **Not in topic lists** (ROS 2 hides names that start with `_` too): there is one for every service, so listen by name.
- `data` holds the bytes of the request or answer in the codec named by `type`. `contents` says why it is empty: `WITHHELD` (declared, below), `UNKNOWN_TYPE` (no codec), `NONE` (there was no answer).
- **Unlike ROS 2**: there introspection is off until a node chooses metadata or contents (`configure_introspection`). Here it is there for every service and carries the contents, also for services the engine knows nothing about (yours), unless `create_service` (or the constructor of an `ActionServer`) says `Metadata`. So the choice to hide is yours.
- **Who can read it**: every App that may subscribe to topics of the serving App, as with any topic. A request used to be seen only by the caller, the server and the Apps in between; with a subscription to its event topic others see it as well. So **a service that carries a password, a key or what somebody types must say so** when it is created:

```cpp
create_service<LoginRequest, LoginResponse>("login", handler, srf_engine::ServiceIntrospection::Metadata);
srf_engine::ActionServer<Goal, Feedback, Result> action(node, "sign_in", execute, {}, 1, srf_engine::ServiceIntrospection::Metadata);  // goal, feedback and result stay out of recordings
```

  `Metadata` on an action keeps its goal out of service events and all of its contents out of recordings, **not off the network**: `<action>/_action/event` carries feedback and result to every App that subscribes to it (the caller gets its result that way).

  The events of such a service then tell who called and when, and whether it failed, but neither the request, the answer nor the error text. The engine declares `app/add_server`, `app/remove_server` and `app/move_server` this way, and `get_parameters`, `set_parameters` and `set_parameters_atomically` of every node (what changed is on `parameter_events`).

## 11. Handling by message kind at a glance

| Kind | To whom | Queue | Can it be lost? | Relayed | Late joiners |
|---|---|---|---|---|---|
| Topic KEEP_LAST (sensors, commands) | subscribed peers | depth per topic, oldest dropped on overflow | yes (latest wins) | yes (once each via origin·seq) | don't get it |
| Topic KEEP_ALL | subscribed peers | never dropped; when full, publisher waits up to 2 s | if the peer is blocked for over 2 s | yes | don't get it |
| Latched topic (map, model, tf_static) | subscribed peers | newest `depth` of each node | only by a newer one | yes | **resent** (depth frames) |
| Service request/response | the nearest peer advertising the service | never dropped (2 s wait) | timeout (5 s) | routed (up to 8 hops) | — |
| Action goal/cancel | like services | | | routed | — |
| Action feedback/result | subscribed peers | nobody waits: feedback is dropped when the queue is full, a result only when it is twice as full (8192 frames or 128 MB). The queue goes when the peer does | if the peer is slow | yes (once each via origin·seq) | — |
| Control (`__hello` …) | that peer | never dropped | | no | sent again on reconnect |
| Large frame (`> fragment_threshold`) | | large queue, 32 KiB fragments | if KEEP_LAST, large ones dropped first (latched: never, only replaced) | yes | |

## 12. Validation — what is checked and dropped

| Check | On failure |
|---|---|
| Protocol version (hello) | disconnect + "상대 vX, 이쪽 vY — 같은 srf 버전으로 빌드하라" (peer vX, local vY — build both with the same srf version) |
| Any other frame before hello/auth | disconnect ("인증 전에 데이터를 보냈다" — sent data before authentication / "프로토콜 버전을 알리지 않았다" — did not announce a protocol version) |
| Security on both sides or on neither, the same `encrypt`, name and key listed, each side proves its key | disconnect, with the reason in the log |
| Every record of an encrypted connection opens with the next number | disconnect |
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
    RPC["RPC worker<br/>(runs received service requests in order;<br/>app/* has one of its own)"]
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
| `name` | `"srf"` | name carried in the beacon and hello (shown by `srf app list`). No `#`, no `/` at the start |
| `host` | `""` | address to listen on. Empty means incoming connections are not accepted (`"0.0.0.0"` = all interfaces) |
| `port` | `0` | port to listen on. 0 means an ephemeral port (check with `port()`) |
| `servers` | `[]` | servers to connect to, each with its public key: `add_server(host, port, public_key)`, or just `"host:port"` |
| `receive_remap` | `{}` | remote topic name → local name |
| `relay.enabled` | `false` | join the Apps connected to this one: pass on topics, subscriptions, services and actions between them. Off, this App talks only to its direct peers. `srf app run router` and a viewer with `--peer-port` turn it on ([section 9](#who-may-talk-to-whom--relay)) |
| `relay.filter.apps` | `[]` | with `relay.enabled`: pass on only when the sending or the receiving App is in this list ([how to write it](#choosing-apps-and-nodes)). Both filters empty = all |
| `relay.filter.servers`, `all_servers` | `[]`, `false` | the same for the Apps at these places of `servers`, or at all of them |
| `fallback` | none | where the Apps attached to this one go when it fails ([section 9](#when-a-server-fails--fallback)) |
| `rpc_timeout_sec` | `5.0` | how long to wait for a remote service without a sign of life; time in which a large request or answer is moving does not count |
| `security` | not set (off) | `true`: every connection is confirmed by keys and only `clients` attach. `false`: anyone, unconfirmed, and the keys and lists below are not used. Not set: off, and an error when any of the security fields is written ([section 5](#5-security)) |
| `secret_key` | `""` | this App's secret key, from `read_secret_key_file(path)`. Needed with `security` as soon as there are `clients`, `servers` or `apps` ([section 5](#keys-one-pair-per-app)) |
| `clients` | `[]` | who may attach and be heard, first fitting line wins: `add_client("pc", public_key)`. With `security: true`, empty = nobody ([section 5](#end-to-end-what-an-app-with-clients-accepts)) |
| `encrypt` | `true` | with `security`: encrypt the connections. Both sides must agree |
| `apps` | `[]` | public keys of Apps reached through others: `add_app("pak", public_key)` |
| `trust_known_apps` | `false` | for an App that attaches in order to see and command (viewers, detectors): exchange topics with the Apps whose public key it has (`servers`, `apps`), also when they are not in its `clients`. Off, their topics reach only subscriptions that name the App, and this App's topics go only to its `clients`. Calling this App always needs `clients` |
| `compression_level` | `1` (0 = off) | lossless compression of each topic body and each service request or answer on the link, as a zstd level ([6.2b](#62b-compressed-peer-topic-type-9)). A link where either side has 0 is not compressed in either direction |
| `compression_min_size` | `1024` | topic, request and answer bodies smaller than this (bytes) are not compressed |
| `fragment_threshold` | `128 * 1024` | frames larger than this are split into 32 KiB fragments. `0` = only what does not fit in one frame |
| `max_message_size` | 256 MiB | largest message sent or received, before packing. A larger one is not sent, with an error in the log and in `network/lost` on `diagnostics` |
| `socket_send_buffer` | `0` (OS default) | kernel send buffer (e.g. `128 * 1024`; enable together with fragmenting) |
| `clock_warn_sec` | `0.05` | another App's clock is reported as off beyond this many seconds ([clock-sync.md](clock-sync.md)) |
| `announce` | `true` | UDP beacon every 1 s |
| `discovery_port` | `9099` | beacon port |

## 15. Diagnostics and troubleshooting

| Symptom | Check |
|---|---|
| Robot doesn't show up | `srf app list` — are beacons arriving? Broadcasts don't cross subnets → give the address directly with `--server host:port` |
| "프로토콜 버전이 다르다" (protocol version differs) | build both sides from the same srf commit |
| "… 은 network.clients 에 없는 이름이다" (that name is not in network.clients) | on this App: add a line for it, after checking the public key in the message on that machine |
| "… 의 키가 network.clients 의 N 째 줄과 다르다" (its key differs from line N) | the first line that fits the name has another key: correct it, or move an exact name above a wide expression |
| "이 App 을 받지 않고 끊었다" (dropped us without accepting) | the other App does not list this one: its log has the reason |
| "서버 … 의 public_key 가 그 서버의 것과 다르다" (the `public_key` written for that server is not its key) | another App at that address, a new key file, or a fake. Compare with `srf key show` there |
| "상대는 보안이 켜져 있는데 이쪽은 꺼져 있다" (the other side has security on, this side off), or the reverse | the same `network.security` on both sides; for the `srf` command and viewers give `--secret-key-file` and `--server-public-key` |
| "보안이 켜져 있고 clients 가 비어 아무도 붙을 수 없다" (security is on and clients is empty: nobody can attach) | write the Apps into `network.clients`, or `network.security: false` |
| "암호화 설정이 다르다" (encryption settings differ) | the same `network.encrypt` on both sides |
| "이쪽은 그 App 의 공개키를 모른다" / "… 의 공개키를 모른다: … 를 부르지 않았다" (this side does not know that App's public key; the call was not made), or its topics never arrive | `--server-public-key` / `servers` when connecting to it directly, `network.apps` when it is behind another App |
| Topic doesn't arrive | `srf topic info -v <topic>`: who publishes, who subscribes, with which QoS, and what the subscriber dropped. Is it in `srf topic list --server …`? Does my process **subscribe** to it? For a user type, is `register_topic_type` called on both sides (same kind)? Look for the "토픽 코덱이 없어" (no topic codec) warning in the log |
| Stamps look old or from the future, TF between two PCs fails | the clocks differ: see `시계` on the viewer's Apps screen and [clock-sync.md](clock-sync.md) |
| Works directly but not through a relay App | that App's `relay` (`srf app info <app>`) |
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
| Access control | off by default. On: a key pair per App and a list of who may attach, confirmed end to end | SROS2 (certificates, permissions XML) |
| Encryption | between neighbours, with security on | possible with SROS2 |

Inter-process round-trip (64 B) measured on the same machine in the same container (Docker on a Mac, ROS 2 Lyrical, 2026-11-28) is **SRF 55 µs vs ROS 2 226 µs**; lossless throughput (1 KiB) is
**0.90 M msg/s vs 0.002 M msg/s**.

## 17. Limitations

- **No encryption with `security: false`**, and a relay App can read what it passes on and change images and point clouds ([section 5](#5-security)).
- **One message ≤ `max_message_size`** (256 MiB before packing). Publish it whole; the network splits it and puts it together. Each App on the way holds a latched message packed (a map of 4.8 M triangles: 34 MB). What could not be sent is counted: `lost` of each link in the graph, and `network/lost` on `diagnostics` (WARN when it grew).
- **Strings inside messages** are `u16 length + bytes`; from 65535 bytes on, `u16 0xFFFF + u32 length + bytes` (`rpc_codec.hpp`). Peers built before this format cannot read such long strings.
- **Listens on IPv4** (listen socket is AF_INET). The connecting side can reach IPv6 addresses via `getaddrinfo`.
- **Beacons are broadcast** — visible only on the same subnet. For other networks, give the address directly.
- **At most 8 hops** (`kMaxHops`) for subscriptions, services and relayed requests.
- **No automatic topology** — each App connects where it is told (`servers`, `--server auto` picks the App itself). Keeping a slow link to one copy per topic is up to how Apps are connected ([section 9](#subscriptions-propagate--the-robot-sends-once)).
- **An App on the list of a relay can offer itself as a way to others.** It cannot forge or change what passes (except images and point clouds), but it can read it or let it disappear. A directly connected App is always reached directly, unless its link has been silent for 3 s and another way is offered.
- **A connection that breaks unnoticed behind a relay**: when a subscriber comes back to the relay before the relay has seen the old connection die (1–2 s), a latched value published in that time may not reach it until the next one. The same goes for a break between two relays when another way of the same length takes over: the publisher sees no difference.
- **Names are kept**: an App remembers the names of the last 4096 Apps it heard of (each start counts) until it is restarted; later ones show their id only.
- **Duplicate-detection window of 4096** — an extremely late copy that hasn't returned while one origin advances 4096 sequence numbers may be received again (this doesn't happen with real-world loop latencies).

---

Related: [Engine concepts (topics, QoS, execution model)](README.md) · [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md) · [Recording and playback](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md) ·
[Web viewer (browser frames)](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web.md) · [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf/blob/main/README.md)

Source: [`include/srf_engine/net/`](../include/srf_engine/net/) · [`src/net/`](../src/net/) · tests [`tests/test_net.cpp`](../tests/test_net.cpp)
