English · [한국어](README_KO.md)

# SRF Engine Guide — Core Concepts

The SRF engine (this repo, library `srf_engine`, CMake target `srf_engine::srf_engine`) is a robot framework core that uses **only the C++ standard library, zlib, zstd and libsodium**. This document walks through the concepts you need to write nodes, in order. If you have used ROS 2, the names and semantics are nearly identical, so it will read quickly; if you are new, just read from the top.

> Everything described here is based on the [`include/srf_engine/**`](../include/srf_engine/) headers and the [`src/**`](../src/) implementation. Ready-made nodes (SLAM, maps, navigation …) are in the [built-in node list](nodes/README.md).

## Contents

- [Overview](#overview)
- [Context · App · Node](#context--app--node)
- [Topics and QoS](#topics-and-qos)
- [Remapping names](#remapping-names)
- [Switching topics off and on](#switching-topics-off-and-on)
- [Executor and Strand (execution model)](#executor-and-strand-execution-model)
- [Timers and time](#timers-and-time)
- [Parameters](#parameters)
- [Services](#services)
- [Actions](#actions)
- [TF (coordinate transforms)](#tf-coordinate-transforms)
- [URDF](#urdf)
- [Messages (srf_engine::msgs)](#messages-srf_enginemsgs)
- [Logging and rosout](#logging-and-rosout)
- [Extensions](#extensions)
- [srf/util helpers](#srfutil-helpers)
- [Multiple processes · multiple machines](#multiple-processes--multiple-machines)

---

## Overview

```mermaid
flowchart TB
    APP["srf_engine::App<br/>(bootstrap)"] --> CTX["srf_engine::Context<br/>(shared by all nodes)"]
    APP --> EXT["Extensions<br/>(ROS 2 bridge, bag recording …)"]
    APP --> NODES["Nodes<br/>(derive from srf_engine::Node)"]
    CTX --> EXE["Executor<br/>worker thread pool (0 = inline)"]
    CTX --> TOP["TopicRegistry<br/>topic name → channel"]
    CTX --> SRV["ServiceRegistry<br/>service name → handler"]
    CTX --> TIM["TimerManager<br/>timer schedule"]
    CTX --> PAR["ParameterManager<br/>per-node parameters"]
    CTX --> TS["TimeSource<br/>real / simulated time"]
    CTX -.-> NET["PeerNetwork (optional)<br/>TCP to other SRF processes"]
    NODES -- "subscribe / publish" --> TOP
    NODES -- "create_service / call_service" --> SRV
    NODES -- "create_timer" --> TIM
    NODES -- "declare_parameter" --> PAR
```

| Concept | In one line | Header |
|---|---|---|
| Context | Bundles the executor, topics, services, timers, parameters and time. Every node belongs to exactly one Context | [`context.hpp`](../include/srf_engine/context.hpp) |
| App | Creates the Context, creates and owns the nodes, cleans up on destruction | [`app.hpp`](../include/srf_engine/app.hpp) |
| Node | Base class you derive from. Creates subscriptions, publishers, timers, services and parameters | [`node.hpp`](../include/srf_engine/node.hpp) |
| Topic / QoS | Named message channel. Shares a `shared_ptr<const T>` with no copies | [`topic/`](../include/srf_engine/topic), [`qos.hpp`](../include/srf_engine/qos.hpp) |
| Executor / Strand | Shared worker pool + one serial queue per node | [`executor/`](../include/srf_engine/executor) |
| Timer / TimeSource | Periodic callbacks, real and simulated time | [`time/`](../include/srf_engine/time) |
| Parameter | Declared settings, validators, change callbacks, remote services | [`parameter/`](../include/srf_engine/parameter) |
| Service | Synchronous request-response | [`service/`](../include/srf_engine/service) |
| Action | Long-running task with Goal / Feedback / Result | [`action/`](../include/srf_engine/action) |
| TF | Coordinate frame tree and transform history (lives in srf-tf, not in this library) | [srf-tf](https://github.com/dooboostore-robotics/srf-tf) |

---

## Context · App · Node

### The smallest program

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

`srf_engine::Context` holds everything the nodes share. Create it with `Context::Options`.

| `Options` field | Default | Meaning |
|---|---|---|
| `executor_threads` | `0` | Number of worker threads. **0 means the inline executor** (deterministic; for simulation and tests) |
| `time_source` | none → `SystemTimeSource` | Time source. Pass a `SimulatedTimeSource` for simulated time |
| `parameters` | `{}` | Initial parameters `{node_name: {parameter: value}}` |
| `publish_parameter_events` | `true` | Publish parameter declarations and changes on the `parameter_events` topic |
| `name` | `"srf"` | Name of this Context (same value as `network.name`) |
| `artifacts_directory` | `""` | Root folder for files the App keeps (maps, recordings, …). The App uses `<root>/<App name>/`, created on construction, so several Apps on one PC don't collide. Empty = no folder (`artifacts_directory()` returns `""`) |
| `remappings` | `{}` | [Name remapping](#remapping-names) rules `{from, to, node}` |
| `packages` | `{}` | Package name → folder, for `package://` paths in a URDF ([App settings](#app-settings-appconfig-usually-configsappyaml)) |
| `lang` | empty | Folder with the texts of this App ([translations](translations.md)) |
| `network` | off | [PeerNetwork](peer-network.md) settings |

`context.now()` is the current time (seconds, `double`); `context.node_names()` returns the registered node names. **Node names must be unique within a Context** (a duplicate throws: "if you create several instances of the same class, give each its own name").

### App

`srf_engine::App` creates the Context and uses the function you pass to create and own the nodes.

```cpp
srf_engine::App app(create_nodes);                                   // no network
srf_engine::App app(create_nodes, options);                          // Context::Options
srf_engine::App app(create_nodes, options, srf_engine::extensions(...));    // + extensions
srf_engine::App app(create_nodes, {"192.168.0.12:9100"}, 9100);      // peer list + listen on this side too
srf_engine::App app(create_nodes, network);                          // net::PeerNetworkOptions
```

There is no `start()`: an App starts running as soon as it is constructed, and it stops when it is destroyed (or when `shutdown()` is called).

Lifecycle:

```mermaid
sequenceDiagram
    participant M as main
    participant A as App
    participant C as Context
    participant E as Extensions
    participant N as Nodes
    M->>A: App(create_nodes, options, extensions)
    A->>C: create Context (executor, topics, …, network)
    A->>E: start(context) — before the nodes
    A->>N: create_nodes(context)
    A->>E: ready() — after all nodes exist
    Note over M,N: running (the executor runs the callbacks)
    M->>A: ~App() or shutdown()
    A->>E: shutdown() — the last one first
    A->>C: shut down Context (devices → network → timers → services → topics → executor join)
    A->>N: destroy nodes in reverse creation order
```

### Node

```cpp
Node(Context& context, std::string name = {}, std::map<std::string, ParamValue> parameters = {});
```

- If `name` is empty, `node_1`, `node_2` … is assigned.
- `parameters` are this node's initial parameters ([Parameters](#parameters)).
- On construction the node gets the parameters `log_level`, `node_diagnostics_period`, `enable_rosout`, `enable_diagnostics` and `enable_parameter_events`, and the 5 [parameter services](#parameter-services).
- Subscriptions, timers and services the node creates are cleaned up when the node is destroyed (or on `shutdown()`). That waits until a running callback has ended, and logs every 2 s which one it waits for. So do not destroy a node or a service while holding a lock that its callback needs. An `ActionClient` waits the same way. Callbacks of `CallbackGroup::Reentrant` are not waited for. If callbacks of two nodes destroy each other's node at the same time, both wait forever.
- A node class whose callbacks use its own members calls `shutdown()` in its own destructor: `~Node()` runs after those members are gone.

| Method | What it does |
|---|---|
| `subscribe<T>(topic, callback, qos = QOS_DEFAULT, group = MutuallyExclusive)` | Subscribe |
| `subscribe<T>(topic, callback, qos, from, where = {})` | Only messages of the Apps `from` ([how to name them](peer-network.md)) and those `where(message)` accepts. They are dropped before the queue |
| `receive_from(from, topics = {})` | Changes the Apps the subscriptions of this node receive from, while running. `topics` sets single topics apart (an empty choice = all, `net::no_app()` = none). An App that is not chosen does not even send. It holds for present and later subscriptions, not for the results of goals an `ActionClient` sent |
| `create_publisher<T>(topic, qos = QOS_DEFAULT)` | Publisher handle (for frequently published topics). `get_subscription_count()` = 0: nobody receives it, here or in other Apps |
| `publish<T>(topic, message, qos = QOS_DEFAULT)` | One-off publish (value or `shared_ptr<const T>`) |
| `publish<T>(topic, message, qos, to)` | The same, but of the other Apps only `to` gets it |
| `switch_topic(topic, options)` / `publishes(topic)` | [Topic switches](#switching-topics-off-and-on) |
| `create_timer(period, callback, group = MutuallyExclusive)` | Periodic callback, on the App's clock |
| `create_wall_timer(period, callback, group = MutuallyExclusive)` | The same on the wall clock: goes on while a simulated or replayed clock stands still |
| `create_service<Req, Res>(name, handler, introspection)` | Service server. `ServiceIntrospection::Metadata` keeps what it carries out of [its events](peer-network.md#service-events): passwords, keys, typed text |
| `call_service<Req, Res>(name, request)` | Service call (synchronous) |
| `declare_parameter<T>(name, default, validator = {}, on_change = {})` | Declare a parameter. With a `ParameterDescriptor` as third argument: [read-only](#live-values-and-read-only-wiring), description |
| `get_parameter(name)` / `get_parameter_as<T>(name)` / `set_parameter(name, value)` | Read / write parameters |
| `logger()` | Node logger ([Logging](#logging-and-rosout)) |
| `resolve_name(name)` | The name after [remapping](#remapping-names) |
| `now()` / `name()` / `context()` | Time, name, Context |

---

### What a node uses (diagnostics)

Every node publishes `node/<name>` on `diagnostics` every `node_diagnostics_period` seconds (default 5, 0 = off): the topics it publishes and subscribes, its services and service clients, its actions (when created with `*this`) and its parameter values. `node.interfaces()` / `node.diagnostic_status()` return the same in code. [diagnostic_aggregator](nodes/diagnostic_aggregator.md) gathers everything on `diagnostics` into `diagnostics_agg` and `diagnostics_toplevel_state`.

## Topics and QoS

### Publishing and subscribing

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
    P["publish(shared_ptr&lt;const T&gt;)"] --> CH["Channel (one topic)<br/>fixed type · latched history"]
    CH --> Q1["Subscription A queue<br/>(up to depth)"]
    CH --> Q2["Subscription B queue"]
    CH --> H["Publish hooks<br/>(PeerNetwork · bag)"]
    Q1 -- "drain (node A queue)" --> CA[Callback A]
    Q2 -- "drain (node B queue)" --> CB[Callback B]
```

- **No copies.** All subscribers share a single `shared_ptr<const T>`. There are no copies regardless of subscriber count.
- **A topic's type is fixed by the first type used.** Publishing or subscribing with a different type throws `"topic 'x' is A, got B"`.
- Messages for one subscription are processed **in order** (no thread per subscription; only a single drain task is queued).
- If a callback throws, the exception is printed to stderr and the next message is processed.
- `Subscription<T>` handle: `cancel()` (does not wait for a callback that runs), `cancel_and_wait()` (does: after it, what the callback uses may be destroyed; do not hold a lock that the callback takes), `dropped()` (messages discarded on overflow), `delivered()`, `stats()`, `on_deadline_missed()`, `topic()`, `valid()`.

### QoS

```cpp
struct QoS {
  std::optional<std::size_t> depth;           // queue depth (empty = KEEP_ALL)
  Durability durability = Durability::Volatile; // TransientLocal = latch
  double lifespan = 0.0;                        // seconds, 0 = off (see below)
  double deadline = 0.0;
};
```

| Profile | depth | Latch | Use |
|---|---:|:---:|---|
| `QOS_DEFAULT` | 10 | | Ordinary topics (rmw default) |
| `QOS_SENSOR_DATA` | 5 | | Sensors. Slow subscribers drop old values |
| `QOS_COMMAND` | 1 | | Values where **only the latest** matters (SRF-specific) |
| `QOS_CMD_VEL` | 1 | | Velocity commands (`cmd_vel`, `cmd_vel_teleop`): only the latest, and dropped once older than 0.3 s (`lifespan`). A late stop is dropped too, so the receiver needs its own timeout: `<input>.timeout` of the twist_mux, `command_timeout` of the diff_drive_controller (SRF-specific) |
| `QOS_LATCHED` | 1 | ✓ | Values late subscribers must still get, like maps and robot models |
| `QOS_TF` | 100 | | `tf` |
| `QOS_TF_STATIC` | 100 | ✓ | `tf_static` (100 because one node may publish many) |
| `QOS_PARAMETER_EVENTS` | 1000 | | `parameter_events` |
| `QOS_DIAGNOSTICS` | 1000 | | `diagnostics` |
| `QOS_KEEP_ALL` | none | | Events that must not be lost (action status and results). Watch memory |

- **Subscriber depth**: when more messages than depth are waiting, **the oldest is dropped** (`dropped()` increments). Counted for each publishing node, so one does not push out the messages of another; with depth 1 (commands) for each sending App.
- **Publisher latch**: publishing with `TransientLocal` makes the channel remember the last depth messages of each node.
- **For a late subscriber to receive the remembered values, the subscription must also use a latched QoS.** The code hands over the history at subscribe time only if the subscriber's QoS is latched.

```mermaid
sequenceDiagram
    participant MS as map_server
    participant CH as map channel
    participant C as cartographer (starts later)
    MS->>CH: publish(map, QOS_LATCHED) — kept in history
    Note over CH: no subscribers yet
    C->>CH: subscribe("map", …, QOS_LATCHED)
    CH-->>C: remembered map delivered immediately
    C->>CH: what if it were subscribe("map", …, QOS_DEFAULT)?
    Note over C,CH: history not delivered — only from the next publish
```

- Time limits are off by default, except `QOS_CMD_VEL`: see [Lifespan and deadline](#lifespan-and-deadline).
- There is no Reliability setting (BEST_EFFORT/RELIABLE). Within a process delivery goes through queues, and between processes it goes over TCP, so there is nowhere to make the distinction.

### Lifespan and deadline

Two QoS fields in seconds with the ROS 2 meaning. Both are 0 (off) by default; `QOS_CMD_VEL` has a lifespan of 0.3.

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

- **lifespan** (publisher): a message older than this is dropped instead of being given to a callback. The time in the subscriber's queue counts, and so does the network; what gets too old in the send queue is not sent (except `QOS_KEEP_ALL`). A latched value that is too old is not given to a late subscriber. The value set on a subscription is ignored, as in DDS.
- **deadline**: nothing is dropped; a gap longer than this is counted and reported through `on_deadline_missed`, once per missed interval (`total_count`, `total_count_change`). Counting starts with the first message, so an App that is still starting raises nothing. Give it a margin over the real period. The publisher's side is watched for handles from `create_publisher`; a one-off `publish(name, …)` only carries the value.
- **Matching**: a subscription with a deadline only accepts a publisher that promises one at least as short (offered ≤ requested), as in ROS 2. **If only the subscriber sets a deadline, it receives nothing.** The log says which publisher and what to change.
- **Where to look**: `srf topic info -v <topic>` or the topic window of a viewer shows the real QoS of every publisher and subscriber in all Apps with what each subscriber dropped (in code: `net::topic_detail(context, topic)`). `subscription.stats()` (received, dropped, expired, missed, age of the last message), `qos/<topic>` in the node's diagnostics (WARN while late, not matching, or with a lifespan whose age cannot be measured), and the topic list of every viewer.
- **Recordings** keep both values, and a replayed message starts a new life. So does one passed on by `srf topic relay`.

**Age across PCs.** Each frame carries the time it was published. The receiver corrects it with the measured clock offset ([clock-sync.md](clock-sync.md)), so lifespan works even when the clocks are seconds apart. A message is dropped only when it is certainly too old, that is, its age minus the uncertainty of the offset is over the lifespan. When the offset is not known yet, the sender runs on simulated time, or the uncertainty is larger than the lifespan and the message may still be in time, a fresh message can't be told from an old one: it is kept, only its wait after arrival counts, and diagnostics say the age is unknown.

**Differences from ROS 2**

| | SRF | ROS 2 |
|---|---|---|
| Clock | the Context's `TimeSource`: in a simulation at 0.1× speed or a replay there are no false alarms | the middleware uses system time, also with `use_sim_time` |
| Lifespan between PCs | corrects the clock offset | needs synchronized clocks |
| Mismatched deadline | no delivery, with the reason in the log and diagnostics | no delivery; the incompatible-QoS event tells |
| Liveliness | not there: a lost connection is known right away | `liveliness`, `lease_duration` |

---

## Remapping names

Rename the topics, services and actions of nodes without touching their code (ROS 2 remapping, `from:=to`). The App passes the rules explicitly; the node keeps using its own names.

```cpp
srf_engine::Context::Options options;
options.remappings = {
    {"cmd_vel", "cmd_vel_nav", "controller_server"},   // only this node — written before the general rule
    {"cmd_vel", "cmd_vel_teleop"},                     // every other node
    {"scan", "scan_front"},
};
srf_engine::App app(create_nodes, options);
```

- **One rule, once.** Rules are read in order and the first match is used, as in rcl. The result is not remapped again, so `{a, b}, {b, a}` swaps two topics.
- **Order decides, not specificity.** A rule for one node does not beat a general rule written before it. Put node rules first.
- Names are compared whole: no namespaces, wildcards or `rostopic://` prefixes. A rule applies to topics, services and actions alike. For an action, give the action name (`navigate_to_pose`), not the names under it.
- Everything created through the `Node` is covered, including `tf`, `tf_static`, `rosout`, `diagnostics`, `parameter_events` and `<node>/set_parameters` (tools that call those by their usual name will not find them after a rename). QoS and latched history are those of the new name.
- `interfaces()`, `diagnostics`, `Publisher::topic()`, recordings and remote peers all see the new name.
- A rule no node has used when the App finished creating its nodes is logged as a warning (typo?). A topic first published later with `publish(name, …)` is reported too, because it is not known yet. `context.unused_remappings()` returns the current list. An empty name throws `std::invalid_argument`.
- **Not covered**: code that goes around the node — `context.topics()`, `context.services()`, a `Sensor` publishing with `context().topics()`, or `ActionServer` / `ActionClient` built from a `Context`. Pass `node.resolve_name(name)` there, or build the action from the node (`*this`).
- It costs no message copy. `publish(name, …)` compares the name with the rules (nanoseconds); a `create_publisher` handle resolves it once.

Which renaming to use:

| Tool | Where the name changes |
|---|---|
| `*_topic` parameters | One topic of one node, when the node offers the parameter. A remapping rule then sees the parameter's value |
| `Context::Options::remappings` | Any name of any node in this App. Prefer this for large topics |
| `network.receive_remap` | Topics arriving from other processes, before nodes see them. It works on the name on the wire, so a remapping of the sending App comes first and one of this App's nodes last |
| `srf bag play --remap` (`PlayerOptions::remap`) | Topics read from a recording, as they are published |
| `srf topic relay` | A topic that is already running, published a second time under another name. It costs a copy of the traffic; use it to bridge something for a while |

---

## Switching topics off and on

Every topic a node publishes has a bool parameter of that node. Set it through the node's ordinary parameter service while the App runs:

```bash
srf param list controller_server                        # enable_cmd_vel, enable_local_plan, enable_rosout …
srf param set lds03 enable_scan false                   # nothing leaves this node on scan any more
```

- The name is `enable_<topic>`, from the topic name before remapping: `/` becomes `_` and the node's own name is dropped (`global_costmap/costmap` of node `global_costmap` → `enable_costmap`). `tf` is `publish_tf`, as in ROS 2. `rosout`, `diagnostics` and `parameter_events` have one per node too.
- Off means nothing goes to subscribers, other Apps or recordings. Everything is on at first, unless the node says otherwise or the parameter is given at start (`enable_scan: false`).
- **Velocity** (`Twist`): if the last command was not zero, one zero goes out first, to where the command went.
- **Latched topics**: what the node publishes while off is kept and goes out when the topic is switched on. Topics that only draw something (costmaps, plans) also send an empty message when switched off, so that they disappear. Others do not, because receivers read an empty `map` or `map_markers` as "unload" or "delete": a late subscriber still gets their last value.
- **Diagnostics**: a node says once that it was switched off, and `DiagnosticAggregatorNode` forgets it instead of calling it stale. A missed `deadline` does not count while the topic is off. Other Apps that expect a `deadline` still report it.
- `net::topic_detail` names the parameter and its state for each publisher; the viewers show it as a switch.
- Not covered: feedback and result of an action (`…/_action/event`, part of the action itself) and what the network layer says about the App (`srf/apps`, `network/clock`).

A node gets this without doing anything: the parameter is declared when the topic is first published. Declare it in the constructor so that it is listed from the start, and to choose name, first value and behaviour:

```cpp
switch_topic("points", {.warning = "SLAM gets no points"});                     // logged as WARN when switched off
switch_topic("preview", {.parameter = "enable_preview", .on = false, .clear = true,
                         .on_change = [this](bool on) { if (on) draw(); }});
// ... later, in a callback
if (publishes("preview")) publish("preview", make_preview());                   // skip work done only for this topic
```

A sensor that publishes through `context().topics()` passes its node's name as the last argument of `publish`, and the node calls `switch_topic`.

---

## Executor and Strand (execution model)

```
node A queue: [a1, a2, a3] ─┐
node B queue: [b1]         ─┼─▶ Executor shared queue ─▶ N worker threads
node C queue: [c1, c2]     ─┘
```

- All callbacks run on the single `Executor` worker pool (`Context::Options::executor_threads`). Timers, action servers, the network and the console have threads of their own: [the list](architecture.md#threads).
- Each node has one **serial queue (`Strand`)**. It is not a thread, just a queue and a "running" flag. A node's work is placed on the shared queue **one item at a time**. Therefore:
  - Subscription and timer callbacks within one node **never run concurrently** → node members need no locks.
  - Different nodes run **in parallel** on the same pool.
  - Waiting work stays in the queue and does not occupy a worker thread.
  - One callback at a time: after each one, a subscription, a node or a `Reentrant` callback with more to do goes to the end of the line if something else waits. A slow subscription delays the rest of its node by one callback, not until its own queue is empty.

```mermaid
sequenceDiagram
    participant T as Publishing thread
    participant S as Node A's Strand
    participant X as Executor queue
    participant W as Worker
    T->>S: post(a1)
    S->>X: was empty → enqueue one drain task
    T->>S: post(a2) — already running → only appended to the queue
    X->>W: drain
    W->>W: run a1
    W->>W: run a2 (same drain, or back to the end of the Executor queue if other work waits)
    W-->>S: clear the running flag when the queue is empty
```

### CallbackGroup

```cpp
enum class CallbackGroup { MutuallyExclusive, Reentrant };
```

- Default `MutuallyExclusive`: goes through the node's queue (as described above).
- `Reentrant`: skips the queue and goes straight to the Executor. Use it **only for callbacks that need parallelism**. The typical example is `TransformListener`: while a node callback waits in `lookup_transform(..., timeout)`, TF updates queued behind it on the same queue would be blocked and the lookup would always time out.

### Inline mode (`executor_threads = 0`)

- `post()` runs the work immediately on the calling thread. No threads and no lock waits, so it is **deterministic** (simulation, tests).
- Publishing to your own node from inside a callback does not re-enter; the work runs after the current callback finishes.

### What runs outside the queue (may need locks)

| What | Which thread |
|---|---|
| Service handlers | **The caller's thread** (not queued, to avoid deadlocks on synchronous calls) |
| Action `execute` | The action server's dedicated worker thread |
| Parameter `on_change` | The thread that called `set` (e.g. the caller of the parameter service) |
| `Reentrant` callbacks | Any worker |

If these and queued callbacks touch **the same members**, protect them with a `std::mutex`. The built-in nodes do this too.

---

## Timers and time

```cpp
timer_ = create_timer(0.1, [this] { tick(); });   // every 0.1 s, on the node's queue
timer_.cancel();                                   // safe to call more than once
timer_.calls(); timer_.missed(); timer_.period();
```

- The period (`period`, seconds) must be greater than 0 and cannot be changed after creation (create a new timer).
- The first call happens at creation time + `period`.
- **A timer never overlaps with itself.** If a long callback misses the next tick, that tick is skipped and counted in `missed()`. If time jumps ahead, the callback is called once and the rest are counted as `missed` — **the phase is preserved**.
- Real time: a **single** scheduler thread sleeps until the nearest deadline and wakes up (no thread per timer). Short callbacks (under 200 µs last time) run directly on the scheduler thread when the node's queue is empty, to reduce latency. Timers of `create_wall_timer` have a second scheduler thread, also under simulated time.
- Simulated time: the thread that calls `set`/`advance` evaluates deadlines on the spot (no scheduler thread; deterministic).

### Time sources

| Class | `now()` | Advances |
|---|---|---|
| `SystemTimeSource` (default) | Wall-clock seconds | On its own |
| `SimulatedTimeSource(start = 0)` | Time set by the simulator | Only via `set(t)` / `advance(dt)` |

```cpp
auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
srf_engine::Context::Options options;
options.time_source = clock;          // same role as ROS use_sim_time
srf_engine::Context context(options);        // executor_threads = 0 → fully deterministic
// ...
clock->advance(0.01);                 // timers that came due run right here
```

### Devices: sensors and controls

What runs at a period derives from `device::Device` ([`device/device.hpp`](../include/srf_engine/device/device.hpp)), and `context.devices()` runs it:

| Class | What it does | Registered with |
|---|---|---|
| `device::Sensor` | `read(time, period)` takes the data and publishes it | `context.devices().add(sensor, name, period)` |
| `device::Control` | `read` fills the state interfaces, `write` sends the command interfaces | `context.devices().add(control, name, read_period, write_period)` |

The driver node registers its devices and takes them out with `remove(name)` before it is destroyed. Your App calls `context.devices().start()` once, after creating the nodes, and `context.devices().stop()` before it destroys them. A `start()` that returns `false` has stopped what it had started.

There are two loops, so a slow sensor does not hold up control: one does every `read` of the sensors and then the functions given to `add_sensor_hook`, the other every `read` of the controls, the functions given to `add_control_hook` (each controller of srf-control gives its own), and every `write`. Functions run in the order they were added, each at its own period, and can be added and removed (`remove_control_hook(name)`) at any time. A period that was missed is counted, not made up for (`sensor_counts()`, `control_counts()`). Under simulated time both run on the thread that moves the clock, sensors first.

The hardware itself (open, close, reconnect) derives from [`hardware::Hardware`](../include/srf_engine/hardware/hardware.hpp). A device with motors also implements its E-STOP: `e_stop(level)` (`EStop::ReleaseTorque`, or `EStop::HoldTorque` to stop with the torque on), `e_stop_reset()` and `e_stop_level()`.

---

## Parameters

### Declaring

```cpp
auto speed = declare_parameter<double>("max_speed", 0.5,
    [](double v) { return v > 0.0; },                 // validator (false = reject)
    [this](double v) { logger().info("max_speed=%.2f", v); });  // change callback
speed.value();   // always the current value
double s = speed; // implicit conversion also works
speed.set(0.7);
```

- Value types (`ParamValue`): `bool`, `int64`, `double`, `string`, and a `vector` of each.
- An `int` literal as in `declare_parameter("n", 3)` is declared as `int64`; `"text"` is declared as `string`.
- Declaring the same name twice throws `ParameterAlreadyDeclaredError`.

### Live values and read-only wiring

A parameter set through `<node>/set_parameters` must take effect, or be refused. Two kinds:

- **Tuning values** (rates, thresholds, limits, gains, flags): read `.value()` where you use it, or apply the change in `on_change`. A period that drives a timer is applied by rebuilding the timer:

```cpp
period_ = declare_parameter<double>("period", 1.0, [](double v) { return v > 0.0; }, [this](double period) {
  timer_.cancel();
  timer_ = create_timer(period, [this] { tick(); });
});
```

- **Wiring fixed at startup** (topic and frame names used to create subscriptions, plugin selectors, file paths, one-shot boot choices): declare it read-only, as in ROS 2. Its value still comes from the defaults and initial values below; after that `set_parameters` and the node's own `set_parameter` refuse it with a reason, and `describe_parameters` reports `read_only`.

```cpp
const std::string topic = declare_parameter<std::string>("scan_topic", "scan",
    srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.description = "input scan", .read_only = true});
```

Passing a literal `{}` as the third argument is ambiguous (validator or descriptor): pass `nullptr` for "no validator" when you also give `on_change`.

### Initial values and precedence

```mermaid
flowchart LR
    D["Default in code"] --> N{"In the node constructor's parameters<br/>{name: value}?"}
    N -- yes --> V1[that value]
    N -- no --> V0[default]
    V1 & V0 --> O{"In Context::Options::parameters<br/>{node: {name: value}}?"}
    O -- yes --> V2["that value (highest priority)"]
    O -- no --> KEEP[previous value]
    V2 & KEEP --> CHK{"Same type as the default<br/>and passes the validator?"}
    CHK -- no --> ERR["Exception: ParameterTypeError /<br/>ParameterRejectedError"]
    CHK -- yes --> OK[declared · parameter_events published]
```

- When an override exists, **the default itself must also pass the validator** (to catch broken declarations).
- `context.parameters().unused_overrides()` finds initial values that no node declared (typos). `App` logs them as a warning, except topic switches, which may be declared later.
- A whole number given for a `double` parameter is widened, for initial values only: `set_parameters` needs the declared type.

### App settings (`AppConfig`, usually `configs/app.yaml`)

These are not parameters, and nothing loads them automatically. The App code loads the file itself with `srf_engine::AppConfig::load(path)` (in [`app_config.hpp`](../include/srf_engine/app_config.hpp)). The file is a list of settings files:

```yaml
extends: ../../base/configs/app.yaml   # optional, see below
configs:
  realsense: ./realsense.yaml            # name → file
packages:
  srf_recycling_ws_description: /home/pi/...   # name → path, for package:// (relative paths: from this app.yaml)
lang: ./lang                                   # the texts of this App, one file per language
network:
  security: true                               # off when not written. false: anyone may attach and the keys below are not used
  secret_key_file: ../secrets/robot.key        # this App's secret key (srf key new), the only secret here
  clients:                                     # who may attach, with their public keys. First fitting line wins; empty: nobody
    - {name: pc, public_key: "mC4v…8Xs="}
    - {name: [viz, "/srf_.*/"], public_key: ["mC4v…8Xs=", "mC4v…8Xs="]}   # names and regular expressions; one key per machine
  servers:                                     # Apps this one knows, see peer-network.md section 9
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

- `app.config("realsense")` returns that file read with `yaml::load`, as a `Json`. It is `std::nullopt` when the name is not listed, and it throws when the file is listed but cannot be read. The file is re-read on every call.
- `app.packages()` returns the table as name → path. The App passes it on explicitly as `Context::Options::packages`; nodes and viz read it back with `context.packages()` and resolve a URDF mesh with `srf_engine::resolve_package_uri(packages, uri)` (`package://<pkg>/<rest>` → `packages[<pkg>]/<rest>`, `file://x` → `x`, a plain path stays as it is, an unknown package → `std::nullopt`).
- `app.lang()` returns the folder of the texts, empty when not written. The App passes it on as `Context::Options::lang`.
- `app.add_network(options.network)` puts the `network` section into the network options: `security` (a value given as the second argument wins, usually `net::security_argument(args)`), the secret key when none is set yet (so `--secret-key-file` wins; not read with security off), the clients, the servers and the Apps. `app.add_tool_network(options, opens, security)` does the same for a program that may only attach: with `opens = false` security is on when a key was given or any of those fields is written. `app.clients()` and `app.servers()` give them separately. Unknown keys in this section, a missing `public_key` in `clients`, a key file others can read, and any of `secret_key_file`, `clients`, `apps`, `encrypt` (even empty) or a server's `public_key` without a `security` line are errors. An App with none of this is open to everyone on the network ([how to make a key](peer-network.md#keys-one-pair-per-app)).
- Nothing is passed to nodes automatically. The App takes values out and hands them to the nodes it creates. Command-line and environment values should win over the file, and the file wins over defaults in code.
- `srf_engine::load_parameters(path)` reads a file as the parameters of one node (`to_parameters(json)` does it for a `Json`): nested maps become names with dots, `matcher: {tracking_device: cpu}` → `matcher.tracking_device`.
- Paths inherited from a base app.yaml are resolved against the app.yaml that was loaded.

#### Paths in settings files

| Written | Starts at |
|---|---|
| `./x.yaml`, `../x.yaml` | the folder of the file it is written in |
| `configs/x.yaml` | the base folder |
| `package://<name>/x.yaml` | the folder of that package |

The base folder is, in this order: what the program gives (`AppConfig::load(path, base)`), the field `base:` of `app.yaml` (`base: ../`), or the project of the file, which is the folder that holds `configs/`. A file of another package keeps to its own project. `app.paths()` holds `packages` and `base` together (`yaml::Paths`); pass it when you read other files (`yaml::load`, `load_config_file`, `WorldConfig::load`). A path without `./` that only exists next to the file is refused, and the message tells you to write `./`.

### YAML `extends` (srf extension)

Every file read through `srf_engine::yaml::load` can inherit; this is not part of YAML. If the top-level map has `extends: ./base.yaml`, the base is loaded first, recursively. `extends` can also be a list such as `[./a.yaml, ./b.yaml]`, applied in order. For the paths see [above](#paths-in-settings-files). The child is deep-merged over the base: maps merge key by key, while scalars and lists are replaced. The `extends` key is dropped. A cycle throws `std::runtime_error` naming the chain of files. `yaml::parse(text)` sees only text, so it does not resolve `extends`.

`load` also takes `texts` (path → text): the text of a document that is not saved yet is read instead of the file on disk, also when another file inherits it. `ConfigFileOptions::texts` does the same for `load_config_file`.

### Changing a hand-written YAML file

`yaml::save(value, path)` writes the whole file anew: comments and `{…}` notation are gone. For a file that people write, use `yaml::save_update(value, path, opened)` (or `yaml::update(text, value)` on text): only the lines whose value differs change.

```cpp
auto document = srf_engine::yaml::parse(text);   // as written, extends not resolved
document["objects"]["can_1"]["mass"] = 0.013;
srf_engine::yaml::save_update(document, path, path);   // one line differs, its comment stays
```

- The same value gives the same text to the letter, and the file is not written. Numbers are compared to the 15 digits that are written.
- Removing an entry removes its lines, comments inside them included; a comment on a line of its own above it stays. A map that only got another name keeps everything else. Moving an entry elsewhere is a removal and an addition: call `yaml::move(text, from, to)` first and its comments, also those right above it, go along.
- `opened` is the file the document was read from. Saving under another name starts from that text, so its comments go along and old comments of an overwritten file do not end up next to new values. `""` starts a new text.
- New maps and lists go on one line when they fit in 100 characters.
- The result is read back before it is written. If it does not give the value (a `nan`, say), `std::runtime_error` is thrown and the file stays as it was.

### Changing

`set` order: declared? → read-only? (`ParameterRejectedError`, "read-only") → same type? (`ParameterTypeError`) → validator (`ParameterRejectedError`) → store value → call `on_change` → publish `parameter_events`.

- **`on_change` is called even if the value is unchanged** (no event is published).
- `on_change` runs on the thread that called `set` ([outside the queue](#what-runs-outside-the-queue-may-need-locks)).

### Parameter services

Every node automatically gets 5 services with the same names as ROS 2 (`srf_engine::msgs::rcl_interfaces`).

| Service | Request → response |
|---|---|
| `<node>/get_parameters` | `GetParametersRequest{names}` → `GetParametersResponse{values}` (unknown names get `type=NotSet`) |
| `<node>/set_parameters` | `SetParametersRequest{parameters}` → `SetParametersResponse{results}` (one by one, failure `reason`) |
| `<node>/set_parameters_atomically` | Same. If any fails, earlier changes are rolled back (`on_change` may be called again then) |
| `<node>/list_parameters` | `ListParametersRequest{prefixes, depth}` → `ListParametersResponse{result}` |
| `<node>/describe_parameters` | `DescribeParametersRequest{names}` → `DescribeParametersResponse{descriptors}` (name, type, read_only, description) |

```cpp
#include "srf_engine/parameter_rpc.hpp"
using namespace srf_engine::msgs::rcl_interfaces;

SetParametersRequest request;
request.parameters.push_back({"enabled", srf_engine::parameter_value_message(srf_engine::ParamValue{false})});
auto response = call_service<SetParametersRequest, SetParametersResponse>("collision_monitor/set_parameters", request);
```

`parameter_value_message` / `param_value_from_message` convert between `ParamValue` and the wire message. When connected over the network, parameters of nodes in other processes are changed the same way.

### parameter_events and log_level

- Every declaration and change publishes `ParameterEvent{node, name, declared, old_value, new_value}` on the `parameter_events` topic (`QOS_PARAMETER_EVENTS`) (disabled with `publish_parameter_events=false`). The value of a text parameter whose name contains `token`, `key`, `password` or `secret` is `<hidden>` there and in `diagnostics`: both go to every connected App.
- Every node has a `log_level` parameter (string, default `"INFO"`; `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`), so the log level can be changed at runtime.

---

## Services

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
    participant C as Caller
    participant R as ServiceRegistry
    participant H as Local handler
    participant P as PeerNetwork
    C->>R: call("enable", req)
    alt local server exists
        R->>H: runs immediately on the calling thread
        H-->>C: Res (handler exceptions propagate as-is)
    else no local server, network available
        R->>P: to a remote peer (response matched by request_id, default 5 s timeout)
        P-->>C: Res
    else nowhere
        R-->>C: ServiceNotFoundError
    end
```

- One service name has **one** server only (a second registration throws).
- If the request/response types differ from the server's, `ServiceTypeError`.
- Calls are synchronous and the handler runs on **the calling thread**, so use an [action](#actions) for long-running work.
- A service handler may call other services (it is not queued, so there is no deadlock — [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) does this).

---

## Actions

Like ROS 2 actions, these are long-running tasks with **Goal (what) → Feedback (progress) → Result (outcome)**. They can be canceled.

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

### Structure

| What | Name | Notes |
|---|---|---|
| Send goal | service `<action>/send_goal` | `SendGoalRequest{goal_id, goal}` → `{accepted, server}` (`server`: id of the App that took it) |
| Cancel | service `<action>/cancel_goal` | `{goal_id}` → `{canceled}`. An empty `goal_id` cancels every goal of the server: `ActionClient::cancel_all_goals()` |
| Feedback and result | topic `<action>/_action/event` | `QOS_KEEP_ALL` (so results are not lost) |

Goal ids are `goal_<random per process>_<sequence>`, so several processes (viewer, CLI, other robots) can send to the same server without collisions. Remotely, PeerNetwork forwards the same services and topics, so the API is identical. With several robots, `send_goal(goal, feedback, to)` picks the App.

**When the link to the server drops**, waiting ends at once: `result()` returns with `GoalStatus::Unknown` (ROS 2 `STATUS_UNKNOWN`), also when the server was reached through relays. Nothing is kept or resumed. The server goes on with the goal it has (as in ROS 2); after the reconnect (1 s retry) look at its state if you need to and send a new goal, which replaces the old one on a server that preempts, such as `navigate_to_pose`. A drop shorter than the link's own timeout is not a drop.

Waiting ends the same way when this App itself shuts down (`Context::shutdown()`).

While a goal is executed, `net::message_origin()` is the App that sent it (`id` and `name`; `!remote()` when it was sent inside this App), as in topic callbacks and service handlers. `handle.origin()` is the same id, kept with the goal. Through relays it is still the App that sent the goal first, so check `PeerNetwork::peers()` for whether it is linked directly. A goal this App sends from inside a callback for another App's message carries that App's id.

### Execution flow

```mermaid
sequenceDiagram
    participant C as ActionClient
    participant S as ActionServer
    participant W as Server worker thread
    C->>S: send_goal (service)
    alt GoalCallback is false / type mismatch
        S-->>C: accepted=false → status Rejected (done immediately)
    else accepted
        S-->>C: accepted=true (queued)
        S->>W: take one from the queue, execute(handle)
        loop progress
            W-->>C: feedback event → feedback callback
        end
        C->>S: cancel_goal (optional) → only sets the cancel flag
        W-->>C: result event (Succeeded / Canceled / Aborted)
    end
```

### States

```mermaid
stateDiagram-v2
    [*] --> Accepted: send_goal accepted
    [*] --> Rejected: GoalCallback false · type mismatch
    Accepted --> Succeeded: execute returned a value (no cancel request)
    Accepted --> Canceled: cancel was requested (returned or threw, including cancel before start)
    Accepted --> Aborted: execute called abort() or threw · client shutdown
    Accepted --> Unknown: the link to the server dropped
```

### Behavior you must know

- **A server runs one goal at a time**, in order, on a dedicated worker thread (the last constructor argument, `workers`, sets how many run at once). A new goal does not stop the current one; it waits at the back of the queue (no preemption). `ActionServer::pending()` is the number of accepted goals not started yet, so a running `execute` can see that a newer goal is waiting. With several `workers`, `handle.order()` tells which goal came later: they may not start in that order.
- **Cancellation is cooperative.** `cancel_goal` only sets a flag; `execute` must check `is_cancel_requested()` and finish on its own. Canceling a goal that has not started yet ends it as `Canceled` without running it. Canceling a goal that does not exist (already finished) returns `false`.
- If a cancel was requested, the status is `Canceled` even if `execute` returns a normal value; the returned value is included in the result.
- To fail with a reason, call `handle.abort()` and return the result: the status is `Aborted` (also after a cancel request) and the client gets the result with it, as with `abort(result)` of ROS 2.
- If `execute` throws, the status is `Aborted` too, but there is no result value (the reason goes to stderr).
- **If `result(timeout)` does not finish within the timeout, it returns `status = Accepted` with no result** (not an exception). It means "still running", so always check `status`. Without a `timeout` it waits until completion. Repeated calls return the same result.
- If there is no server, or this App is closing, `send_goal` throws `ServiceNotFoundError`.
- When the server App closes, the last result may not arrive: the client then sees `Unknown`.
- Calling `shutdown()` on (or destroying) the client ends any unfinished goals as `Aborted`.
- If the result type does not match (`any_cast` fails), the status becomes `Aborted`.
- `ClientGoalHandle::status()` is `Accepted` until finished; `accepted()` is `true` unless `Rejected`.

---

## TF (coordinate transforms)

TF lives in [srf-tf](https://github.com/dooboostore-robotics/srf-tf): `srf_tf::Buffer`, `TransformListener`, `TransformBroadcaster`, `StaticTransformBroadcaster` and the nodes robot_state_publisher and tf_echo — see its README. Odometry and the EKF are in [srf-localization](https://github.com/dooboostore-robotics/srf-localization). The engine keeps the math and the shared topic names.

### math

`srf_engine::math` in [`math.hpp`](../include/srf_engine/math.hpp): `from_yaw`, `yaw_of`, `from_rpy`, `to_rpy`, `from_axis_angle`, `multiply`, `rotate`, `normalize`, `conjugate`, `compose(outer, inner)`, `inverse`, `apply(t, point)`, `slerp`, `interpolate`, `kIdentity`.

Topic name constants (`msgs.hpp`): `JOINT_STATES_TOPIC_NAME` (`joint_states`), `ROBOT_DESCRIPTION_TOPIC_NAME` (`robot_description`), `POINTS_TOPIC_NAME` (`points`: the points seen now, `PointCloud2` in the sensor frame, the robot's own body removed), `MAP_SURFACE_TOPIC_NAME` (`map_surface`: accumulated 3D map surface, `map` frame), `MAP_SURFACE_LOADED_TOPIC_NAME` (`map_surface_loaded`: latched 3D surface of a loaded map, `map` frame; empty on unload), `MAP_MESH_LOADED_TOPIC_NAME` (`map_mesh_loaded`: its faces, `srf_msgs/Mesh`), `MAP_SPLATS_LOADED_TOPIC_NAME` (`map_splats_loaded`: its Gaussian splats, `PointCloud2`), `MAP_PATH_TOPIC_NAME` (`map_path`: latched `Path` of the poses corrected by a SLAM loop closure, `map` frame, each with its own stamp), `DIAGNOSTICS_TOPIC_NAME`, `DIAGNOSTICS_AGG_TOPIC_NAME`, `DIAGNOSTICS_TOPLEVEL_STATE_TOPIC_NAME`. The engine only defines these names; the nodes that publish them are in other repos. `TF_TOPIC_NAME` and `TF_STATIC_TOPIC_NAME` are in srf-tf.

---

## URDF

```cpp
#include "srf_engine/urdf.hpp"
srf_engine::UrdfRobot robot = srf_engine::parse_urdf(text);                       // throws srf_engine::UrdfError on failure
srf_engine::UrdfRobot robot2 = srf_engine::parse_urdf(text, {{"namespace", "r1_"}}); // xacro ${name} substitution
```

- Reads URDF XML with only the standard library and builds `UrdfRobot{name, root, links, joints, materials}`.
- Links: `visuals` and `collisions` (`box`, `cylinder`, `sphere`, `mesh`, `xyz`/`rpy`, material).
- Joints: `type` (`fixed`/`continuous`/`revolute`/`prismatic`/`floating`/`planar`), `parent`, `child`, `xyz`, `rpy`, `axis`, limits (`lower`/`upper`/`velocity`). `movable()` = continuous, revolute, prismatic.
- **The structure is validated**: duplicate names, references to missing links, links with two parents, root, connectivity.
- xacro support is limited to `${name}` argument substitution (no macros, conditionals or includes).

Publishing TF from a URDF is done by [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher.md) (srf-tf).

---

## Messages (srf_engine::msgs)

SRF messages are plain C++ value types (`struct`s with defaults) that use **the same names and fields** as ROS messages. Time (`Time`) is `double` seconds. Every field, and what differs from ROS 2: [messages](messages.md).

| Package | Types |
|---|---|
| std_msgs | `Header`, `String`, `Bool`, `Empty`, `ColorRGBA` |
| geometry_msgs | `Vector3`, `Point`, `Point32`, `PointStamped`, `Quaternion`, `Pose`, `Pose2D`, `PoseStamped`, `PoseWithCovariance(Stamped)`, `Twist`, `TwistStamped`, `TwistWithCovariance`, `Transform`, `TransformStamped` |
| nav_msgs | `Odometry`, `Path`, `OccupancyGrid`, `MapMetaData` |
| sensor_msgs | `LaserScan`, `JointState`, `Imu`, `Image` (`jpeg`, `rgb8`, `bgr8`, `16UC1`), `CameraInfo` (with `RegionOfInterest`), `PointCloud2` (with `PointField`), `NavSatFix` (with `NavSatStatus`; altitude NaN = unknown), `Joy`, `JoyFeedback`, `BatteryState` |
| tf2_msgs | `TFMessage` |
| srf_msgs | `Audio`: a piece of sound (PCM). `Mesh`, `MeshBlock`, `Index3D` ([`msgs/srf_msgs.hpp`](../include/srf_engine/msgs/srf_msgs.hpp)): a colored triangle mesh in blocks, only the changed ones; `make_mesh` splits a whole mesh. `seq` counts the messages and the alpha of a color tells where a face comes from. `EsdfAndGradientsRequest` · `EsdfAndGradientsResponse` (the service `EsdfAndGradients`, without the clearing fields) have no wire codec: one process only. On the wire positions take 16 bits per axis within a block, normals and colors 8 bits |
| diagnostic_msgs | `DiagnosticArray`, `DiagnosticStatus`, `KeyValue` |
| rcl_interfaces | `Log`, parameter service messages ([`msgs/rcl_interfaces.hpp`](../include/srf_engine/msgs/rcl_interfaces.hpp)) |
| std_srvs | `SetBoolRequest/Response`, `TriggerRequest/Response` |
| SRF-specific | `MapMarker`, `MapZone`, `MapMarkers` ([map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md)) |
| control_msgs | [`msgs/control_msgs.hpp`](../include/srf_engine/msgs/control_msgs.hpp) (`follow_joint_trajectory`) |
| nav2 / moveit | not in the engine: [srf-nav](https://github.com/dooboostore-robotics/srf-nav) (`srf_nav/msgs.hpp`), [srf-map](https://github.com/dooboostore-robotics/srf-map) (`srf_map/map_srv.hpp`) and [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) (`srf_manipulation/msgs.hpp`) own them and register their wire codecs |

### Point clouds (`cloud_io.hpp`)

- `read_cloud(cloud, points, colors)` needs `x`/`y`/`z` `FLOAT32` fields, little endian and enough data, else `false`. Without an `rgb` field the points are grey.
- `make_cloud(points, colors, frame_id, stamp)` builds an unorganized cloud (`height` 1, `point_step` 16).
- `add_viewpoints(cloud, viewpoints)` / `read_viewpoints(cloud, viewpoints)`: where each point was seen from (`vp_x` `vp_y` `vp_z`), for a cloud merged from several cameras.
- `write_ply(path, cloud)` writes binary little-endian PLY (`x y z` float, `red green blue` uchar) to a temporary file, then renames it; if the disk is full the previous file stays. An optional `PlyMesh {triangles, filled}` adds faces: the last `filled` triangles are guesses and are marked `property uchar filled` on faces and on the vertices only they use. `mesh_vertices` says how many points at the end of the cloud are there only for the faces. `read_ply` reads only these layouts; without a `PlyMesh*` it returns just the map points (no face-only or filled vertices). `PlyMesh::fill` says how holes were filled (`none`, a diameter in m, `full`), and `read_ply_faces(path)` reads only the header: how many faces, filled or not.
- `keyframe_cloud_io.hpp`: the file `keyframe_clouds.bin` next to a saved map: per keyframe and sensor, the cloud in the sensor frame, thinned to one point per viewing direction, with its 6-DoF map pose. `split_keyframe_cloud` → `pack_keyframe_cloud` → `write_keyframe_clouds`, and `read_keyframe_clouds` back, or `KeyframeCloudReader` for a file that arrives in pieces (sizes, checksums and poses are checked: `std::runtime_error` on a broken file). Written by srf-cartographer.

### Type names (`message_type_name`)

`srf_engine::msgs::message_type_name<T>()` returns the same name as ROS, e.g. `"nav_msgs/Odometry"`. It is used in viewer panels, logs and error messages, and **by the network and bag to tell types apart**. Types without a registered name fall back to `typeid(T).name()` (compiler-specific).

Name your own message types at global scope:

```cpp
namespace my_robot {
struct BatteryState { double voltage = 0.0; double percent = 0.0; };
}
SRF_MESSAGE_NAME(my_robot::BatteryState, "my_robot/BatteryState")
```

Within one process, any C++ type can be used as a topic as-is. To send it to another process or record it, you must also register serialization functions ([PeerNetwork docs](peer-network.md), [bag docs](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md#recording-your-own-message-types)).

---

## Logging and rosout

```cpp
logger().info("goal reached x=%.2f", x);              // printf format (use .c_str() for std::string)
logger().warn_throttle(1.0, "battery low: %.1fV", v);  // at most once per second from the same site (file:line)
logger().info_once("controller ready");                // only the first time from the same site
logger().debug("%zu ranges", n); logger().error("no scan"); logger().fatal("motor board is gone");
```

```mermaid
flowchart LR
    L["logger().warn(...)"] --> LV{"at or above log_level?"}
    LV -- no --> X[goes nowhere]
    LV -- yes --> C["Console<br/>(printed by a separate thread — never blocks the control loop)"]
    LV -- yes --> R["rosout topic<br/>rcl_interfaces/Log: time · level · node · message · file · function · line"]
    R --> V["srf topic echo rosout · viewer log tab · bag recording"]
```

- Levels: `DEBUG=10`, `INFO=20`, `WARN=30`, `ERROR=40`, `FATAL=50` (same numbers as Python logging). Each node filters by its `log_level` parameter.
- The caller's **file:line** is recorded automatically (`std::source_location`).
- Throttle intervals use node time (`now()`), so they are correct under simulated time too.
- With the environment variable `SRF_LOG_TIME` set, console lines start with the wall-clock time.
- If the console queue overflows, messages are dropped and the drop count is reported on the next line. `FATAL` is written immediately.
- `rosout` is published with `QOS_DEFAULT`.
- The console shows the text in the language of the program, `rosout` always the English one: [Texts in the language of the reader](translations.md).
- Code outside nodes (engine internals such as the executor, timers, network and TF) writes to the console only, in the same format: `srf_engine::system_log(srf_engine::LogLevel::Warn, "srf.net", "invalid address: %s", text.c_str());`

---

## Extensions

Extensions attach to `srf_engine::App` (ROS 2 bridge, bag recording and playback …). The engine only knows the interface; implementations and their external library dependencies live in their own libraries.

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

Extensions typically work through `context.topics().add_publish_hook(...)` (observes every publish; called synchronously on the publishing thread, so keep it short) plus ordinary subscribing and publishing. SRF-to-SRF connections (PeerNetwork) are not an extension; enable them with `Context::Options::network`.

- ROS 2 bridge: [ros2-bridge-srf](https://github.com/dooboostore-robotics/ros2-bridge-srf#readme)
- Recording and playback: [srf bag](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md)

---

## srf/util helpers

Small, dependency-free tools for common tasks. Headers are in [`include/srf_engine/util/`](../include/srf_engine/util/).

### `srf_engine::Json` — minimal JSON ([`json.hpp`](../include/srf_engine/util/json.hpp))

Shared by web RPC, sidecar HTTP bodies, node status messages (e.g. [scheduler](https://github.com/dooboostore-robotics/srf-scheduler#readme)) and YAML trees. Topic data uses binary; JSON is only for low-frequency, human-readable places.

```cpp
#include "srf_engine/util/json.hpp"

srf_engine::Json j = srf_engine::Json::object();
j["name"] = "recycle";
j["tags"].push("a");                                   // creates the array if missing
auto parsed = srf_engine::Json::parse(R"({"x": 1.5})");       // std::optional<Json>, nullopt on failure
double x = (*parsed)["x"].as_double(0.0);              // fallback for missing keys or other types
std::string text = j.dump();
```

- Object keys **keep insertion order** (output uses that order too).
- Key lookup is linear (meant for small objects).
- Caution: a reference returned by non-const `operator[]` can be invalidated by inserting a new key into the same object.
- Numbers are stored as a single `double`.

### `srf_engine::yaml` — YAML subset ↔ Json ([`yaml.hpp`](../include/srf_engine/util/yaml.hpp))

```cpp
#include "srf_engine/util/yaml.hpp"

srf_engine::Json config = srf_engine::yaml::load("maps/office/map.yaml");    // file (runtime_error if unreadable)
srf_engine::Json tree = srf_engine::yaml::parse(text);                         // syntax error: srf_engine::yaml::Error (line())
std::string out = srf_engine::yaml::dump(tree);                         // Json → YAML
srf_engine::yaml::save(tree, "schedule.yaml", "top comment\nsecond line");    // atomic save
```

- Supported: block maps and block lists, flow style `[a, b]` and `{k: v}` (nestable), `"…"` and `'…'` strings, numbers, `true`/`false`, `null`/`~`, `#` comments.
- Not supported (error): multi-line strings (`|` `>`), anchors and aliases (`&` `*`), tags (`!!`), multiple documents (`---`).
- `dump`: objects = `key: value` (key order preserved), lists containing objects or lists = `- ` blocks, lists of scalars = `[a, b]`, **strings are always quoted** (safe for `"0 9 * * *"`, colons and non-ASCII text such as Korean), empty object `{}`, empty list `[]`. `parse(dump(x))` equals the original `x`.
- `save`: writes to a temporary file and renames it — if power is lost mid-write, the previous file survives. `header` goes at the top as `#` comments.

### `srf_engine::compute` — GPU device for heavy computation ([`compute/opencl_device.hpp`](../include/srf_engine/compute/opencl_device.hpp))

Built only when CMake finds OpenCL (then `SRF_ENGINE_HAS_OPENCL` is defined and `OpenCL::OpenCL` is linked, both public). Picks the GPU in the order **cuda → gpu → mps** (cuda = an NVIDIA device, gpu = AMD · Intel, mps = Apple), starting at the one asked for; the caller falls back to the cpu when nothing works. Used by srf-point-cloud-reconstruction (TSDF) and srf-cartographer (`matcher.tracking_device`, `matcher.relocalization_device`).

```cpp
#ifdef SRF_ENGINE_HAS_OPENCL
std::string log;  // why devices were skipped ("cuda device missing · …")
for (const auto& device : srf_engine::compute::opencl_devices("auto", log)) { /* device.device · device.kind · device.name — try the next one if setup fails */ }
auto first = srf_engine::compute::select_opencl_device("cuda", log);  // std::optional<OpenClDevice>
#endif
```

### Others

| Header | Functions | Description |
|---|---|---|
| [`base64.hpp`](../include/srf_engine/util/base64.hpp) | `srf_engine::base64::encode(data)`, `decode(text)` | RFC 4648 standard alphabet, `=` padding. Decode returns `nullopt` on invalid characters and skips whitespace and newlines |
| [`strings.hpp`](../include/srf_engine/util/strings.hpp) | `trim`, `lower` (ASCII only), `split(text, sep)` (keeps empty pieces), `unquote`, `fixed(v, digits=3)`, `to_int`, `to_double` | `to_*` returns a value only if the whole string is a number |
| [`http.hpp`](../include/srf_engine/util/http.hpp) | `srf_engine::http::get(url, timeout_s)`, `post_json(url, body, timeout_s)`, `post(url, content_type, body, timeout_s)` | Dependency-free HTTP/1.1 client (POSIX sockets, **`http://` only**). `Response{ok, status, body, error}` |
| [`args.hpp`](../include/srf_engine/util/args.hpp) | `srf_engine::Args args(argc, argv, {"--headless"})` | `--name value`, `--name=value`, flags, positional arguments. `get("--port", 9000)`, `flag`, `numbers("--size")`, `help()`, `positional()`, `unknown()` (arguments nobody read). Non-numeric values throw `std::invalid_argument` |
| [`env.hpp`](../include/srf_engine/util/env.hpp) | `srf_engine::env::get(name, fallback)`, `flag(name, fallback)` | Fallback if missing, empty or malformed. `flag`: `0`/`false`/`off`/`no` mean false |
| [`hash.hpp`](../include/srf_engine/util/hash.hpp) | `sha1`, `sha256`, `hmac_sha256(key, msg)`, `hex`, `equal(a, b)`, `random_hex(bytes)` | Use `hmac_sha256` to authenticate messages with a secret, constant-time `equal` for comparisons, `random_hex` for nonces. SHA-1 only where a protocol mandates it, like WebSocket |
| [`random.hpp`](../include/srf_engine/util/random.hpp) | `srf_engine::Random(seed)`: `uniform(lo, hi)`, `normal(mean, stddev)`, `jitter(base, fraction)`, `chance(p)`, `pick(count)`, `next_seed()` | Same seed gives the same sequence, so tests and simulations repeat exactly. Give each child object `next_seed()` so they differ but stay reproducible |
| [`serial.hpp`](../include/srf_engine/util/serial.hpp) | `srf_engine::serial::open_serial(port, baud)`, `close_serial`, `write_bytes`, `write_line`, `set_dtr_low`, `port_exists` | Serial port for drivers: raw 8N1, non-blocking; 9600, 57600, 115200 or 230400 baud |

```cpp
#include "srf_engine/util/args.hpp"

srf_engine::Args args(argc, argv, {"--headless"});
const int port = args.get("--port", 9000);
const bool headless = args.flag("--headless");
if (args.help()) { print_usage(); return 0; }
for (const auto& bad : args.unknown()) std::fprintf(stderr, "unknown argument: %s\n", bad.c_str());
```

---

## Multiple processes · multiple machines

`Context::Options::network` (or the `App` constructor taking `net::PeerNetworkOptions`) exchanges topics, services, actions and parameters with other SRF processes over TCP. Node code does not change — services not available locally go to a remote peer, and topics a remote peer subscribed to are sent to it.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot";
network.host = "0.0.0.0";       // listen on 9100
network.port = 9100;
network.add_server("192.168.0.12", 9100);
// Security is off by default: anyone on the network may attach. With keys, only listed Apps
srf_engine::App app(create_nodes, network);
```

For details (sending only subscribed topics, QoS propagation, keys and encryption, auto-discovery, fragmenting large messages, etc.), see the **[PeerNetwork docs](peer-network.md)**.

---

## See also

- [Architecture](architecture.md) · [Messages](messages.md)
- [Built-in node list](nodes/README.md) — SLAM, maps, navigation, safety
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) · [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README.md) · [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md)
- [PeerNetwork](peer-network.md) · [bag recording and playback](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md) · [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf/blob/main/README.md)
- The tests double as usage examples: [`tests/`](../tests/) (`test_topics.cpp`, `test_timers.cpp`, `test_parameters.cpp`, `test_urdf.cpp`, `test_util.cpp`, `test_net.cpp`, `test_nodes.cpp`, `test_action.cpp`, `test_concurrency.cpp` …)
