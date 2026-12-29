English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: One library, `srf_engine`. An App owns one Context and the nodes. A node publishes a message once; every subscriber gets the same object, one callback at a time per node, on one shared pool of worker threads. How to use each part is in the [engine guide](README.md), links to other Apps in [peer networking](peer-network.md).

## Parts

```mermaid
flowchart LR
    PUB["publish<br/>(any thread)"] --> TOP["TopicRegistry<br/>one channel per topic"]
    TS["TimeSource<br/>real or simulated"] --> TIM["TimerManager"]
    TOP --> ST["Strand<br/>one per node"]
    TIM --> ST
    ST --> EX["Executor<br/>worker threads"]
    EX --> CB["callback of the node"]
    TOP --> HOOK["publish hooks<br/>PeerNetwork · recording"]
```

| Part | Code | What it does |
|---|---|---|
| App | `app.hpp` | Creates the Context, starts the extensions, creates and owns the nodes, cleans up in the right order |
| Context | `context.hpp` | Owns everything below. Every node belongs to one |
| Node | `node.hpp` | Base class: remembers what it created and removes it in `shutdown()`; the five parameter services, `log_level`, topic switches, its own status on `diagnostics` |
| TopicRegistry | `topic.hpp` | Topic name → channel (fixed type, subscribers, latched history); calls the publish hooks |
| ServiceRegistry | `service.hpp` | Service name → handler. A name nobody has here goes to PeerNetwork |
| Actions | `action.hpp` | `ActionServer` / `ActionClient`: two services and one event topic |
| ParameterManager | `parameter.hpp` | Values per node, validators, change callbacks, `parameter_events` |
| Executor, Strand | `executor.hpp` | The worker threads, and the serial queue of a node |
| TimerManager | `time/timer.hpp` | Next due time of every timer. Two of them: the App's clock (`create_timer`) and the wall clock (`create_wall_timer`) |
| DeviceManager | `device/device_manager.hpp` | Runs every registered `Device` at its own period: `Sensor` (read) and `Control` (read, write) |
| PeerNetwork | `net/net_peer.hpp` | Topics, services and actions of other Apps ([details](peer-network.md)) |
| Codecs | `net/topic_codec.hpp`, `net/rpc_codec.hpp` | Message type ↔ bytes, for the network and for recordings |
| Diagnostics | `nodes/diagnostic_aggregator_node.hpp` | The one built-in node: [diagnostic_aggregator](nodes/diagnostic_aggregator.md) |

Headers are under [`include/srf_engine/`](../include/srf_engine/), the code under [`src/`](../src/) with the same layout.

## Threads

| Thread | How many | Starts | Runs |
|---|---|---|---|
| Worker | `executor_threads` (0 = none: work runs on the thread that posts it) | with the Context | subscription and timer callbacks |
| Timer scheduler | one per TimerManager | with the first timer, real time only | wakes at the next due time. A callback that took under 200 µs last time runs right here when the node's queue is empty, a longer one goes to a worker |
| Action worker | `workers` per `ActionServer` (default 1) | with the server | `execute` |
| Device loops | two | `context.devices().start()` | one reads the sensors, one runs control: every `read`, the control hook, every `write`. Under simulated time there is no thread: both run on the thread that moves the clock, sensors first |
| Console | one per process | with the first log line | writes the log lines to stderr |
| PeerNetwork | several, and two per connection | when `network` is set | [peer networking, section 13](peer-network.md#13-threads-and-shutdown-order) |

Service handlers have no thread of their own: they run on the caller's thread, for a call from another App on the RPC thread of PeerNetwork. What this means for locks is in the [guide](README.md#what-runs-outside-the-queue-may-need-locks).

## Flow

One message with a subscriber in another node:

```mermaid
sequenceDiagram
    participant A as node A
    participant T as channel "scan"
    participant Q as subscription of node B
    participant S as strand of node B
    participant W as worker
    A->>T: publish(message)
    Note over T: latched: also kept in the history
    alt older than lifespan, or the deadline does not match
        T--xQ: not queued, counted
    else
        T->>Q: queue the shared pointer
        opt more than depth waiting
            Q--xQ: drop the oldest, dropped() + 1
        end
        Q->>S: post, if nothing is posted yet
    end
    T->>T: publish hooks (network, recording)
    T-->>A: publish returns
    S->>W: one task on the Executor
    W->>Q: take the oldest message
    alt waited longer than lifespan
        W--xQ: dropped, counted
    else
        W->>W: callback(message)
        Note over W: an exception is printed,<br/>the next message is handled
    end
    opt node B is destroyed
        S->>Q: cancel the subscription
        Note over S: waits up to 2 s for a running callback
    end
```

A publish with another type than the first one throws in the caller. A topic that is [switched off](README.md#switching-topics-off-and-on) stops before the channel.

What happens at start and at exit is in the [App lifecycle](README.md#app), a service call in [Services](README.md#services), a goal in [Actions](README.md#execution-flow).

## States

The queue of a node (its strand):

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Waiting: work arrives, one task goes to the Executor
    Waiting --> Running: a worker takes it
    Idle --> Running: a short timer callback, on the scheduler thread
    Running --> Running: next callback, nothing else waits
    Running --> Waiting: other nodes wait, back to the end of the line
    Running --> Idle: queue empty
```

At most one thread is in **Running** for a node, so its queued callbacks never overlap. With `executor_threads = 0` there is no **Waiting**: the thread that posts runs the queue. The states of an action goal are in the [guide](README.md#states).

## Messages

The types are defined here for all srf libraries: [messages](messages.md).
