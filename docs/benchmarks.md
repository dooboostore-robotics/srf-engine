# SRF performance — in reproducible numbers

SRF doesn't just claim to be "faster than ROS 2". We measure both on **the same machine, in the same container, with the same scenarios**, and keep the code and results in this repository. Anyone can re-run them with a single command, and the table keeps the rows where SRF loses, too.

## Re-run in one line

```bash
./benchmarks/compare.sh            # SRF vs ROS 2 (builds both inside the official ros:lyrical image and runs them in turn)
./benchmarks/compare.sh --quick    # short run (1~2 min)
ROS_IMAGE=ros:jazzy ./benchmarks/compare.sh
```

Results are written to `benchmarks/results/<date>-<image>/`: `srf.json`, `ros2.json`, `results.md` (the table below), `env.md` (CPU, kernel, compiler).

To measure SRF only:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --target srf_perf -j 4
./build/srf_perf                 # everything
./build/srf_perf --filter net.   # network only
./build/srf_perf --json out.json
python3 benchmarks/compare.py new.json old.json --labels "after,before"   # before/after comparison of your change
```

## Results (SRF vs ROS 2 Lyrical)

| Scenario | Unit | SRF | ROS 2 | SRF is |
|---|---|---:|---:|---:|
| `net.rtt_64B` | us | 55.00 (p99 142.4) | 225.96 (p99 392.4) | 4.1× faster |
| `net.rtt_1KiB` | us | 56.25 (p99 99.1) | 334.17 (p99 587.3) | 5.9× faster |
| `net.rtt_64KiB` | us | 202.92 (p99 308.7) | 285.50 (p99 401.9) | 1.4× faster |
| `net.rtt_1MiB` | us | 1850.96 (p99 2708.4) | 2055.17 (p99 12208.1) | 1.1× faster |
| `net.rtt_64B_under_camera` | us | 310.17 (p99 6285.8) | — | — |
| `net.throughput_1KiB` | Mmsg/s | 0.90 | 0.00172 | 524.5× faster |
| `net.throughput_64KiB` | Mmsg/s | 0.031 | 0.0026 | 11.9× faster |
| `net.rpc_rtt` | us | 70.17 (p99 119.4) | 153.00 (p99 228.8) | 2.2× faster |
| `intra.publish_deliver` | ns/msg | 130.21 | 1664.27 | 12.8× faster |
| `intra.throughput_pool4` | Mmsg/s | 4.16 | 0.24 | 17.7× faster |
| `intra.publish_deliver_recording` | ns/msg | 326.22 | — | — |
| `intra.publish_parallel4` | Mmsg/s | 20.65 | — | — |
| `intra.rtt_pool4` | us | 32.21 (p99 59.9) | 46.04 (p99 101.8) | 1.4× faster |
| `codec.encode_scan_360` | ns/msg | 644.74 | — | — |
| `codec.decode_scan_360` | ns/msg | 715.27 | — | — |
| `codec.encode_odom` | ns/msg | 154.26 | — | — |
| `intra.fanout_1MiB_x10` | us/msg | 1.19 | 8.37 | 7.0× faster |
| `intra.fanout_1MiB_x10_reuse` | us/msg | 1.13 | — | — |
| `timer.jitter_100Hz` | us | 134.54 (p99 7026.4) | 839.08 (p99 7866.8) | 6.2× more accurate |
| `timer.jitter_1kHz` | us | 31.92 (p99 2965.3) | 52.92 (p99 3662.8) | 1.7× more accurate |
| `timer.jitter_1kHz_pool4` | us | 81.38 (p99 3477.0) | 57.42 (p99 4527.2) | 0.7× less accurate |
| `tf.lookup` | ns/op | 444.54 | — | — |
| `sim.lidar_360` | us/scan | 45.85 | — | — |

- Latency is p50 (p99 in parentheses), in us. Throughput is in Mmsg/s (million messages per second). The "SRF is" column shows how many times faster SRF is (for timers, how many times more accurate).
- Environment: image: ros:lyrical (ROS_DISTRO=lyrical) · CPU: 10 cores, aarch64, kernel 7.0.14-linuxkit · compiler: c++ (Ubuntu 15.2.0-16ubuntu1) 15.2.0 · Docker Desktop on macOS (Apple Silicon) · raw data: [`benchmarks/results/20261128-204149-ros-lyrical`](../benchmarks/results/20261128-204149-ros-lyrical/)

## Scenarios — what and how

The two programs ([`benchmarks/perf.cpp`](../benchmarks/perf.cpp), [`benchmarks/ros2/ros2_perf.cpp`](../benchmarks/ros2/ros2_perf.cpp)) measure identically named scenarios the same way. The ROS 2 side uses the common **fast setup**: intra-process comms within a process, and the default RMW between processes (Lyrical: `rmw_fastrtps_cpp`, shared memory on the same host).

| Scenario | What | SRF setup | ROS 2 setup |
|---|---|---|---|
| `intra.publish_deliver` | Time per message from publishing a small message (Twist) to delivery to a subscriber in the same process | inline executor, `Publisher` handle | intra-process, SingleThreadedExecutor (publish in batches within depth 1000, then spin) |
| `intra.publish_deliver_recording` | Same as above with the bag Recorder on (recording cost, drop count) | inline + Recorder | — |
| `intra.throughput_pool4` | Throughput with 4 workers, all messages delivered | worker pool of 4 | MultiThreadedExecutor(4), Reentrant group |
| `intra.publish_parallel4` | 4 threads publishing concurrently, each to its own topic (lock contention) | inline, each thread with its own message | — |
| `intra.rtt_pool4` | Ping-pong round-trip latency between two nodes | worker pool of 4 (a serial strand per node) | MultiThreadedExecutor(4), intra-process |
| `intra.fanout_1MiB_x10` | A 1 MiB image to 10 subscribers. A new message per publish; **creation time excluded**, delivery only | inline | intra-process, `ConstSharedPtr` callbacks |
| `intra.fanout_1MiB_x10_reuse` | Republishing the same 1 MiB message (SRF only: `shared_ptr<const T>` as is) | inline | — (not possible with the API) |
| `timer.jitter_100Hz` / `_1kHz` | Period error \|actual interval − period\| | single thread | wall timer, SingleThreadedExecutor |
| `timer.jitter_1kHz_pool4` | Period error on a worker pool | worker pool of 4 | MultiThreadedExecutor(4) |
| `net.rtt_<size>` | Ping → echo → pong round trip between **two processes** (fork). 64 B ~ 1 MiB | PeerNetwork (TCP loopback) | default RMW, reliable, KEEP_ALL |
| `net.throughput_<size>` | Lossless throughput (messages received / elapsed time) | KEEP_ALL | reliable, KEEP_ALL |
| `net.rpc_rtt` | Service call round trip (SetBool) | PeerNetwork RPC | `std_srvs/SetBool`, async + future |
| `net.rtt_64B_under_camera` | 64 B command round trip while sending a 1 MiB image at 10 fps (do large messages block commands?) | PeerNetwork, same connection | — (not yet) |
| `codec.encode_scan_360` etc. | Serialization cost for remote transport (LaserScan 360, Odometry) | `topic_codec` | — |
| `tf.lookup`, `sim.lidar_360` | SRF reference metrics (TF lookup, simulator lidar with 360 rays) | — | — |

## Reading the numbers (transparency)

- **These are Docker-on-macOS numbers.** The table above was measured inside Docker Desktop (a Linux VM) on a Mac. Absolute values are worse and noisier than on real Linux hardware. Read them as a **relative comparison** under the same conditions. Running `compare.sh` on a real device (e.g. a Raspberry Pi) gives that device's numbers.
- **Rows that vary between runs**: SRF lost `timer.jitter_1kHz_pool4` in this run (81 vs 57 us) but won in the previous one (17 vs 109 us). `codec.*` differs a lot between the container (GCC, Linux) and native macOS (clang) (scan encoding 645 ns vs 95 ns) — read it as a before/after comparison on one platform, not a cross-platform comparison.
- **Timer p99/max belongs to the OS.** On VMs and desktop OSes, multi-ms spikes hit both sides. p50 shows the framework difference better. Single-thread 1 kHz flips between SRF and ROS 2 from run to run (the difference is at noise level).
- **ROS 2 network throughput uses the default settings.** Bursting with reliable KEEP_ALL becomes very slow because of Fast DDS's default flow control and retransmission recovery. Fast DDS XML tuning (history memory, heartbeat period, shared-memory segment size) could improve it, but here we measure it **as installed**. The receiver reports when it reaches the expected count or sees no new message for 5 s (longer than DDS recovery time).
- **ROS 2 has strengths too.** DDS gives fine-grained QoS (deadline, liveliness), UDP and multicast transport, and many language bindings. SRF chooses simplicity: TCP peer connections (+ automatic discovery via UDP announcements on the same network), only the QoS it needs, and C++ only. At the scale of hundreds of robots all connected to each other, full TCP meshing (N²) is at a disadvantage against DDS.
- If you need more scenarios or think a measurement is unfair, change both files together. The rule: same name = same measurement.

## Optimization log

Before/after numbers measured under the same conditions (native macOS, several runs).

| Change | Metric | Before | After |
|---|---|---|---|
| Peer send queue: drop according to QoS + backpressure for KEEP_ALL | `net.throughput_1KiB` delivery rate | **10.6%** (21k/200k, the rest lost) | **100%** |
| 〃 | `net.throughput_64KiB` delivery rate | **18.5%** | **100%** (4.5 GB/s) |
| Write: queued frames in one `sendmsg` (up to 256) | `net.throughput_1KiB` | 0.22 Mmsg/s | 1.3 Mmsg/s |
| Read: several frames per buffer, large payloads read directly without a buffer (one copy removed) | `net.rtt_1MiB` p50 | 495 us | 413~460 us |
| Small, sparse frames with an empty queue are sent directly by the publishing thread, non-blocking | `net.rtt_64B` p50 | 41.5 us | 34 us |
| Short timer callbacks run directly on the scheduler thread (when the node's strand is idle) | `timer.jitter_1kHz` worker pool p50 | 17.8 us | ≈ same as single thread (9~15 us) |
| Two-stage timer wait (wake 2 ms before the deadline and wait out the rest in short steps) | `timer.jitter_100Hz` p50 | 550~630 us | 135~180 us |
| Numeric arrays (float/double) copied with one memcpy instead of per element (little-endian hosts) | `codec.encode_scan_360` | 1410~1500 ns | 94~98 ns |
| 〃 | `codec.decode_scan_360` | 517~524 ns | 161~164 ns |
| 〃 | `codec.encode_odom` (covariance 2×36) | 323~329 ns | 52~58 ns |
| Per-topic (channel) locks + publish hooks as an immutable list swapped atomically (global lock removed) | `intra.publish_parallel4` (4 threads, own topics) | 5.1~5.4 Mmsg/s | 19~44 Mmsg/s |
| 〃 (single-thread cost) | `intra.publish_deliver` | 100~102 ns | 104~107 ns (no difference) |
| Executor: wake only when a worker is sleeping | `intra.rtt_pool4` p50 / p99 | 4.5 / 16~21 us | 4.4 / 15~20 us (noise level) |

- Ranges from 3~5 runs on a Mac desktop (with a browser and IDE running, load 5~8). Parallel publishing varies a lot between runs depending on core assignment.
- When parallel publishing was first measured, the four threads sent **the same message object**, and `shared_ptr` reference-count contention masked the lock improvement (2.9 Mmsg/s). The scenario was fixed so each thread sends its own message, as in real use.

### Sanitizers

Core and bag tests run with `-DSRF_SANITIZE=thread` / `address,undefined` (on every CI run). Found and fixed so far:

| Tool | Finding | Fix |
|---|---|---|
| TSan | Thread handles of a peer dropped on auth failure were touched by both the cleanup thread and the starting thread → `std::terminate` (could kill the robot) | handles behind a mutex, `join_threads()` |
| TSan | During shutdown, the accept thread read the listen socket number while it was being written | shutdown order cleaned up, accept waits with `poll` |
| TSan | Control `StateInterface`/`CommandInterface` values read and written by the control loop and another thread | `std::atomic<double>` |
| TSan | A test read a message outside the subscription callback (test code) | made atomic |
| UBSan | `memcpy(nullptr, ..., 0)` on an empty array | skip when count is 0 |

## Large messages and commands on a slow link

On a single TCP connection, bytes queued first go out first. While a 1 MiB camera frame is being sent, a 64 B command behind it waits. This is invisible on loopback (several GB/s) but shows up on Wi-Fi and other slow links. `net.rtt_64B_under_camera` measures it: a 64 B ping round trip while sending a 1 MiB image at 10 fps.

Measured in a Linux container with loopback throttled to 100 Mbps (`ip link set lo mtu 1500; tc qdisc add dev lo root tbf rate 100mbit burst 32kb latency 100ms`) (`srf_perf --filter net.rtt --quick`).

| Setting | `net.rtt_64B` p50 | `net.rtt_1MiB` p50 | Command during camera p50 | Command during camera p99 |
|---|---:|---:|---:|---:|
| fragmenting off, OS send buffer (default) | 76 us | 179 ms | 0.15 ms | **87 ms** |
| fragmenting on, OS send buffer | 77 us | 179 ms | 0.15 ms | 87 ms |
| fragmenting on, `socket_send_buffer = 256 KiB` | 88 us | 179 ms | 26 ms | 53 ms |
| fragmenting on, `socket_send_buffer = 128 KiB` | 89 us | 179 ms | 19 ms | **30 ms** |

- Frames over 128 KiB are sent as 64 KiB fragments, and small frames (commands) slip in between fragments (`fragment_threshold`). But **bytes already in the OS send buffer can't be overtaken**, so fragmenting alone makes no difference. Only shrinking the send buffer (`socket_send_buffer`) brings the worst case (p99) down from 87 to 30 ms.
- The cost: with a smaller buffer, the **median** command latency during camera traffic **gets worse** (0.15 → 19 ms — the worst case is spread out evenly), the command round trip without a camera rises slightly (76 → 89 us), and large-message throughput on fast links (loopback) drops. So **both are off by default**; when you use large topics and commands together on a slow link, turn on `fragment_threshold` and `socket_send_buffer` **together**.
- Fragmenting alone is a net loss: in a Linux container (ros:lyrical), `net.rtt_1MiB` p50 went from 1.57~1.77 ms with fragmenting off to 2.48~2.56 ms with it on (3 runs each). Fragmenting was originally on by default and was turned off after this measurement.
- The root fix (a separate connection for large topics) is a candidate for future work.

## Other benchmarks

- `srf_nav2_bench` (in [srf-nav](https://github.com/dooboostore-robotics/srf-nav)): standalone performance of the navigation algorithms (planners, controllers).
