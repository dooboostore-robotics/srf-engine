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
