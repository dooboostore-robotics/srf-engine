English · [한국어](clock-sync_KO.md)

# Clocks of several PCs

Each PC has its own clock. When a robot's clock is off, message stamps from it look old or from the future, TF lookups across PCs fail, and recordings from two robots don't line up. Like ROS 2, SRF does not set clocks — chrony (NTP) does. SRF measures how far they are apart and tells you.

## What SRF shows

- The Apps screen of every viewer (web · Qt · terminal) shows each App's clock against the viewer's: `clock +1.23 s (±4 ms)` means that App's clock is 1.23 s ahead. Over the threshold it turns red and says to set it with chrony.
- Every App publishes `network/clock` on `diagnostics` every 2 s with the Apps it can reach, WARN when one is off.
- In code: `context.peer_network()->clocks()`. The same list is in the App's `srf/apps` message.
- The threshold is `PeerNetworkOptions::clock_warn_sec` (default 0.05 s). It is compared with the offset minus its uncertainty, so a slow link does not raise a false alarm.

An App on simulated time shows `simulated time` and gets no offset.

### How it is measured

Every 2 s each link exchanges four times, as NTP does ([RFC 5905](https://www.rfc-editor.org/rfc/rfc5905) §8): sent t0, received t1, answered t2, received back t3.

```text
offset = ((t1 − t0) + (t2 − t3)) / 2        round trip = (t3 − t0) − (t2 − t1)
```

The true offset is within offset ± round trip / 2, even when one direction is slower. The ping waits in the same TCP queue as the data, so on a busy link it can be late in one direction; each measurement gives a range for the true offset, from t2 − t3 to t1 − t0, and SRF keeps what all of them have in common. The range grows by 0.1 ms at both ends per second of age, so what was measured before a link got busy still helps an hour later. A step of the App's own clock is seen against its monotonic clock and taken into account. If a new range does not touch the kept one, the other clock was stepped and the old one is dropped; a step smaller than the delay of the busy direction is seen only when the link is free again. For an App behind other Apps the offsets (and uncertainties) of the links are added.

Measured on one PC with a shifted clock and an emulated link, with the best single measurement (before ranges were combined):

| Link | Error (median) | Shown uncertainty |
|---|---|---|
| loopback | 0.003 ms | ±0.03 ms |
| 3–8 ms one way, idle | 0.5 ms | ±5.6 ms |
| 20 MB/s, 3.7 MB point cloud at 3 Hz | 2.2 ms | ±8.7 ms |
| the same at 10 Hz (more than the link carries) | 98–102 ms | ±108–110 ms |

## Setting the clocks with chrony (no Internet needed)

One PC is the reference — here the laptop, `192.168.0.10` — and the robots follow it. On each: `sudo apt install chrony` (on Ubuntu and Debian it replaces systemd-timesyncd).

**Laptop**, add to `/etc/chrony/chrony.conf`:

```text
allow 192.168.0.0/24     # let this network ask for the time
local stratum 10         # keep serving time when there is no Internet
```

`allow` also turns chronyd into a server (without it, it is only a client). `local` is meant for isolated networks, where the computers must agree with each other rather than with real time. Keep the `pool` lines: with Internet the laptop follows real time and the robots with it. UDP port 123 must be open in the firewall.

**Each robot**, replace the `pool` / `server` lines:

```text
server 192.168.0.10 iburst     # iburst: first correction within seconds
makestep 1 3                   # jump if off by more than 1 s, only in the first 3 updates; after that adjust slowly
```

Then `sudo systemctl restart chrony` on both. Do it, and start the robot's Apps after it: a clock that jumps while a robot runs confuses everything that compares stamps. A Raspberry Pi without a real-time clock battery starts with a wrong time on every boot, so start the Apps after `chronyc waitsync`.

**Check** on the robot:

```bash
chronyc sources      # the laptop has ^* in front when it is the selected source
chronyc tracking     # "System time" = what is left to correct
```

The Apps screen should show a few ms or less within a minute.

References: chrony [chrony.conf](https://chrony-project.org/doc/4.6/chrony.conf.html) (`allow`, `local`, `makestep`, `server … iburst`) and [FAQ](https://chrony-project.org/faq.html).
