[English](clock-sync.md) · 한국어

# 여러 PC의 시계

PC마다 시계가 따로 있다. 로봇의 시계가 어긋나면 그 로봇이 보낸 메시지의 시각이 옛날이나 미래로 보이고, PC를 건너는 TF 조회가 실패하고, 두 로봇의 녹화가 맞지 않는다. ROS 2처럼 SRF도 시계를 맞추지는 않는다. 그 일은 chrony(NTP)가 한다. SRF는 얼마나 어긋났는지 재서 알려 준다.

## SRF가 보여 주는 것

- 모든 뷰어(웹 · Qt · 터미널)의 Apps 화면이 App마다의 시계를 뷰어의 시계와 견줘 보여 준다. `시계 +1.23 s (±4 ms)`는 그 App의 시계가 1.23초 빠르다는 뜻이다. 한도를 넘으면 빨갛게 바뀐다: "시계가 어긋났다 — chrony 로 맞춘다".
- 모든 App은 2초마다 `diagnostics`에 `network/clock`을 낸다. 닿을 수 있는 App이 모두 들어 있고, 하나라도 어긋나면 WARN이다.
- 코드에서: `context.peer_network()->clocks()`. 같은 목록이 그 App의 `srf/apps` 메시지에도 있다.
- 한도는 `PeerNetworkOptions::clock_warn_sec`(기본 0.05초)다. 차이에서 불확실도를 뺀 값과 견주므로, 느린 연결 때문에 헛 경고가 나지 않는다.

시뮬레이션 시간을 쓰는 App은 `시뮬 시간`으로 나오고 차이를 재지 않는다.

### 어떻게 재나

2초마다 연결 하나에서 NTP처럼([RFC 5905](https://www.rfc-editor.org/rfc/rfc5905) §8) 시각 네 개를 주고받는다: 보냄 t0, 받음 t1, 답함 t2, 돌아옴 t3.

```text
offset = ((t1 − t0) + (t2 − t3)) / 2        round trip = (t3 − t0) − (t2 − t1)
```

한쪽 방향이 더 느려도, 참 차이는 "잰 차이 ± 왕복 시간 / 2" 안에 있다. 재는 신호는 데이터와 같은 TCP 줄에서 기다리므로 바쁜 연결에서는 한쪽만 늦을 수 있다. 그래서 측정마다 참 차이가 있을 범위(t2 − t3부터 t1 − t0까지)를 얻고, 그 범위들이 겹치는 곳만 남긴다. 범위는 1초 지날 때마다 양끝이 0.1 ms씩 넓어지므로, 연결이 바빠지기 전에 잰 것이 한 시간 뒤에도 쓸모가 있다. 자기 시계가 뛴 것은 단조 시계와 견주어 알고 고친다. 새 범위가 남긴 범위와 닿지 않으면 상대 시계가 뛴 것이니 옛것을 버린다. 바쁜 방향의 늦음보다 작게 뛴 것은 연결이 한가해져야 안다. 다른 App들 뒤에 있는 App은 연결마다의 차이(와 불확실도)를 더한다.

PC 한 대에서 시계를 밀어 놓고 연결을 흉내 내어 잰 값(범위를 겹치기 전, 가장 좋은 측정 하나로):

| 연결 | 오차 (중간값) | 보여 주는 불확실도 |
|---|---|---|
| loopback | 0.003 ms | ±0.03 ms |
| 한쪽 3–8 ms, 한가함 | 0.5 ms | ±5.6 ms |
| 20 MB/s, 3.7 MB point cloud를 3 Hz로 | 2.2 ms | ±8.7 ms |
| 같은 것을 10 Hz로 (연결이 나를 수 있는 것보다 많음) | 98–102 ms | ±108–110 ms |

## chrony로 시계 맞추기 (인터넷 없이도 됨)

PC 하나가 기준이고(여기서는 노트북, `192.168.0.10`) 로봇들이 따라간다. 모두에서 `sudo apt install chrony`를 한다(Ubuntu와 Debian에서는 systemd-timesyncd를 대신한다).

**노트북**, `/etc/chrony/chrony.conf`에 더한다:

```text
allow 192.168.0.0/24     # let this network ask for the time
local stratum 10         # keep serving time when there is no Internet
```

`allow`는 chronyd를 server로도 만든다(없으면 client일 뿐이다). `local`은 바깥과 끊긴 네트워크용이다. 실제 시각보다 컴퓨터끼리 서로 맞는 것이 중요할 때 쓴다. `pool` 줄은 그대로 둔다: 인터넷이 있으면 노트북이 실제 시각을 따라가고 로봇도 함께 따라간다. 방화벽에서 UDP 123번 포트가 열려 있어야 한다.

**로봇마다**, `pool` / `server` 줄을 바꾼다:

```text
server 192.168.0.10 iburst     # iburst: first correction within seconds
makestep 1 3                   # jump if off by more than 1 s, only in the first 3 updates; after that adjust slowly
```

그다음 양쪽에서 `sudo systemctl restart chrony`. 로봇의 App은 이 일을 마친 뒤에 시작한다: 로봇이 도는 중에 시계가 튀면 시각을 견주는 것이 모두 헷갈린다. 시계용 배터리가 없는 Raspberry Pi는 켤 때마다 틀린 시각으로 시작하므로, `chronyc waitsync` 뒤에 App을 시작한다.

로봇에서 **확인**:

```bash
chronyc sources      # the laptop has ^* in front when it is the selected source
chronyc tracking     # "System time" = what is left to correct
```

Apps 화면이 1분 안에 몇 ms 이하를 보여 주면 된다.

참고: chrony [chrony.conf](https://chrony-project.org/doc/4.6/chrony.conf.html) (`allow`, `local`, `makestep`, `server … iburst`)와 [FAQ](https://chrony-project.org/faq.html).
