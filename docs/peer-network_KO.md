[English](peer-network.md) · 한국어

# 앱 사이 통신 (PeerNetwork) — 로봇과 프로세스가 서로 이야기하는 법

> 한 줄로: **주소 하나만 적으면** 프로세스, 장치, 로봇이 TCP로 토픽, 서비스, 액션, 파라미터를 주고받는다.
> DDS도, 설정 파일도, 따로 깔 미들웨어도 없다. 받은 토픽은 다른 peer에게 넘겨주므로 **로봇 무리 전체로 퍼지고**,
> 연결이 고리를 이루어도 **메시지는 저마다 딱 한 번** 도착한다.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot1";
network.host = "0.0.0.0";              // listen on 9000
network.port = 9000;
network.add_server("192.168.0.12", 9000);   // and connect to this robot
// Security is off by default: anyone on the network may attach and send commands. With keys, only listed Apps attach (section 5)
srf_engine::App app(create_nodes, network);    // done. topics, services and actions now cross the network
```

이 문서는 코드를 그대로 따라간다([`net_peer.cpp`](../src/net/net_peer.cpp), [`send_queue.hpp`](../src/net/send/send_queue.hpp), [`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp),
[`rpc.cpp`](../src/net/rpc.cpp), [`topic_codec.hpp`](../include/srf_engine/net/topic_codec.hpp)).
모든 숫자(큐 크기, 제한 시간 …)는 코드에 있는 상수다.

**차례**

1. [전체 그림](#1-전체-그림)
2. [빠른 시작](#2-빠른-시작)
3. [연결의 수명](#3-연결의-수명)
4. [찾기](#4-찾기)
5. [보안](#5-보안)
6. [전송 형식 (바이트 단위)](#6-전송-형식-바이트-단위)
7. [무엇을 보내나 — 구독한 토픽만](#7-무엇을-보내나--구독한-토픽만)
8. [보내는 차례 — peer마다 큐 둘](#8-보내는-차례--peer마다-큐-둘)
9. [무리 전체로 퍼지기 — 넘겨주기와 고리 막기](#9-무리-전체로-퍼지기--넘겨주기와-고리-막기)
10. [서비스 · 액션 · 파라미터 (RPC)](#10-서비스--액션--파라미터-rpc)
11. [메시지 종류마다의 처리 한눈에](#11-메시지-종류마다의-처리-한눈에)
12. [검사 — 무엇을 확인하고 버리나](#12-검사--무엇을-확인하고-버리나)
13. [스레드와 끄는 차례](#13-스레드와-끄는-차례)
14. [조절하기 (PeerNetworkOptions)](#14-조절하기-peernetworkoptions)
15. [진단과 문제 풀기](#15-진단과-문제-풀기)
16. [ROS 2 (DDS)와 견주기](#16-ros-2-dds와-견주기)
17. [한계](#17-한계)

---

## 1. 전체 그림

`Context`마다 `PeerNetwork` 하나다. 같은 프로세스의 노드들은 네트워크를 전혀 거치지 않고(포인터로, 복사 없이) 메시지를 주고받는다.
**다른 프로세스가 구독한 토픽만** TCP로 나간다.

```mermaid
flowchart LR
  subgraph R1["로봇 1 (Raspberry Pi) — srf_app"]
    direction TB
    N1["노드들<br/>lidar · nav2 · coordinator"] <-->|"같은 프로세스: 복사 없음"| T1["TopicRegistry<br/>ServiceRegistry"]
    T1 <--> P1["PeerNetwork<br/>:9000에서 듣기"]
  end
  subgraph PC["PC — 웹 뷰어 · srf CLI · AI"]
    direction TB
    P2["PeerNetwork"] <--> T2["TopicRegistry"] <--> N2["viz 웹 게이트웨이<br/>srf topic echo"]
  end
  subgraph R2["로봇 2"]
    direction TB
    P3["PeerNetwork<br/>:9000에서 듣기"] <--> T3["TopicRegistry"] <--> N3["노드들"]
  end
  P2 <== "TCP (프레임)" ==> P1
  P3 <== "TCP (프레임)" ==> P1
  P1 -. "UDP 9099 알림 (1초마다)" .-> PC
  P3 -. "UDP 9099 알림" .-> PC
```

- **연결은 TCP다**: 차례가 지켜지고 잃지 않는다. 토픽, 서비스, 액션, 파라미터, 제어 메시지가 모두 프레임으로 연결 하나에 섞여 흐른다.
- **누가 서버인지는 상관없다**: 들으려면 `host`를, 붙으려면 `servers`를 정한다. 붙고 나면 양쪽은 **똑같은 peer**다
  (둘 다 내고, 구독하고, 서비스를 준다).
- **둘 다 비우면** 네트워크 없이 프로세스 안에서만 돈다(`local-only`).

## 2. 빠른 시작

### 로봇 (듣는 쪽)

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

### PC (붙는 쪽)

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "pc";
network.security = true;    // on both sides, or they do not attach
network.secret_key = srf_engine::net::read_secret_key_file("secrets/pc.key");
network.add_server("192.168.0.12", 9000, "mC4v…8Xs=");  // that robot's public key; reconnects every 1 s when dropped
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive the remote cmd_vel under a different local name
srf_engine::App app(create_nodes, network);
```

### 명령줄에서 보기

```bash
srf app list                                 # SRF apps on the same network (UDP beacon) and behind them
srf topic list --server auto                  # auto-connect to the only App and list topics
srf topic echo scan --server 192.168.0.12:9000
srf service call prompt/submit "put the can in" --server 192.168.0.12:9000 --timeout 60
srf topic hz odom --server auto --secret-key-file secrets/pc.key --server-public-key mC4v…8Xs=  # an App that lists its clients
```

명령 전부는 [srf 명령 문서](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md)에 있다.

## 3. 연결의 수명

```mermaid
stateDiagram-v2
  [*] --> Connected: connect() 성공 / accept()
  Connected --> HelloExchange: 양쪽이 바로 __hello를 보낸다
  HelloExchange --> Rejected: 버전이 다름 · 한쪽만 보안 · 한쪽만 암호화 · hello 전에 데이터
  HelloExchange --> Auth: 열쇠를 쓴다
  HelloExchange --> ready: 열쇠 없음
  Auth --> ready: 양쪽이 자기 열쇠를 증명했다
  Auth --> Rejected: 목록에 없는 이름 · 다른 열쇠
  ready --> ready: 토픽 · RPC · 액션 이벤트 · 구독/서비스 목록 갱신
  ready --> Disconnected: 소켓 오류 · 상대가 닫음 · 보내기 실패
  Rejected --> Disconnected
  Disconnected --> Cleanup: 읽기/쓰기 스레드를 거둔다 (reaper)
  Cleanup --> [*]
  Disconnected --> Connected: servers에 있는 상대면 1초 뒤 다시 붙는다
```

### 악수 (차례)

```mermaid
sequenceDiagram
  participant A as Peer A (붙는 쪽)
  participant B as Peer B (듣는 쪽)
  A->>B: TCP 연결
  par 양쪽이 동시에
    A->>B: __hello  version=20, auth=1, name=pc, id=…, encrypt=1, key=(공개)
    B->>A: __hello  version=20, auth=1, name=robot, id=…, encrypt=1, key=(공개)
  end
  Note over A,B: 버전이 다르면 → 바로 끊는다<br/>"상대 v19, 이쪽 v20 — 같은 srf 버전으로 빌드하라"
  A->>B: __auth 1  (Noise IK, B의 열쇠를 가진 쪽만 읽을 수 있다)
  Note over B: 이 이름이 이 열쇠로 목록에 있나? 없으면 답 없이 끊는다
  B->>A: __auth 2  (B의 열쇠를 증명한다)
  A->>B: __auth 3  (A가 녹화가 아니라 지금 여기 있음을 증명한다) — 여기부터 암호화
  Note over A,B: 열쇠를 쓰지 않으면 __auth 메시지 셋은 없다
  A->>B: __discover (내 토픽: 이름 TAB 타입)
  A->>B: __subscribe (내가 구독하는 토픽)
  A->>B: __services (내가 주는 서비스)
  B->>A: (같은 셋)
  B-->>A: latched 토픽 다시 보내기 (A가 구독한 토픽 가운데 B가 기억하는 마지막 값)
  Note over A,B: 이제부터 구독한 토픽만 흐른다
```

- **ready가 되기 전에는** `__hello`와 `__auth`만 받고, 프레임은 많아야 4 KiB이며, 악수는 5초 안에 끝나야 한다(기다리는 들어온 연결은 많아야 16개, 주소마다 4개). 다른 프레임이 오면 "인증 전에 데이터를 보냈다"며 연결을 끊는다.
- **ready가 되는 순간** 목록 셋(토픽, 구독, 서비스)을 보내고, 그 뒤로는 **바뀔 때마다** 다시 보낸다
  (새로 구독하면 `__subscribe`, 서비스가 생기거나 없어지면 `__services`).
- **도는 중에 서버 바꾸기**: `PeerNetwork`의 `add_server`, `remove_server`, `move_server`, 또는 다른 App에서 [`app` 노드](nodes/app_KO.md)의 서비스로. 다시 시작할 때까지만이고 app.yaml은 그대로다.
- **다시 붙기**: `servers`에 적힌 상대는 끊기면 1초마다 다시 붙는다. 악수부터 새로 하므로 latched 토픽(지도, 로봇 모델)도
  다시 온다. 듣는 쪽은 새 연결을 받기만 한다.
- **끊김 처리**: 읽기 스레드가 실패를 보면 소켓을 `shutdown`하고(쓰기 스레드를 깨운다) 그 peer를 "물러난" 목록으로 옮긴다.
  reaper 스레드가 두 스레드를 거두고, 목록에서 빼고, 그제야 fd를 닫는다(아직 쓰는 스레드가 다시 쓰인 fd 번호에 쓰는 일이 없게).

## 4. 찾기

듣는 앱(`host`를 정한 것)은 **1초마다 UDP 9099**로 자기를 알린다 — 한 번은 broadcast(255.255.255.255)로, 한 번은 같은 컴퓨터를 위해 loopback으로. 이 컴퓨터에만 연 앱(`host: 127.0.0.1`)은 loopback으로만 보낸다.

```
srf-beacon
version=7
name=robot
port=9000
auth=1
```

```mermaid
flowchart LR
  R["로봇: announce_loop<br/>1초마다"] -- "UDP broadcast :9099" --> L["srf app list / --server auto<br/>2초 동안 듣는다"]
  R -- "UDP 127.0.0.1:9099" --> L
  L --> D["App id로 겹친 것을 합친다<br/>(loopback보다 진짜 주소를 남긴다)"]
  D --> C["TCP로 붙는다"]
```

- `srf app list`는 알림을 2초 모으고, 붙을 수 있는 App에 붙어서 그 뒤의 App까지 더한다. 붙지 못하는 App(열쇠, 프로토콜 버전)도 까닭과 함께 한 줄 나온다.
- `--server auto`는 찾은 앱이 **딱 하나일 때** 거기에 붙는다.
- 끄려면 `announce = false`, 포트를 바꾸려면 `discovery_port`.
- **붙은 뒤의 토픽 찾기**: peer마다의 `__discover`(토픽 이름 → 타입)를 갖고 있다. `srf topic list`와 `srf bag record -a`는
  `request_remote_topics()`로 `__discover_request`를 보내 최신 목록을 다시 받는다. 토픽은 그 App이 처음 낼 때 알려지고(새것을 20 ms 모아 한 번에), 만들기만 하고 내지 않은 것도 2초 안에 알려진다. 중앙 서버는 처음 듣는 이름을 넘겨준다.

## 5. 보안

보안은 스위치 하나, app.yaml의 `network.security`(`PeerNetworkOptions::security`)이고 **기본은 끔이다: 같은 네트워크의 누구나 붙어 명령할 수 있다**. 이 PC 밖에서도 듣는 App은 시작할 때 경고 한 줄로 그렇게 알린다.

| `security` | 누가 붙을 수 있나 | 연결 |
|---|---|---|
| `true` | `clients`에 있는 App만. **목록이 비면 아무도 못 들어온다**. App은 시작하고 로그에 그렇게 알린다 | 양쪽이 열쇠를 증명하고, 암호화한다 |
| `false`, 또는 안 적음 | 포트에 닿는 누구나, 그리고 누구나 명령을 보낼 수 있다. 로그에 "보안 꺼짐"이 나오고, 이 PC 밖에서도 들으면 경고로 나온다 | 확인하지 않고, 암호화하지 않는다 |

- 끄면 파일에 있는 열쇠와 목록을 쓰지 않지만 그대로 두어도 된다. 그래서 다시 켤 수 있다. `secret_key_file`, `clients`, `apps`, `encrypt`(`clients: []`처럼 비어도)나 서버의 `public_key` 가운데 하나라도 적고 `security` 줄이 없으면 App이 시작하지 않고 까닭을 말한다(도는 App에서 `add_server`에 열쇠를 줘도 같은 오류를 던진다). `true`나 `false`를 적는다. 잠근 줄 알고 열어 두는 일이 없게 하려는 것이다.
- **양쪽이 같아야 한다.** 켠 App과 끈 App은 서로 붙지 않고, 어느 쪽이 꺼져 있는지 양쪽 로그가 말한다. 말없이 낮추는 일은 없다. 중앙 서버도 예외가 아니다: 보안을 켠 App들 사이의 router에도 열쇠와 `clients` 목록이 있어야 한다.
- 켜면 서버마다 `public_key`가 있어야 한다. 없으면 시작할 때 그 서버를 짚어 주는 오류가 난다.
- 127.0.0.1이라고 봐주지 않는다: 이 PC의 뷰어나 router가 바깥에서 온 것을 넘겨줄 수 있기 때문이다.
- **보안은 일부러 App 단위다.** `clients`에 있는 App은 무엇이든 할 수 있다. 토픽, 서비스, 액션마다의 권한은 없다.
- 붙기만 하는 프로그램(`srf` 명령, `--peer-port` 없는 뷰어)은 받은 것을 따른다: 열쇠를 받으면(`--secret-key-file`, `--server-public-key`, `--app-public-key`, 또는 `--config`에 이 칸이 하나라도 있으면) 켜고, 없으면 끈다. 문을 여는 프로그램(`srf app run router`, `--peer-port`를 쓴 뷰어)은 위의 규칙을 따르고, `--security on|off`가 파일을 이긴다.

- 보안이 꺼져 있으면 원격 셸이 없고, [`app` 노드](nodes/app_KO.md)의 서비스는 `app/add_server` 하나만 있다: 이 App에 닿는 누구나 자기 뷰어 같은 다른 App에도 붙으라고 부탁할 수 있다. 서버를 빼고 옮기는 것, 예비, 중계는 보안을 켜야 한다.

켜려면 로봇마다 이렇게 한다:

1. 로봇에서 `srf key new secrets/robot.key`. 비밀 열쇠는 거기 두고, 나온 공개 열쇠만 옮긴다.
2. PC에서 `srf key new secrets/pc.key`. 그 공개 열쇠를 로봇 app.yaml의 `clients`에 적는다.
3. 로봇의 공개 열쇠를 PC app.yaml의 `servers`에 `public_key`로 적는다.
4. 양쪽에 `security: true`와 `secret_key_file`을 적고 둘 다 다시 켠다. 한쪽만 켜면 서로 붙지 않는다.

보안을 켜면 SSH처럼 App마다 **열쇠 한 쌍**이 있고, 듣는 App이 누가 붙을 수 있는지 목록으로 정한다.

### 열쇠: App마다 한 쌍

```bash
srf key new secrets/robot.key    # on the machine it is for; prints the public key
srf key show secrets/robot.key   # prints the public key again
```

- **비밀 열쇠**는 그 파일 하나에만 있다(한 줄, `secret_key:…`, 권한 600. 남이 읽을 수 있으면 App이 시작하지 않는다). 보내는 일도, 다른 컴퓨터로 복사하는 일도 없고, 로그 · 오류 · `srf/apps` · 파라미터 · 명령줄 어디에도 나오지 않는다. `secrets/`는 git에 넣지 않는다.
- **공개 열쇠**(44 글자, `mC4v…8Xs=`)는 비밀이 아니다. 상대쪽 yaml에 적는다. 여기에 비밀 열쇠를 잘못 적으면 값을 찍지 않고 거절한다.
- 한 컴퓨터, 한 사용자의 App들은 열쇠 파일 하나를 함께 써도 된다.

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
    robot: {host: 192.168.0.12, port: 9100, public_key: "mC4v…8Xs=", connect: true}         # the robot's
  apps:                                                                 # Apps reached through others
    pak: "mC4v…8Xs="
```

- **이름이 맞는 첫 줄이 정한다.** `name`은 글 하나 또는 목록이다: `["viz", "/srf_.*/"]`. 빗금 사이의 이름은 이름 전체에 대한 [정규식](#app--노드-고르기)이다. 열쇠가 그 줄의 열쇠가 아니면 App은 거절되고 아래 줄은 보지 않는다. 정확한 이름을 넓은 식보다 위에 적는다. 위의 줄에 가려진 정확한 이름은 시작할 때 오류가 난다.
- `{name: "/.*/", public_key: …}` 하나만 적으면: 이름이 무엇이든 이 열쇠를 가진 모든 App이라는 뜻이다. 컴퓨터 하나에 열쇠 하나, yaml 한 줄이다.
- **App을 내보내려면** 그 줄을 지우고 듣는 App을 다시 시작한다. 다른 App은 영향받지 않고, 여기저기 복사할 것도 없다.
- 모르는 이름과 틀린 열쇠는 밖에서 보면 똑같다. 까닭은 듣는 App의 로그에, 상대가 쓴 공개 열쇠와 함께 있다. 더하기 전에 그 컴퓨터에서 `srf key show`와 견줘 본다. 로그에서 그냥 베끼지 않는다.
- 적어 둔 `public_key`와 열쇠가 다른 서버는 거절한다. 로그에는 어느 서버인지와 그 서버가 보인 공개 열쇠만 남긴다. yaml에 적힌 값은 찍지 않는다: 잘못 넣은 비밀 열쇠일 수도 있다.
- 명령줄에서는 `--secret-key-file FILE`과 `--server-public-key mC4v…8Xs=`.

**프로토콜 19 전의 파일**은 그대로는 열리지 않는다. 열쇠 자체는 그대로이므로 새로 만들지 않아도 된다. 컴퓨터마다:

1. App을 끈다.
2. 새 버전을 깐다. 모든 컴퓨터에 깐다: 버전이 다르면 서로 붙지 않고, 옛 `srf`는 바꾼 파일을 읽지 못한다.
3. 비밀 열쇠 앞의 낱말을 바꾼다. 이 명령은 열쇠를 보여 주지 않고 파일의 권한도 그대로 둔다: `sed -i 's/^srf-secret-key:/secret_key:/' secrets/robot.key`
4. `app.yaml`에서 `key_file`을 `secret_key_file`로 바꾸고, 공개 열쇠마다 앞의 `srf-key:`를 지운다.
5. `srf key show secrets/robot.key`가 공개 열쇠를 보여 준다. 다른 컴퓨터의 yaml에 적힌 것과 같아야 한다. 그다음 App을 켠다.

열쇠를 만들 때부터 붙을 때까지:

```mermaid
sequenceDiagram
  participant V as 노트북
  participant R as 로봇
  Note over V,R: 처음 한 번: 양쪽에서 srf key new 로 열쇠를 만든다<br/>비밀 열쇠는 각자의 secret_key_file 에 있고 밖으로 나가지 않는다
  V-->>R: 노트북의 공개 열쇠를 로봇의 목록 (clients) 에 적는다
  R-->>V: 로봇의 공개 열쇠를 노트북의 설정 (servers) 에 적는다
  Note over V,R: 붙을 때마다
  V->>R: 이름과, 내 열쇠라는 증명
  alt 이름과 열쇠가 목록과 맞다
    R->>V: 나도 그 로봇이라는 증명
    Note over V,R: 붙었다. 이제부터 암호화
  else 목록에 없거나 열쇠가 다르다
    R-xV: 끊는다
    Note over R: 로그에 까닭을 자세히 적는다
    Note over V: 로그: 받지 않고 끊었다<br/>clients 에 있는지 보라
  end
```

### 무엇을 막아 주나

| 위협 | SRF의 대응 |
|---|---|
| 아무나 붙어서 명령(`cmd_vel`)을 보낸다 | `clients`: 목록의 App만 붙고, 몇 개의 App을 거쳐 왔든 그 App들이 보낸 것만 처리한다 ([아래](#끝에서-끝까지-clients가-있는-app이-받아-주는-것)) |
| 목록에 있는 App(휴대폰)이 다른 App(`pc`)인 척한다 | 이름은 그 줄의 열쇠에 딸려 있다. App이 쓰는 id는 증명한 이름에 묶이므로, 다른 App의 id로 말할 수도 없다. id의 절반은 App의 공개키에서 나오고, 열쇠와 맞지 않는 id로 붙는 App은 거절한다 |
| 목록에 있는 App이 있지도 않은 App을 `robot`이라고 알린다 | `robot`을 부르면 열쇠가 확인된 쪽으로 간다 |
| 목록에 있는 App이 묻기만 하고 답을 읽지 않는다 | 제어 프레임 4096개(또는 그것들의 합 16 MiB)가 기다리면 연결을 끊는다 |
| 로봇의 주소에 가짜 서버가 있다 | 로봇의 열쇠를 증명하지 못한다: 아무것도, 이 App의 이름조차 보내지 않는다 |
| 네트워크를 엿본다 | 확인된 연결은 암호화된다(`encrypt`, 기본 켜짐). 그래도 보이는 것: 주소, 크기와 시각, UDP 알림, `__hello` 안의 이름 · id · 공개 열쇠 |
| 도중에 바이트를 바꾸거나, 버리거나, 되풀이하거나, 차례를 바꾼다 | 연결이 깨지고 다시 만들어진다 (`encrypt`일 때. `encrypt: false`는 아래 참고) |
| 도중에 암호화를 꺼 버린다 | 두 hello도 증명하는 것에 들어 있다. `encrypt` 설정이 다르면 거절하고, 절대 낮추지 않는다 |
| 오늘 녹화해 두고 나중에 열쇠 파일을 훔친다 | 연결마다 쓰는 열쇠를 새로 만들고 버리므로 녹화는 열리지 않는다 |
| 중앙 서버가 메시지를 바꾸거나, 지어내거나, 되풀이하거나, 딴 데로 보낸다 | 받는 App마다, 보낸 쪽 · 토픽이나 서비스 · 번호 · 내용을 묶은 도장을 찍는다 |
| 녹화한 연결이나 세션을 다시 튼다 | 여는 쪽은 상대가 새로 만든 열쇠에 답해야 하고, 그 전에는 아무것도 쳐주지 않는다 |
| 가짜 요청으로 로그나 메모리를 채운다 | 목록에 없는 App의 요청에는 아무것도 남겨 두지 않는다. 반쯤 열린 세션은 줄마다 많아야 64개이고 5초 뒤 버린다. 같은 불평은 10초에 한 번만 로그에 남긴다 |
| 큰 길이를 적어 메모리를 터뜨린다 | 프레임 길이 ≤ 32 MiB (`kMaxFrame`). 조각을 모은 메시지와 압축을 푼 메시지는 ≤ `max_message_size`. 메모리는 헤더에 적힌 길이가 아니라 실제로 온 바이트만큼 는다 |
| 느린 상대가 내는 쪽을 끝없이 막는다 | 보내기 큐의 한도(4096 프레임 · 64 MiB) + 버릴 수 없는 프레임은 많아야 2초 기다린다 ([8절](#8-보내는-차례--peer마다-큐-둘)) |

**막아 주지 못하는 것.** 보안을 켠 App은 시작할 때 처음 둘을 로그로 알린다.

- **중앙 서버는 넘겨주는 것을 모두 읽는다.** 암호화는 바로 이어진 둘 사이의 것이다: router는 풀었다가 다시 암호화한다. 믿는 컴퓨터에서 돌린다.
- **중앙 서버는 카메라 이미지와 point cloud의 내용을 바꿀 수 있다** (`Image`, `PointCloud2`). 이 둘의 도장은 보낸 쪽, 토픽, 번호, 시각을 지키지만 화소와 점은 아니다. 그것까지 해시하면 너무 비싸기 때문이다. 바로 이어진 둘 사이에서는 암호화가 지킨다. 지도와 scan을 포함한 다른 모든 토픽은 통째로 지킨다.
- **버리기와 늦추기는 막을 수 없다.** 붙잡아 둔 속도 명령은 자기 `lifespan`으로 죽는다([QoS](README_KO.md)). 번호가 하나 비면 1초 동안만 받아 준다.
- **열쇠 파일을 가진 쪽이 곧 그 App이다.** 열쇠나 줄을 함께 쓰는 App들은 id까지 서로인 척할 수 있다. 토픽마다의 권한은 일부러 없다: 보안은 App 단위이고, 목록의 App은 무엇이든 할 수 있다.
- App 이름 · id · 연결(`srf/apps`), 토픽과 서비스 이름, 시계 차이는 확인된 것이 아니다.
- **`encrypt: false`면** 악수가 열쇠를 증명하기는 하지만 그 뒤의 바이트는 열려 있다. 그러면 네트워크 길 위의 누군가가 중앙 서버만큼 할 수 있다: 모두 읽고, 이미지와 point cloud의 내용을 바꾸고, 버리고 늦추고, 거짓 App 이름 · 연결 · 토픽 · 서비스를 알린다. 명령, 호출, 구독을 지어내는 것은 여전히 안 된다: 거기에는 도장이 있다.
- `security: false`면 App은 누가 보낸 것이든 처리한다.

### 끝에서 끝까지: `clients`가 있는 App이 받아 주는 것

보안을 켠 App은 그 목록의 App에서 온 것으로 확인된 것만 처리한다: 토픽, 구독, 서비스, 액션, 파라미터 모두, 바로 이어져서 오든 다른 App 여럿을 거쳐 오든 같다. 중앙 서버에는 누가 자기에게 붙을 수 있는지를 정하는 자기 열쇠와 목록이 있지만, 넘겨주는 것을 지어낼 수는 없다.

| 로봇 (`clients` 있음) | |
|---|---|
| 목록에 있는 App에서 명령이나 호출을 받는다 | 처리한다 |
| … 다른 App에서 받는다 | 버린다. 호출이면 어떤 설정이 빠졌는지 알려 주는 오류를 돌려준다 |
| 토픽을 낸다 | 목록에 있는 구독자에게만 보낸다 |
| 서버에 붙는다 | 그 서버는 로봇의 호출에 답할 수 있고, 로봇이 *그 App의 것으로* 구독한 토픽을 보낼 수 있다(`subscribe(topic, callback, qos, net::app_named("center"))`). 로봇을 몰 수는 없다: 그러려면 로봇의 `clients`에 있어야 한다. 보고 명령하려고 붙는 App(뷰어, detector)은 `trust_known_apps`를 켜고, 공개 열쇠를 아는 모든 App과 토픽을 주고받는다 |

가운데에 중앙 서버(router)가 있으면 목록이 셋이다: router의 `clients`는 누가 router에 붙을 수 있는지, 로봇마다의 `clients`는 누가 로봇에게 명령할 수 있는지, 뷰어의 `apps`는 로봇들의 공개 열쇠를 말한다.

> **`#`으로 시작하는 키에는 따옴표를 붙인다.** YAML에서 `apps` 아래에 따옴표 없이 `#e2a643: …`를 적으면 주석이 되어 줄이 사라진다. `apps`가 비어 버리면 읽기가 설명과 함께 실패하지만, 여러 줄 가운데 하나가 빠진 것은 알아채지 못한다.

- 이름을 쓴다. id는 그 App이 시작할 때마다 바뀐다.
- 한 App에 여러 항목이 맞으면: 붙을 때 쓴 공개 열쇠(`servers`)가 먼저, 그다음 id가 있는 `apps`, 그다음 이름만 있는 `apps`. 같은 것끼리는 먼저 적은 것이다.

**어떻게 하나.** 연결과 세션은 같은 악수 `Noise_IK_25519_ChaChaPoly_SHA256`을 쓴다([Noise Protocol Framework](https://noiseprotocol.org/noise.html), WireGuard가 바탕으로 삼은 방식). [libsodium](https://doc.libsodium.org/)의 함수로 만들었고 공개된 시험 값으로 확인했다. App은 공개 열쇠를 아는 App마다 세션을 열고(중앙 서버가 넘겨준다), 세션은 방향마다 열쇠 하나를 준다. 그 뒤로 모든 메시지에는 받는 App마다 세션 번호, 차례 번호, 그리고 종류 · 토픽이나 서비스 이름 · 차례 번호 · 내용의 해시를 묶은 HMAC-SHA256의 앞 16바이트가 실린다(DDS Security의 받는 쪽마다의 MAC과 같다). 구독은 세션 안으로 오가므로 목록에 없는 App은 토픽을 받지 못한다.

```mermaid
sequenceDiagram
  participant V as viz
  participant H as 중앙 서버
  participant R as 로봇 (목록에 viz)
  V->>H: 열기 (로봇의 열쇠 앞으로)
  H->>R: (넘겨줌)
  R->>V: 받아들임 (viz의 열쇠 앞으로)
  V->>R: 내 구독 + 도장
  R->>V: scan + viz용 도장
  V->>R: cmd_vel + 로봇용 도장
```

- 다시 시작한 App은 id가 새로 생기고, 다른 App들이 그것을 보고 1–2초 안에 스스로 새 세션을 연다. 옛 세션의 메시지는 쓸모없다.
- 양쪽은 2초마다 구독을 되풀이해서 알린다. 10초 동안 조용한 세션은 버린다.
- 도장의 비용: 이만한 크기에서 해시는 PC에서 MB마다 5 ms쯤이다. 암호화는 실제로 보내는(압축한 뒤의) MB마다 1 ms쯤이고, 양쪽에서 한 번씩, 넘겨주는 App에서는 두 번이다. PC 한 대에서 App 둘, 초당 30개로 잰 코어 하나의 몫: 압축되지 않는 60 kB는 0.7 % → 1.1 %(보내는 쪽), 0.2 % → 0.4 %(받는 쪽). 0.9 MB raw 이미지와 3.7 MB cloud는 20–80 %(보내는 쪽)인데 거의 다 인코딩과 압축이고, 암호화는 잡음에 묻혔다(잘 압축되는 무늬였다: 압축되지 않는 데이터는 위의 MB마다 1 ms가 든다). Raspberry Pi에서는 재지 않았다. 보안을 끈 App은 비용이 없다.
- 코드와 테스트: [`noise.hpp`](../src/net/noise.hpp), [`session.hpp`](../src/net/session.hpp), [`test_noise.cpp`](../tests/test_noise.cpp), [`test_encryption.cpp`](../tests/test_encryption.cpp) (엿듣고, 바꾸고, 다시 트는 선), [`test_session.cpp`](../tests/test_session.cpp) (메시지를 바꾸고, 떼고, 되풀이하고, 쌓아 두는 중앙 서버).

## 6. 전송 형식 (바이트 단위)

모든 정수는 **little-endian**이다. TCP 위로는 **프레임**만 흐른다.

### 6.1 프레임

```
┌──────────────┬──────────┬──────────────┬───────────────┬──────────┬─────────────────────┐
│ u32 length   │ u8 type  │ u16 topic_len│ topic (UTF-8) │ u8 kind  │ payload             │
│ (bytes after)│          │              │               │          │ (varies by type)    │
└──────────────┴──────────┴──────────────┴───────────────┴──────────┴─────────────────────┘
  length ≤ 32 MiB (kMaxFrame)         topic: topic name · service name · control name (__hello …)
```

| type | 이름 | 쓰는 곳 | payload |
|---:|---|---|---|
| 1 | `kFrameTopic` | 웹 게이트웨이 → 브라우저 | 메시지 |
| 2 | `kFramePublish` | 브라우저 → 웹 게이트웨이 (명령) | 메시지 |
| 3 | `kFramePeerTopic` | **peer 토픽** | 43바이트 헤더 + 메시지 ([6.2](#62-peer-토픽-헤더-43바이트)) |
| 4 | `kFramePeerControl` | peer 제어 | 글 (줄 단위) ([6.4](#64-제어-메시지)) |
| 5 | `kFrameRpcRequest` | 서비스 요청 | RPC 봉투 ([6.5](#65-rpc-봉투)) |
| 6 | `kFrameRpcResponse` | 서비스 응답 | RPC 봉투 |
| 7 | `kFrameActionEvent` | 액션 feedback/result | 액션 이벤트 ([6.6](#66-액션-이벤트)) |
| 8 | `kFramePeerFragment` | 큰 프레임의 조각 | 조각 헤더 + 원래 payload의 일부 ([6.7](#67-조각)) |
| 9 | `kFramePeerTopicPacked` | **peer 토픽, 압축한 본문** | QoS 헤더 + 옵션 + zstd 프레임 ([6.2b](#62b-압축한-peer-토픽-type-9)) |
| 10 | `kFrameSession` | `clients`가 있는 App과의 세션 | u64 보낸 쪽 · u64 받는 쪽 · u8 hops · u8 방식 (2: Noise IK) · u8 단계 (1 열기 · 2 받아들임 · 3 구독 · 4 거절) · 내용 |

**고른 App**에게 보내는 토픽이나 액션 이벤트(한 App에 내기, 또는 `clients`가 있는 App의 토픽)는 토픽 칸에 받는 App을 담는다: `topic` (+ [노드까지 고른 목록](#app--노드-고르기)이면 항목마다 `\1`과 그 항목) + `\0` + 받는 쪽마다 `u64 app id` 하나 + 받는 쪽마다 28바이트 도장 하나(`u32 session · u64 number · 16 bytes`. number 0 = 도장 없음). 중앙 서버는 적힌 App 쪽으로만, 항목은 그대로 넘긴다. 받는 App은 항목에 적힌 노드의 구독에만 준다.

브라우저(WebSocket)는 `length`만 뺀 같은 정의를 쓴다 — 번호는 한 곳에서만 정하므로([`net_protocol.hpp`](../include/srf_engine/net/net_protocol.hpp))
겹치는 일이 없다.

### 6.2 peer 토픽 헤더 (43바이트)

```
┌────────────┬───────────────┬────────────────────┬──────────────┬──────────────────────┐
│ u16 depth  │ u8 durability │ u64 origin         │ u32 seq      │ message (kind codec) │
│ 0=KEEP_ALL │ 1=latched     │ first publisher ID │ per origin   │                      │
└────────────┴───────────────┴────────────────────┴──────────────┴──────────────────────┘
```

- **depth · durability = 내는 쪽의 QoS 그대로**. 받는 쪽은 토픽 이름으로 QoS를 짐작하지 않고 이 값으로 다시 낸다.
  보내기 큐도 같은 토픽을 많아야 이 depth만큼 갖는다([8절](#8-보내는-차례--peer마다-큐-둘)).
- seq 뒤에 f64 셋이 온다: **sent**(낸 쪽이 낼 때의 시스템 시각), **lifespan**, **deadline**(초, 0 = 없음. [QoS](README_KO.md#lifespan과-deadline)). 받는 쪽은 낸 App과의 시계 차이로 `sent`를 나이로 바꾼다.
- 마지막 칸은 **u32 노드**: 그 App의 어느 노드가 냈는지다. 0 = 없음(`context().topics()`, 또는 받은 메시지를 스스로 다시 내는 App). 중앙 서버로서 넘겨주기만 하면 번호는 그대로다. App은 자기의 노드(이름, 클래스, id)에 1부터 번호를 매기고 번호를 다시 쓰지 않는다. `__nodes`([6.4](#64-제어-메시지))가 그 번호를 쓰는 첫 프레임보다 먼저 뜻을 알려 준다. App, 노드, 토픽을 합치면 ROS 2의 publisher GID가 하는 일을 한다.
- **origin · seq** = 처음 낸 프로세스의 무작위 64비트 id와, 그 프로세스 안의 차례 번호. 넘겨줄 때 절대 바뀌지 않는다([9절](#9-무리-전체로-퍼지기--넘겨주기와-고리-막기)).

### 6.2b 압축한 peer 토픽 (type 9)

무손실이고 기본으로 켜져 있다(`compression_level` 1). 본문이 `compression_min_size` 이상이고 결과가 더 작을 때 쓴다. QoS 헤더는 압축하지 않으므로 큐와 중앙 서버가 풀지 않고 읽는다.

```
┌────────────────────┬──────────────┬──────────────────────┬──────────────────────────────────┐
│ QoS header (43 B)  │ u8 n_options │ n × (u8 key,         │ zstd frame of the body           │
│ as in 6.2          │ 0 or 3       │      u32 value)      │ (holds raw size and a checksum)  │
└────────────────────┴──────────────┴──────────────────────┴──────────────────────────────────┘
  options (arrays only): key 1 = where the array starts in the body · 2 = record width (bytes) · 3 = word size (1, 2, 4)
```

point cloud와 raw 이미지는 되풀이되는 것을 zstd가 잘 찾도록 먼저 **다시 늘어놓는다**. 메시지 안의 배열은 레코드가 줄지어 있는 것이다(점: `point_step` 바이트, 화소: `step / width` 바이트). 레코드의 낱말마다 앞 레코드의 같은 낱말과의 차이로 바꾸고(정수로 하므로 NaN과 어떤 비트 무늬든 그대로 남는다), zigzag로 접은 다음, 첫 바이트끼리 모두, 둘째 바이트끼리 모두, 이런 식으로 모아 둔다. 배열 앞의 바이트와 마지막 온전한 레코드 뒤의 바이트는 그대로다. 낱말 크기: 점은 4, `16UC1` · `mono16`은 2, `32FC1` · `64FC1`은 4, `rgb8` 같은 것은 1, 레코드 폭이 그 배수가 아니면 1.

- `step`이 0인 이미지(`jpeg`: 화소가 아니라 파일의 바이트)는 다시 압축하지 않는다. 깊이 이미지는 이 프레임 안에서 그냥 `16UC1`로 간다. `16UC1;zlib` 인코딩은 브라우저와 bag에만 쓴다.
- **중앙 서버는 풀지 않는다**: 프레임을 온 그대로 넘기고, 자기가 갖는 것(구독한 토픽, latched 값)이나 압축을 끈 peer로 가는 것만 푼다.
- 압축은 한 번만 하고, 그 프레임이 가는 모든 peer가 함께 쓴다. 내는 스레드에서, 네트워크의 자물쇠 밖에서 돈다. (압축되지 않은 채 온 프레임은 중앙 서버가 넘길 때 압축한다.)
- 받는 쪽은 원래 크기가 `max_message_size`(256 MiB)를 넘거나, 옵션이 메시지와 맞지 않거나, zstd checksum이 틀린 프레임을 거절한다. 그 프레임만 경고와 함께 버리고 연결은 그대로 둔다. 보낸 쪽이 peer 뒤 멀리 있는 App일 수 있기 때문이다.
- hello에서 `pack=none`이라고 한 peer(`compression_level` 0)에게는 type 3을 보낸다.

진짜 D435 데이터를 640 × 360으로 이어 붙여(cloud 3.7 MB 10 Hz, 깊이와 raw 색 30 Hz, 모두 한꺼번에), 옛 빌드와 새 빌드를 다른 빌드로 바쁜 PC 한 대에서 나란히 쟀다(스레드 24개에 load 13–19, 두 번). 내기에서 콜백까지의 중간값:

| | 끔 | zlib 5 (v12까지) | 지금 |
|---|---|---|---|
| cloud · 깊이 · 색, 바로 | 2 · 0.5 · 0.5 ms | 177 · 25 · 37 ms (cloud는 6.8 Hz만) | 25–27 · 3 · 6 ms |
| 같은 것을 router를 거쳐 | 4 · 0.9 · 1 ms | 1564 · 1435 · 1450 ms (4 Hz) | 27–34 · 4–5 · 7–9 ms |
| 뷰어 셋 | 3 · 0.6 · 0.7 ms | 185 · 31 · 42 ms (cloud 7 Hz) | 26–40 · 3–5 · 6–10 ms |
| 내는 쪽 CPU, 뷰어 1 / 3 | 4 / 11 % | 249 / 258 % | 33–35 / 38–57 % |
| router CPU | 5 % | 101 % | 2–3 % |
| 200 Mbit/s 연결로 cloud만 | 789 ms, 6.7 Hz | 258 ms, 7.2 Hz | 96–118 ms, 10 Hz |
| 50 Mbit/s로 640 KB cloud 10 Hz | 219 ms | 91 ms | 59 ms |

본문은 52 %(cloud), 41 %(깊이), 54 %(색)로 준다. 3.7 MB cloud라면 약 700 Mbit/s보다 느린 연결에서 시간을 아낀다(위 숫자로 계산한 것). PC 한 대 안이나 더 빠른 선에서는 cloud마다 20 ms쯤 더 들고, `compression_level = 0`이면 그것이 없다.

### 6.3 kind — 메시지 타입 번호

| kind | 타입 | kind | 타입 |
|---:|---|---:|---|
| 1 | Twist | 11 | Log (rosout) |
| 2 | String | 12 | PoseStamped |
| 3 | TFMessage | 13 | PoseWithCovarianceStamped |
| 4 | LaserScan | 14 | Empty |
| 5 | Imu | 15 | Bool |
| 6 | Odometry | 16 | Rpc (RPC와 액션 프레임) |
| 7 | JointState | 17 | Image |
| 8 | OccupancyGrid | 18 | ParameterEvent |
| 9 | Path | 19 | MapMarkers |
| 10 | DiagnosticArray | **64~255** | **사용자 타입** |

20(`DiagnosticStatus`), 21(`PointCloud2`), 22(`NavSatFix`), 23(`CameraInfo`), 24(`srf_msgs/Mesh`), 25(`srf_msgs/ServiceEvent`), 26(`lifecycle_msgs/TransitionEvent`), 27(`Joy`), 28(`JoyFeedback`), 29(`BatteryState`), 30(`srf_msgs/Audio`)도 SRF 타입이다. 1~63은 SRF가 쓰는 번호다. 내 메시지를 64~255의 번호로 **한 번** **등록**하면 네트워크, bag, 웹이 모두 알아듣는다(peer끼리 번호가 같아야 한다):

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

네 번째 함수 `to_json(std::string& out, const T&)`를 주면 뷰어와 `srf topic echo`에 내용이 보이고 bag에서 내보낼 수 있다. 필드 이름은 메시지의 것을 쓴다. 바이트 배열은 `net::json_bytes(size)`로 크기만 보여 준다: `"data": "<921600 bytes>"`, 내장 `Image`와 `PointCloud2`가 하는 대로다.

codec이 없는 타입도 **이 프로세스 안에서는 그대로 된다**. 원격 peer가 그 토픽을 구독하면 한 번 경고한다("토픽 코덱이 없어 원격으로 보내지 않는다").

### 6.4 제어 메시지

`type=4`, `topic`은 제어 이름, payload는 `\n`으로 나눈 글이다.

| 토픽 | 내용 | 언제 |
|---|---|---|
| `__hello` | `srf` / `version=` / `auth=0\|1` / `name=` / `id=` (App id) / `pack=zstd\|none` (압축) / `encrypt=0\|1` / `key=` (자기 것이라고 말하는 공개 열쇠, 로그용. `__auth`가 증명한다) | 양쪽, 붙자마자 |
| `__auth` | 악수 메시지 셋 ([악수](#악수-차례)) | hello 뒤, 열쇠를 쓸 때: 붙는 쪽, 듣는 쪽, 붙는 쪽 |
| `__apps` | 줄마다 `app id TAB name` 하나 | ready 바로 뒤(아래 목록들보다 먼저), 그리고 새 App을 들었을 때 |
| `__nodes` | 줄마다 `app id TAB number TAB node id TAB node TAB class` 하나 | ready 바로 전(아는 것 모두), 그리고 새 번호를 쓰는 첫 프레임 전. 새것이면 넘겨준다. 한 번 안 번호는 바뀌지 않는다. 많아야 16384개를 갖고, 더는 닿지 않는 App의 것은 버린다 |
| `__discover` | 줄마다 `topic TAB type name` 하나 | ready 바로 뒤, 물어볼 때, 새 토픽의 첫 메시지 20 ms 뒤, 새 토픽이 있으면 2초마다 |
| `__ping` | 보낸 쪽의 steady 시각 (ns) | ready 바로 뒤, 그다음 2초마다 |
| `__pong` | ping의 글, 그다음 그것이 온 때와 답할 때의 받는 쪽 시스템 시각 (App이 시뮬레이션 시간이면 대신 `sim`) | `__ping`의 답. 왕복 시간과 시계 차이를 준다 |
| `__clocks` | 줄마다 `app id, offset, uncertainty, hops` 하나 | 2초마다: 이 App 뒤에 있는 App들의 시계 차이 ([clock-sync.md](clock-sync_KO.md)) |
| `__discover_request` | (없음) | 최신 토픽 목록이 필요할 때 |
| `__subscribe` | 줄마다 `topic TAB hops TAB app id [TAB Apps]` 하나: 구독하는 App (receive_remap의 원래 이름 포함). `srf/session`은 모든 목록에 있고 그 App으로 가는 길을 알려 준다. `clients`가 있는 App은 여기에 다른 것을 적지 않는다 | ready 바로 뒤, 그리고 구독이 바뀔 때마다. 끝의 Apps 는 그 구독이 받을 App (`receive_from` · `from`): 거기에 없는 App 은 보내지 않는다. 비면 모두 |
| `__services` | 줄마다 `service TAB hops TAB app id` 하나: 그것을 주는 App | ready 바로 뒤, 그리고 서비스가 바뀔 때마다 |

### 6.5 RPC 봉투

```
u32 request_id · u8 status (0 request · 1 ok · 2 error · 3 still moving) · u8 packed · str request_type · str response_type ·
u32 payload_len · payload (request/response message) · str error ·            (str = u32 length + bytes)
u8 hops · u64 target App (0 = any owner) · u64 calling App · str calling node ("" = 노드 없이) · u64 그 노드의 id ·
str 고른 노드 ("" = App만 골랐다, 아니면 항목들) · u8 tag length (0 or 28) · tag
```

`packed` = 1: payload가 zstd 프레임이다. 토픽과 같은 두 설정([6.2b](#62b-압축한-peer-토픽-type-9))을 쓰지만 다시 늘어놓지는 않는다. 1 MiB 이상이면 가운데 64 KiB로 먼저 해 보고, 3 %보다 덜 줄면(PNG, 압축 파일) 그대로 보낸다. `max_message_size`는 양쪽에서 압축을 푼 크기를 제한하고, 도장은 압축을 푼 payload를 지키며, 중앙 서버는 풀지 않고 넘긴다(압축을 끈 peer에게 갈 때만 푼다).

PC 한 대에서 잰 값(`compression_level` 0 → 1): 111 MB `surface.ply`는 62 %로 줄고 0.72 → 1.34초 걸린다. 그래서 약 500 Mbit/s보다 느린 연결에서 시간을 아낀다. 110 KB `map.pgm`은 7 %로 준다. PNG 42 MB는 0.27 → 0.25초(잡음). 작은 호출의 왕복: 20 B와 900 B는 그대로(0.03 ms), 2 KB는 0.03 → 0.07 ms, 20 KB는 0.05 → 0.25 ms.

### 6.6 액션 이벤트

```
str goal_id · u8 has_feedback · u8 has_result · u32 len · feedback · u32 len · result · u8 status
```
토픽 이름은 `<action>/_action/event`이므로 codec(goal · feedback · result 인코더)은 액션 이름으로 찾는다.

### 6.7 조각

```
u32 id · u32 offset · u32 total · u8 original type · original payload[offset, offset+64KiB)
```
`fragment_threshold`보다 큰 프레임에만 쓴다. 받는 쪽은 차례대로(TCP) 이어 붙여 메시지 전체를 한 번만 건넨다: 100 MB 지도라도 내기 한 번, 콜백 한 번이다. offset이 맞지 않거나 그 토픽의 새 메시지가 시작되면 그 조각 묶음을 버린다. `PeerNetwork::incoming()`은 메시지가 얼마나 왔는지 알려 준다(진행 표시용).

## 7. 무엇을 보내나 — 구독한 토픽만

구독 소식이 먼저 가고, 그다음부터 메시지가 간다. 중앙 서버를 거칠 때는 이렇다:

```mermaid
sequenceDiagram
  participant R as 로봇
  participant H as 중앙 서버
  participant V as 노트북
  Note over R: 구독하는 App이 없으면<br/>보내지 않는다
  V->>H: "scan" 구독
  H->>R: "scan" 구독 (노트북 대신)
  Note over R,V: 이제부터 로봇이 scan 을 낼 때마다
  R->>H: scan 한 번
  H->>V: 받은 그대로 넘긴다
```

보내는 App 안에서는:

```mermaid
flowchart TD
  P["노드가 publish(topic, msg, qos)를 부른다"] --> L["같은 프로세스의 구독자에게 전한다<br/>(복사 없음)"]
  P --> H["PeerNetwork의 publish hook"]
  H --> Q1{"이 토픽을 구독한 peer가 있나?<br/>(__subscribe 목록)"}
  Q1 -- "아니오 · latched도 아님" --> X["끝 — 직렬화조차 하지 않는다"]
  Q1 -- "예 / latched" --> Q2{"codec이 있나? (kind)"}
  Q2 -- "아니오" --> W["한 번 경고 (원격이 구독했으면)"]
  Q2 -- "예" --> E["한 번 인코딩 → shared_ptr 프레임"]
  E --> C["latched면 마지막 depth개를 기억한다<br/>(나중에 붙는 peer용)"]
  E --> S["구독한 peer마다 같은 프레임을 큐에 넣는다<br/>(함께 쓴다, 복사 없음)"]
```

- **연결마다 한 벌.** 두 연결로 닿을 수 있는 App은 그중 하나, 가장 짧은 쪽으로 메시지를 받는다. 길이가 같으면 다른 구독자도 함께 나르는 쪽을 골라 프레임 하나를 같이 쓴다([서버 둘](#서버-둘--한-벌만-하나가-죽으면-다른-하나가-잇는다)).
- **보는 사람이 없으면 공짜**: 구독한 peer가 없으면 인코딩도 하지 않는다. 카메라를 켜 두어도 보는 뷰어가 없으면 네트워크 사용량은 0이다.
- **인코딩은 한 번, peer는 여럿**: 프레임을 `shared_ptr`로 함께 쓰므로 peer가 열이어도 직렬화는 한 번이다.
- **아직 목록이 오지 않은 peer**(`__discover` 전)에게는 일단 보낸다 — 붙자마자 보낸 값을 놓치지 않게.
- **latched (TransientLocal)**: 지도, 로봇 모델, `tf_static`처럼 늦게 온 쪽에도 닿아야 하는 값. 마지막 프레임을 내는 쪽의 depth까지
  기억했다가 peer가 그 토픽을 **새로 구독하는 순간** 다시 보낸다. `tf_static`처럼 내는 쪽마다 다른 메시지를 보내는 토픽은 depth 안에 모두 남는다.
  latched 값은 그것을 낸 App만 갖고 있고, 중앙 서버를 거치는 경우에도 그 App이 새 구독자마다 보낸다. 늦게 온 구독자가 이미 사라진 로봇의 값을 받는 일은 없다. 이미 받은 것은 보낸 App이 떠난 뒤에도 콜백까지 간다. 막 떠난 App의 명령도 그렇다(DDS처럼). 떠난 App들이 큐에 남긴 것은 노드 이름마다 큐 깊이 하나까지만, 명령(depth 1)은 모두 합쳐 하나만 남는다. `KEEP_ALL`이면 아무것도 버리지 않는다.
  depth는 노드마다 따로 센다: 한 App의 두 노드가 같은 latched 토픽에 내면 늦게 온 구독자는 **둘 다**의 마지막 값을 낸 차례대로 받는다(ROS 2처럼). 사라진 노드의 값은 그 App이 떠날 때까지 남는다. 노드 없이 낸 것은 하나로 센다.
  구독자로 가는 길의 연결이 끊기면 내는 쪽이 latched 값을 다시 보낸다: 다른 연결이 있으면 그리로 바로, 없으면 구독자가 돌아왔을 때(보안을 켰으면 2초 안에). 이웃 하나를 거쳐 닿던 구독자에게 더는 닿지 않거나 더 먼 길로만 닿을 때 그것을 알아챈다. 이미 가진 App은 버린다.
  고른 App(`to`)에게 낸 latched 메시지는 그 App들을 기다린다. depth는 고른 것마다 따로 센다. 여러 선택에 맞는 App은 그 가운데 가장 새것만 받을 수 있다.
- **receive_remap**: 원격의 `cmd_vel`을 여기서는 `cmd_vel_teleop`으로 받는다(구독할 때는 원래 이름으로 달라고 한다).
- **latched, 보안을 켰을 때**: 내는 쪽과 구독자 사이의 세션이 열릴 때도 다시 보낸다. 그 전에는 구독자가 내는 쪽이 자기 목록에 있는 App인 줄 아직 몰라서 버렸을 수 있다.
- **가장 새 latched 값이 남는다**: 큰 지도를 새 구독자에게 다시 보내는 사이에 더 새것이 앞지를 수 있다. 같은 노드가 나중에 낸 것이 depth개 온 뒤에 닿은 옛 값은 버린다.
- **latched가 아닌 것은 기다리지 않는다**: 보안을 켰으면 두 App이 서로 확인하기 전에 낸 메시지는 잃는다. KEEP_ALL이어도, `get_subscription_count()`가 이미 1이어도 그렇다.
- **막 붙은 뒤의 서비스 호출**은 바로 붙은 App마다 서비스 목록이 올 때까지 기다렸다가 한 번만 나가거나 "no peer serves"로 끝난다. 액션 goal은 자기 App의 구독을 먼저 보내므로 피드백과 결과를 잃지 않는다.
- **`executor_threads = 0`이면** 콜백이 연결을 읽는 스레드에서 돈다: 그 안에서 원격 서비스를 부르면 답을 받지 못하고 시간 초과로 끝난다. Context에 스레드를 주거나 다른 스레드에서 부른다.
- **`security: false`면** 붙은 App이 다른 App의 이름으로 큰 순번을 지어 내서 그 App의 latched 값을 막을 수 있다. 보안을 켜면 못 한다.

## 8. 보내는 차례 — peer마다 큐 둘

peer마다 **읽기 스레드 하나, 쓰기 스레드 하나**, 그리고 보내기 큐가 둘 있다.
규칙은 클래스 하나, [`SendQueue`](../src/net/send/send_queue.hpp) 에 모여 있다. 소켓도 잠금도 모르고, `Peer` 가 자리를 묻고 (`offer`) 다음에 나갈 것을 받는다 (`next`). 테스트: 연결 없이 [`test_send_queue.cpp`](../tests/test_send_queue.cpp), 연결까지 [`test_send_order.cpp`](../tests/test_send_order.cpp).

```mermaid
flowchart LR
  subgraph 내는 스레드
    F["프레임"] --> D{"큐가 비었고<br/>≤ 64 KiB이고<br/>마지막 직접 쓰기에서 20 µs 지났나?"}
  end
  D -- "예 (빠른 길)" --> NB["소켓에 바로 쓴다, 기다리지 않는다<br/>(쓰기 스레드를 깨우는 시간이 없다)"]
  NB -- "소켓 버퍼가 차서 일부만 썼다" --> PEND["남은 바이트 = pending<br/>(가장 먼저 나간다)"]
  D -- "아니오" --> K{"KEEP_LAST이고<br/>이 토픽의 프레임이 이미 depth개 기다리나?"}
  K -- "예" --> DROP["가장 오래된 것을 버리고, 큐에서의 그 자리는<br/>그 토픽의 다음 것(없으면 이 프레임)이 잇는다"] --> PUSH
  K -- "아니오" --> PUSH{"크기 > fragment_threshold이거나<br/>이 토픽이 이미 큰 큐에 있나?"}
  PUSH -- "작다" --> SMALL["작은 큐 (queue)"]
  PUSH -- "크다" --> BULK["큰 큐 (bulk)"]
  subgraph 쓰기 스레드의 루프
    W1["1. 커널에 자리가 날 때까지 기다린 뒤<br/>pending"] --> W2["2. 작은 큐에서 16 KiB까지 (sendmsg 한 번)<br/>lifespan이 지난 것은 버린다"] --> W3["3. 작은 큐가 비었거나 작은 프레임 128개 또는 128 KiB마다:<br/>큰 큐에서 32 KiB 조각 하나"]
  end
  SMALL --> W2
  BULK --> W3
  PEND --> W1
```

규칙을 하나씩:

| 규칙 | 왜 |
|---|---|
| **KEEP_LAST 토픽은 내는 쪽의 depth까지만 기다린다** — 넘으면 가장 오래된 것을 버린다 | 속도 명령(`QOS_COMMAND`, depth 1)은 **가장 최근 것만** 보낸다. 느린 연결에 옛 명령이 쌓이지 않는다 |
| **큐에서의 자리는 남는다**: 가장 오래된 것을 버리면 그 토픽의 다음 것이 그 자리로 오고(그 App의 다른 노드가 낸 것이어도. 없으면 새 프레임이 바로 선다), 새 프레임은 맨 뒤에 선다. 한 토픽 안의 차례는 바뀌지 않는다: 보안을 켜면 도장의 번호가 토픽마다 하나라, 1초 넘게 앞지른 메시지를 받는 쪽이 거절한다 | 큐가 비는 것보다 자주 내는 토픽은 늘 다시 맨 뒤로 가서 영영 나가지 못했다. 자리를 지키는 것은 토픽마다 하나뿐이라, 그 뒤에 선 서비스 호출은 토픽마다 `depth`개가 아니라 하나씩만 기다린다. 이제 프레임이 먼저 보낸 호출이나 다른 토픽의 메시지보다 앞서 나갈 수 있다 |
| **한 노드의 작은 latched 메시지는 낸 차례를 지킨다**: 함께 앞으로 당기고, 새것은 그 자리들 가운데 마지막에 선다. 다른 노드가 낸 같은 토픽을 앞지르게 되면 자리를 그대로 두고 새것은 맨 뒤에 선다 | E-STOP을 누른 이름을 본 쪽은 그 세기를 이미 보았다 |
| **프레임은 되도록 늦게 큐를 떠난다**: 쓰기 스레드는 커널에 자리가 날 때까지 먼저 기다리고, 작은 프레임을 많아야 16 KiB 꺼내며, 커널은 보내지 않은 것을 32 KiB쯤만 갖는다(`TCP_NOTSENT_LOWAT`, Linux와 macOS) | 큐를 떠난 것은 새것으로 바꾸거나 버릴 수 없다. 100 kB/s 연결에 토픽 60개일 때 명령은 닿을 때 많게는 3.4초 묵었고, 지금은 1.5초다. 그 가운데 0.9초는 시험에 쓴 연결이 쥔 것이다 |
| **큐에서 `lifespan`이 지난 KEEP_LAST 프레임은 보내지 않는다** | 보내는 쪽은 나이를 정확히 안다. 받는 쪽이 나이를 모를 때도 늦은 `cmd_vel`은 나가지 않는다 |
| 프레임은 자기 노드의 이름이나 새 세션보다 앞으로 가지 않는다 | 받는 쪽이 읽을 수 없다 |
| **토픽과 보낸 App마다 따로 센다**. depth가 1보다 크거나 latched면 노드마다 | 중앙 서버에서 한 로봇의 `tf`가 다른 로봇의 것을 밀어내지 않고, 많이 보내는 노드가 다른 노드의 것을 밀어내지 않는다. 명령(depth 1)은 App마다 하나다: 그 App의 가장 새것만 로봇을 움직여야 한다 |
| **큐 전체의 한도는 4096 프레임 · 64 MiB** — 차면 버려도 되는 프레임(KEEP_LAST)부터, 큰 큐부터 버린다 | 상대가 느려도 메모리가 끝없이 늘지 않는다 |
| **제어 프레임(이름, 구독, 서비스)은 늘 자리를 얻는다** | 무언가 바뀔 때 한 번만 나간다. 하나를 잃으면 서비스나 구독이 영영 보이지 않는다. 4096개(또는 16 MiB)가 기다리면 상대가 읽지 않는 것이다: 연결을 끊고, 새 연결은 전체 목록으로 시작한다 |
| **버릴 수 없는 프레임(KEEP_ALL 토픽, RPC)은 내는 쪽을 많아야 2초 기다리게 한다** — 그래도 자리가 없으면 버리고 경고한다 | ROS의 reliable KEEP_ALL처럼 잃지 않으려 하지만, 죽은 상대가 내는 쪽을 끝없이 막지는 못한다 |
| **작은 프레임은 `sendmsg` 한 번으로 묶는다** (헤더만 모으고 payload는 복사하지 않는다) | 시스템 호출이 준다 |
| **빠른 길**: 큐가 비었으면 내는 스레드가 기다리지 않고 바로 쓴다. 마지막 직접 쓰기에서 20 µs 안이면 큐로 간다(몰아치는 중이다) | 메시지 하나일 때는 가장 빠르게, 몰아칠 때는 묶어서 |
| **나가기를 기다리는 latched 메시지는 자리가 없다고 버리지 않는다**. 같은 토픽, 같은 노드의 새것으로 바뀔 뿐이다(반쯤 보낸 것도). 저마다 많아야 `depth`개만 기다리므로(한 App의 노드가 16384개를 넘으면 그 뒤는 하나로 센다) 바이트는 한도에 넣지 않는다 | 한 번 놓친 지도, 메시, `robot_description`은 다시 오지 않는다 |
| **큰 프레임 나누기**: `fragment_threshold`를 넘으면 32 KiB 조각으로 나눈다. 조각은 작은 큐가 비었을 때, 아니면 작은 프레임 128개 또는 128 KiB마다 하나씩 나간다 | 1 MiB 카메라 이미지를 보내는 동안에도 `cmd_vel`은 이미지 전체가 아니라 연결의 약 100 KiB만 기다린다: 1 MB/s 연결에서 4 MB 메시지일 때 0.11초, 통째로 보내면 1.6초 (중간값). 거꾸로, 기준보다 작은 카메라 영상은 작은 큐에 서지만 지도, 메시, 큰 답도 꽉 찬 연결의 5분의 1쯤은 얻는다 |
| 같은 토픽이 이미 큰 큐에 있으면 그 뒤에 선다. 큰 메시지는 그 토픽의 앞의 것도, 줄에 설 때 있던 노드의 이름이나 세션도 작은 큐에 남아 있지 않을 때 시작한다. 나중에 온 것은 기다리지 않고(보안을 켜면 세션 프레임이 2초마다 나간다), 그 자리를 이은 새것도 처음부터 다시 기다리지 않는다 | 한 토픽 안의 차례가 지켜진다. 조각 사이에 같은 토픽의 작은 메시지가 닿으면 받는 쪽이 큰 것을 버린다 |
| `TCP_NODELAY` · 보내기 제한 시간 1초 · `socket_send_buffer` (선택) | Nagle이 작은 명령을 붙잡지 않는다. 커널 버퍼가 작으면 큰 데이터 뒤에서 덜 기다린다 |

느린 연결에서 잰 값(100 Mbps, 카메라 10 fps): 나누기 + 작은 소켓 버퍼로 명령 왕복의 **p99가 87 ms에서 30 ms로 준다**(중간값은 0.15에서 19 ms로 는다).
위의 커널 한도(`TCP_NOTSENT_LOWAT`)가 생기기 전에 컨테이너에서 쟀다. 지금은 나누기가 기본으로 켜져 있고, 작은 버퍼(`socket_send_buffer`)만 꺼져 있다.

## 9. 무리 전체로 퍼지기 — 넘겨주기와 고리 막기

받은 토픽 프레임은 온 곳만 빼고, 그것을 구독한 모든 peer에게 **받은 그대로**(풀었다 다시 싸지 않고) 넘긴다. 여기에 구독자가 있을 때만 푼다. 그래서 바로 이어지지 않은 로봇에도 닿는다.

```mermaid
flowchart LR
  subgraph 줄
    A1((A)) -->|"내기"| B1((B)) -->|"넘기기"| C1((C))
  end
  subgraph 별
    H((중앙 서버)) --- X((robot1))
    H --- Y((robot2))
    H --- Z((robot3))
  end
```

robot1이 내면 중앙 서버가 받아 robot2와 robot3에게 넘긴다(robot1에게 되돌려 보내지는 않는다).

### 구독도 퍼진다 — 로봇은 한 번만 보낸다

peer가 이웃마다 보내는 `__subscribe`에는 자기 구독 **더하기 다른 모든 이웃의 구독**이 들어 있고(split horizon), 저마다 구독하는 App과 hop 수가 붙는다.
바뀔 때만 다시 보낸다. 그래서 줄 `A ← B ← C`에서 C가 A의 카메라를 구독하면, B에 구독하는 것이 없어도 B가 C 대신 A에게 달라고 한다.
A는 프레임을 B에게 **한 번만** 보낸다. B가 C에게(그리고 B에 붙어 있으면 D, E, …에게) 넘긴다.

**받을 App 도 같이 퍼진다.** `node.receive_from({"pak"})` 이나 `subscribe(…, from)` 으로 고른 App 은 광고에 붙어 가고, 중계하는 App 은 그대로 넘긴다. 그래서 고르지 않은 App 은 처음부터 보내지 않는다. 한 App 안의 구독들이 고른 것은 합친다. 다시 고르면 그 App 의 남긴 (latched) 값이 다시 온다. 노드까지 적은 고름은 App 까지만 광고하고, 노드는 받은 뒤에 거른다.

```mermaid
flowchart LR
  A["로봇 A<br/>(Wi-Fi)"] -->|"카메라, 한 번"| B["PC B<br/>(유선)"]
  B -->|"카메라"| C["PC C"]
  B -->|"카메라"| D["PC D"]
```

느린 연결(로봇의 Wi-Fi)이 뷰어 수만큼 같은 데이터를 나르지 않게 하는 방법이다: **로봇에는 App 하나만 붙이고,
나머지는 그 App에 붙인다.** C가 A와 B 모두에 붙어 있으면 A는 B를 거치지 않고 C에게 바로 보낸다: 구독자마다 A의 연결에 한 벌씩 든다.

### 서버 둘 — 한 벌만, 하나가 죽으면 다른 하나가 잇는다

```mermaid
sequenceDiagram
  participant R as 로봇
  participant S1 as 중앙 서버 1
  participant S2 as 중앙 서버 2
  participant V as 노트북
  Note over R,V: 로봇과 노트북은 둘 다에 붙어 있다
  R->>S1: scan 한 번
  S1->>V: 넘긴다
  Note over S1: 중앙 서버 1 이 없어진다
  Note over R: 연결이 닫히면 바로 바꾼다<br/>말없이 멎으면 1–3 초 뒤에 바꾼다
  R->>S2: scan 한 번
  S2->>V: 넘긴다
```

App은 서버 S1과 S2에 동시에 붙어 있을 수 있다. B가 낸 것은 B를 한 번 떠나 Q에 한 번 닿는다:

- 뷰어 W가 S2에만 붙어 있으면: B의 프레임 하나로 Q와 W 모두 S2를 거쳐 받는다.
- S1이 사라지면: B는 연결이 닫히는 것을 보자마자 S2를 쓴다. 전원이 나간 서버는 아무것도 닫지 않는다. 3초 동안 조용한 연결은(모든 연결에 2초마다 물어본다) 다른 길이 없을 때만 쓴다. 그 사이 죽은 연결로 보낸 메시지는 잃고, latched는 연결이 끊길 때 다시 보낸다.
- PC 한 대에서 약 100 Hz 토픽으로 잰 값: 서버가 닫히면 110–180 ms 조용하고 잃은 것이 없다. 서버가 얼어붙으면(전원이 나간 것처럼) 약 2초 조용하고 약 890개 가운데 186–198개를 잃는다. `security`를 켜든 끄든 같다. 2초는 서버 소식을 마지막으로 들은 때에 따라 1초에서 3초 사이가 된다.
- 테스트: [`tests/test_two_servers.cpp`](../tests/test_two_servers.cpp)가 연결마다의 바이트와 잃은 메시지를 센다.

### 고리가 있으면? — 딱 한 번

연결이 고리(A–B–C–A)를 이루면 메시지가 두 길로 오거나 **끝없이 돌** 수 있다. 구독자가 두 연결로 닿을 때 프레임은 받는 쪽을 이름으로 적고, 저마다 한 길로만 간다. 연결과 구독이 아직 바뀌는 중에는 둘째 벌이 생길 수 있으므로, 모든 프레임에
**처음 낸 쪽의 id(`origin`, 프로세스마다의 무작위 64비트 값)와 차례 번호(`seq`)** 도 실린다:

```mermaid
sequenceDiagram
  participant A
  participant B
  participant C
  A->>B: m (origin=A, seq=7)
  A->>C: m (origin=A, seq=7)
  Note over B: 처음 본다 → 여기에 낸다 → C에 넘긴다
  Note over C: 처음 본다 → 여기에 낸다 → B에 넘긴다
  B->>C: m (origin=A, seq=7)  ← 원래 id와 seq 그대로
  C->>B: m (origin=A, seq=7)
  Note over B,C: (A, 7)은 이미 봤다 → 버린다 (duplicates_dropped += 1)
  Note over A: A로 돌아와도 origin == 나 → 버린다
```

- peer는 origin마다 **최근 차례 번호 4096개**를 기억한다(`kSeenPerOrigin`). 그보다 늦게 오는 겹친 것은 없다고 본다.
- `PeerNetwork::duplicates_dropped()`가 몇 개를 버렸는지 알려 준다. 연결이 그대로인 동안은 고리에서도 0이다.
- 테스트: [`net_peer_relay_chain_and_ring_deliver_once`](../tests/test_net.cpp) — 줄과 고리에서 메시지 3개가 프로세스마다 정확히
  3번 도착하고, 버릴 것이 없었다.
- 온 peer에게 되돌려 보내지 않는 것은 같은 토픽뿐이다 — 그 메시지 때문에 생긴 **답과 상태**는 보낸 peer에게도 간다
  (예: 원격 명령을 받은 뒤 내는 `status` 토픽).

> 서비스, 액션, 파라미터도 중앙 서버를 거쳐 간다 — [10절](#10-서비스--액션--파라미터-rpc) 참고.

### 누가 누구와 말할 수 있나 — `relay`

App은 자기에게 붙은 App들을 서로 이어 줄 수 있다. 로봇이 여럿이면 위험하므로 기본은 꺼져 있다: 로봇 하나의 `cmd_vel`이 다른 로봇을 몬다. 무엇을 넘길지는 중앙 서버가 app.yaml(`network.relay`)이나 코드(`PeerNetworkOptions::relay`)로 정한다:

```yaml
network:
  relay:
    enabled: true
    filter:                # 안 적으면 모두
      apps: [viz]          # 이 App들이 보내거나 받는 것
      servers: true        # 이 App이 붙어 간 서버들과 오가는 것
```

| `enabled` | `filter` | 넘기는 것 |
|---|---|---|
| `false` (기본) | 무시 | 없음 |
| `true` | 비움 | 모든 App 사이의 모든 것 |
| `true` | `apps: [viz]` | 보내는 App **이나** 받는 App이 목록에 있을 때만: 로봇 ↔ viz는 되고 로봇 ↔ 로봇은 막힌다. 나중에 붙는 로봇도 목록을 고치지 않고 막힌다 |
| `true` | `servers: true` | 이 App이 붙어 간 [`servers`](#서버가-안-될-때--fallback)의 자리에 있는 App과 오가는 것만. `servers: [leader1]`은 `leader1` 자리에 **지금** 있는 App이다: 예비로 옮기면 그 서버를 뜻하게 되므로 거르기를 고칠 필요가 없다 |

- 토픽, latched 값, 구독, 서비스, 파라미터, 액션에 똑같이 듣는다.
- **App을 알아보게 하는 것은 늘 지나간다**, 옵션이 무엇이든: 이름과 id, `srf/apps` 토픽과 `srf/apps/<id>` 서비스(토픽 목록, 내고 받는 쪽, 연결), 시계 차이. 옵션은 명령이 섞이지 않게 할 뿐, 누가 있는지 숨기지 않는다.
- 바로 옆 이웃이 아니라, 처음 내거나 부른 App과 마지막에 받는 App을 보고 정한다. 그래서 이런 App이 줄지어 있어도(viz – router – router – 로봇) 똑같이 된다. 줄의 모든 App에 그 짝을 지나가게 하는 옵션이 있어야 한다.
- 목록은 모든 [App 고르기](#app--노드-고르기)와 같게 쓴다. id를 적은 항목은 그 App이 다시 시작하면 맞지 않는다. 닿을 수 있는 App이 하나도 맞지 않으면 로그가 말해 준다.
- **켜진 채로**: `PeerNetwork::set_relay`, 서비스 `app/set_relay`([`app` 노드](nodes/app_KO.md)), `srf app relay APP on|off`.
- 길을 고르는 것이지 보안이 아니다: 이름은 App이 스스로 말하는 것이다.
- 노드도 화면도 없이 이런 중앙 서버만 돌리려면: `srf app run router --relay-filter viz` ([srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md)).
- 테스트: [`tests/test_app_select.cpp`](../tests/test_app_select.cpp), [`tests/test_fallback.cpp`](../tests/test_fallback.cpp).

### 서버가 안 될 때 — `fallback`

`servers`는 이 App이 이름을 붙인 자리들의 목록이다. 자리마다, 그 서버가 안 되면 대신 맡을 서버를 적을 수 있다:

```yaml
network:
  security: true
  secret_key_file: ../secrets/robot.key
  servers:
    leader1:                                   # 이름은 내가 붙인다
      host: 192.168.0.10
      port: 9000                               # 안 적으면 9000
      public_key: "mC4v…8Xs="
      connect: true                            # 뜰 때 붙는다. 안 적으면 주소만 안다
      fallback:                                # leader1이 안 되면
        servers: [leader2]                     #   여기로, 차례대로
        when:
          leave:                               #   언제 떠나나
            silent: 3                          #     3초 동안 소식이 없으면 (기본)
            slow: {over: 0.2, for: 10}         #     왕복 0.2초 넘는 것이 10초 이어지면 (안 적으면 느린 것은 안 본다)
          next: 3                              #   한 서버에 3초(기본) 붙어 보고, 안 되면 목록의 다음으로
          return: 10                           #   leader1이 10초 내내 살아 있으면 제자리로 (안 적으면 그대로 머문다)
    leader2: {host: 192.168.0.11, public_key: "mC4v…8Xs="}   # `connect`가 없다: 알기만 하고 안 붙는다
```

```mermaid
flowchart LR
  R[로봇] -->|leader1 자리| L1[leader1]
  R -.->|소식이 없거나 느리면| L2[leader2]
```

- **소식이 없다**는 모든 경우다: 닿지 않음, 끊김, 붙어 있는데 답이 없음(전원이 나간 컴퓨터). App이 `silent` 안에 세 번 스스로 물어보므로, 할 말이 없어 조용한 서버를 죽었다고 보지 않는다. 1초까지 아무렇게나 더 기다린다: 한 서버의 App들이 다음 서버로 한꺼번에 몰리지 않게.
- **느리다**면 정말 더 빠른 서버로만 옮긴다: 거기에 붙어 세 번 물어보고, 답마다 지금의 반보다 덜 걸려야 옮긴다. 아니면 그대로 있다가 `for`만큼 뒤에 다시 본다. 여기서도 기다리는 시간이 App마다 조금 다르다: 반쯤 떠나면 남은 App에는 그 서버가 다시 빨라질 수 있다.
- **하나씩 차례로**: 한 서버에 `next: 3`초 동안 1초마다 다시 붙어 보고, 안 되면 다음 서버로 간다. 예비 서버가 뜨는 데 오래 걸리면 길게, 예비가 많으면 짧게. 느린 서버에 아직 붙어 있을 때는 하나에 한 번씩만 해 본다.
- **제자리로 돌아갈지는 고른다.** `return`이 없으면 leader1이 돌아와도 옮긴 곳에 머문다. `return: 10`이면 leader1이 10초 동안 끊김 없이 살아 있은 뒤에 돌아간다(한꺼번에 돌아가지 않게 App마다 조금씩 더 기다린다). 켜졌다 꺼졌다 하는 서버를 따라 왔다 갔다 하지 않게. 여기서도 새 연결을 먼저 만든다: leader1이 살아 있는 척만 하면 그대로 있는다. `slow`를 적었으면 leader1이 `over`의 반 안에 답해야 한다. `srf app server return robot leader1`(또는 `PeerNetwork::return_server`)은 지금 돌려보낸다.
- leader2도 안 되면 목록의 다음으로 가고, 마지막 다음은 다시 leader1이다.
- 그 자리만 옮긴다. 다른 서버와의 연결은 그대로이고, 다른 자리에서 이미 붙어 있는 서버는 건너뛴다.
- 느린 서버를 떠날 때는 잃는 것이 없다: 새 연결을 먼저 만들고, 옛 연결로 갈 것을 마저 보낸다. **죽은** 서버로 가던 것은 잃는다(어느 연결이든 끊기면 그렇다). 마지막 latched 값은 다시 온다.
- **서버가 자기에게 붙은 App들에게 갈 곳을 알려 줄 수 있다**: 그 서버의 `network.fallback`. 이름은 그 서버의 `servers`에 있는 것이다.

  ```yaml
  # leader1의 app.yaml
  network:
    security: true
    servers:
      leader2: {host: 192.168.0.11, public_key: "mC4v…8Xs="}
    fallback: {servers: [leader2], when: {leave: {silent: 3}}}   # 나에게 붙은 모두에게: 내가 안 되면 여기로
  ```

  주소와 공개 열쇠가 함께 가므로 로봇은 leader1만 알면 된다. 로봇의 파일에 적힌 `fallback`보다 먼저이고, 그 서버가 있는 자리에만 듣는다. 열쇠로 확인한 서버의 말만 듣는다(양쪽 다 `security: true`): 다른 누가 로봇을 엉뚱한 곳으로 보내지 못한다. 로봇은 leader2의 `clients`에도 있어야 한다. 주소는 로봇에게서 닿는 것을 적는다(`127.0.0.1`이 아니라).
- **켜진 채로**: `PeerNetwork::set_fallback`, `connect_server`, `disconnect_server`, `return_server`, 또는 [`app` 노드](nodes/app_KO.md)의 서비스. 바꾼 `network.fallback`은 붙어 있는 App들에게 바로 간다.
- 지금 어디에 있나: `srf app info robot`(`leader1 192.168.0.10:9000 → 192.168.0.11:9000 (leader2)`), 또는 뷰어의 Apps 패널.
- 서버 둘이 서로 붙어 있고 `relay`를 켰으면, 로봇들이 다른 서버로 갈라져도 계속 이어진다.
- 테스트: [`tests/test_fallback.cpp`](../tests/test_fallback.cpp).

### App · 노드 고르기

App을 고르는 자리는 어디나 **목록**이고, 항목 가운데 **하나라도** 맞으면 골라진다. 빈 목록은 모든 App이다. 항목에서 `:` 앞이 App, 뒤가 노드다. `:`이 없으면 App 전체다.

| 항목 | 뜻 |
|---|---|
| `pak` | 이름이 `pak`인 모든 App |
| `pak#e2a643` | 이름이 `pak`이고 id가 `e2a643`으로 시작하는 App |
| `#e2a643` | id가 `e2a643`으로 시작하는 App |
| `/pa.*/` | 이름 **전체**가 정규식에 맞는 모든 App (`std::regex_match`, ECMAScript): `robot1`은 `/robot.*/`에 맞고 `my-robot1`은 아니다. 이름의 일부를 찾으려면 `/.*viz.*/`로 쓴다 |
| `pak:lidar_front` | `pak`의 노드 `lidar_front` |
| `pak:/lidar_.*/` | `pak`에서 이름 전체가 맞는 모든 노드 |
| `:lidar_front` | 모든 App의 노드 `lidar_front`. 이 App의 것도 |
| `/pa.*/:lidar_front`, `/pa.*/:/lidar_.*/`, `pak#e2a643:lidar_front` | App을 어떻게 적든 마찬가지다 |
| `pak:lidar_front#3f2a1c` | `pak`의 노드 `lidar_front` 가운데 id가 `3f2a1c`로 시작하는 것: 지금 켜져 있는 그것 |
| `pak:#3f2a1c` | `pak`에서 id가 `3f2a1c`로 시작하는 노드 |

```cpp
node.publish("cmd_vel_teleop", twist, srf_engine::QOS_KEEP_ALL, srf_engine::net::AppFilter{"pa23", "/pa.*/"});   // pa23 fits twice and still gets it once
node.subscribe<srf_engine::msgs::LaserScan>("scan", on_scan, srf_engine::QOS_SENSOR_DATA, srf_engine::net::AppFilter{"pak", "cam"});
node.subscribe<srf_engine::msgs::LaserScan>("scan", on_front, srf_engine::QOS_SENSOR_DATA, srf_engine::net::AppFilter{"pak:lidar_front"});   // not the scans of pak's lidar_rear
node.publish("cmd_vel", twist, srf_engine::QOS_CMD_VEL, srf_engine::net::AppFilter{"pak:base"});   // only the subscriptions of pak's node base
context.services().call<Request, Response>("save_map", request, srf_engine::net::AppFilter{"pak:map_saver"});   // an error when another node of pak serves it
client.send_goal(goal, on_feedback, srf_engine::net::AppFilter{"pak:arm"});
```
```yaml
relay: {enabled: true, filter: {apps: [pak, "/viz.*/"]}}   # App 만 고른다
```
```bash
srf topic echo scan --server pak.local --app pak:lidar_front
```

노드를 적을 수 있는 자리. 다른 자리에 적으면 켤 때나 부를 때 까닭을 말하는 오류가 난다. App 전체로 읽고 넘어가지 않는다.

| 어디서 | 노드 |
|---|---|
| `subscribe(…, from)` | 된다: 그 노드가 낸 것만 받는다. `:lidar_front`와 `pak:lidar_front`는 이 App의 노드에도 맞고, `pak`만 적으면 다른 App을 뜻한다 |
| `srf topic echo`, `hz`, `relay`, `srf bag record` (`--app`) | 된다: 그 노드가 낸 것만 |
| `publish(…, to)`, 웹 뷰어의 브라우저 화면이 내는 것도 | 된다: 그 노드의 구독만 받는다. 노드 없이 만든 구독(`context().topics()`)은 받지 않는다 |
| `services().call(…, to)`, `send_goal(…, to)`, `cancel_all_goals(to)` | 된다: App 부분으로 App을 찾고, 그 App의 다른 노드가 그 이름을 맡고 있으면 오류로 답한다 |
| 브라우저 화면이 보낸 요청의 `app` | 안 된다: 그 요청 때문에 하는 일이 모두 그 App에게 간다 |
| `network.clients`, `network.apps`, `relay.filter.apps` | 안 된다: 열쇠, 연결, 넘겨주기는 App의 것이다. (`network.servers`와 `fallback`에 적는 것은 App이 아니라 서버의 이름이다) |

| 어디서 | 맞는 App이 둘 이상이면 |
|---|---|
| `publish(…, to)`, `subscribe(…, from)` | 모두, 저마다 한 번씩 |
| `relay.filter.apps`, `network.clients` (`name`, `#id` 없이), `network.apps` | 저마다 따로 본다 |
| `services().call(…, to)`, `send_goal(…, to)` | 후보 이름을 알려 주는 오류. 답은 하나뿐이어야 하기 때문이다. 이름이 같은 App이 둘일 때도 그렇다: id로 고른다. 빈 목록이면 가장 가까운 App |
| `cancel_all_goals(to)` | **모두**: 멈추기는 절대 붙잡아 두지 않는다. 하나라도 취소했으면 true. 전하지 못한 App은 로그에 남는다. 빈 목록이면 가장 가까운 App |
| `ClientGoalHandle::cancel()` | goal을 받아 준 App으로 간다 |

- 항목은 글 하나이고 쉼표에서 자르지 않는다: `"/a{1,3}/"`는 정규식 하나다. yaml 목록, `srf` 명령에서 되풀이한 옵션, 웹 뷰어에서 되풀이한 query 파라미터도 목록이다.
- `net::AppFilter{"pak", "/pa.*/"}`가 목록을, `net::parse_app(text)`가 항목 하나를 읽고, `net::app_tag(name, id)`가 항목을 쓴다. 비었거나, 덜 끝났거나(`"/pak"`), 틀렸거나, back-reference가 있는 식은 그 식을 보여 주는 오류가 된다. 256바이트가 넘는 이름은 어떤 식에도 맞지 않는다.
- **보안을 끄면 이름은 App이 스스로 말하는 것일 뿐이다**. 그래서 `to`에 넓은 식을 쓰면 뜻하지 않은 App이 골라질 수 있다. 보안을 켜면 이름이 증명된다.
- `from`은 메시지가 도착한 곳에서 본다: 다른 App의 메시지도 이 App까지 와서 거기서 버려진다.
- App의 전원이 나갔다 다시 켜지면 옛 연결 때문에 같은 이름의 App이 둘로 보일 수 있다. 듣는 App은 이름과 열쇠가 같은(보안을 껐으면 주소가 같은) 새 연결이 오면 옛 연결에 물어보고, 1–2초 조용하면 닫는다. 답하는 App은 남는다.
- id는 적어도 16진수 6자리다. 보여 주는 id는 6자리이고, 아는 App 둘이 똑같아 보이면 더 길게 보여 준다. id가 두 App에 맞는 명령은 후보와 함께 거절한다.
- id는 App이 시작할 때마다 새로 생기므로, 적어 둔 `name#id`는 다시 시작하면 맞지 않는다. 파일에는 이름을 쓴다.
- **노드 이름과 id는 스스로 밝힌 값이라 실수를 막는 것이지 보안이 아니다.** 열쇠를 켜도 그렇다.
- `Node::id()`는 켤 때마다 새로 생기는 무작위 64비트 값이다. 그래서 `#3f2a1c`는 지금 치는 명령에 쓰고 파일에는 적지 않는다. 노드마다 세는 것(`depth`, latched 값)은 이름으로 센다: 다시 켠 노드는 제 자리를 그대로 잇는다.
- 다른 App에게 보내는 항목은 256바이트까지, 메시지 하나의 항목을 합쳐 4096바이트까지다. 노드까지 고른 목록의 정규식에는 `{`를 쓸 수 없다. 상대 App이 그 식을 돌리기 때문이다. 어기면 내거나 부를 때 `std::invalid_argument`가 난다. 구독의 `from`은 이 App에만 있으므로 이런 제한이 없다.
- App 이름과 노드 이름에는 `#`과 `:`을 쓸 수 없고 `/`로 시작할 수 없다: 그런 Context나 노드를 만들면 예외가 난다. 정규식 안에는 `/:`를 쓸 수 없다. 거기서 App이 끝나기 때문이다.
- 셸과 YAML에서 낱말 맨 앞의 `#`은 주석이 된다: 따옴표로 감싼다(`'#e2a643'`). 한 줄 YAML 목록에서는 `:`로 시작하는 것과 `,` `[` `]` `{` `}`가 든 것도 감싼다: `[pak:lidar_front, ":lidar_front"]`.
- `node.publish(topic, message, qos, to)`와 `services().call<Req, Res>(name, request, to)`는 중앙 서버 뒤의 App에도 닿는다: 프레임에 받는 쪽의 id가 실리고, 중앙 서버는 그 App 쪽으로만 넘긴다.

### 어느 App과 노드가 보냈나

App에는 이름과 id가 있다:

- `Context::name()`: `Options::name`이고 `network.name`과 같다. 하나만 정하면 다른 하나도 그 값이 되고, 둘 다 정하면 저마다 자기 값을 갖는다.
- `Context::id()`: Context를 만들 때 생기는 0이 아닌 64비트 값. 무작위이지만, 보안을 켜면 16자리 가운데 뒤의 8자리가 App의 공개키에서 나와 시작할 때마다 같다. 모든 토픽 프레임에 쓰는 `origin`이고 넘겨줄 때도 그대로이므로, 늘 처음 낸 App을 가리킨다.

모든 hello에 `name=`과 `id=`가 실린다. 0이 아닌 `id=`가 없는 hello는 거절한다.

- **구독 콜백, 서비스 처리 함수, 액션의 execute 안에서** `srf_engine::net::message_origin()`(`srf_engine/net/message_origin.hpp`)이 보낸 쪽을 `{id, name, node, node_class, node_id}`로 준다:
  - `id == 0` (`!remote()`): 이 App 안에서 냈거나 불렀다.
  - 중앙 서버를 거쳐 닿는 App의 이름도 안다(`__apps`). 한 번도 들은 적 없는 App이면 비어 있다.
  - `node`와 `node_class`: 토픽 메시지를 낸 노드와 namespace까지 붙은 C++ 클래스(`srf_mux::TwistMuxNode`, ROS 2 `plugin_name`의 모양). 이 App의 메시지든, 중앙 서버를 거쳐 온 것이든 같다. 서비스 처리 함수에서 `node`는 부른 노드이고(이 App의 것이든 다른 App의 것이든) `node_class`는 비어 있다. 액션의 execute에서 `node`는 goal을 보낸 노드다. 노드 없이 낸 메시지와 노드 없이 부른 호출에서는 둘 다 비어 있다.
  - `node_id`: 그 노드의 `Node::id()`. 노드가 없으면 0. 화면에는 `lidar_front#3f2a1c`로 보인다.
  - 콜백이 내는 것은 처리 중인 메시지를 보낸 쪽이 아니라 자기 App과 노드의 것이다.
  - 클래스는 생성자가 끝나야 안다. `App` 밖에서 만든 노드의 바탕 클래스가 생성자에서 내면, 다음에 `Node`로 낼 때까지(진단이 5초마다 낸다) 그 바탕 클래스로 나온다.
  - 서비스에서 보낸 쪽은, 중앙 서버를 거쳤어도 호출한 App이다.
- **붙어 있는 App들**: `peer_network()->peers()`가 저마다의 `{name, id, endpoint}`를 준다.

```cpp
node.subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& cmd) {
  const auto from = srf_engine::net::message_origin();
  if (from.remote() && from.name != "teleop_viz") return;  // only this App, or local nodes
  drive(cmd);
});
```

이름, id, 노드, 클래스는 보낸 쪽이 스스로 말하는 것이고, 토픽 이름처럼 네트워크의 모든 App이 읽을 수 있다. 화면에 보이기, 로그, 실수 막기에는 좋다. `clients`가 있는 App이 아니면 신원 확인은 아니다: 그런 App에서는 메시지의 App 이름이 열쇠로 증명한 이름이다. 노드와 클래스는 언제나 App이 말하는 대로일 뿐이다.

## 10. 서비스 · 액션 · 파라미터 (RPC)

서비스를 부르는 코드는 여기 것이든 원격이든 같다: `context.services().call<Req, Res>(name, request)`.

```mermaid
sequenceDiagram
  participant N as 노드 (PC)
  participant PA as PeerNetwork (PC)
  participant PB as PeerNetwork (로봇)
  participant S as 서비스 서버 (로봇)
  N->>PA: call("map_catalog/save_map", req)
  Note over PA: 여기에 server가 없다 → 원격으로
  Note over PA: __services로 이 이름을 알린 peer를 고른다<br/>(아직 알림이 오지 않은 peer도)
  PA->>PB: RpcRequest (request_id=42, 타입 이름, payload)
  PB->>PB: RPC 작업 큐 (많아야 256개, 넘치면 가장 오래된 요청을 버린다. CallbackGroup::Reentrant 서비스는 자기 큐가 따로 있다)
  PB->>S: 타입을 확인 → 여기서 부른다
  S-->>PB: 응답
  PB-->>PA: RpcResponse (request_id=42, status=ok)
  PA-->>N: 응답 (마지막 소식에서 rpc_timeout_sec 안에, 기본 5초)
```

- **타입 안전**: 요청과 응답의 타입 이름을 함께 보낸다. 받는 쪽 서비스의 타입과 다르면 `service request type mismatch` 오류를 돌려준다.
  응답 타입이 등록되지 않았으면: `service response type is not registered`.
- **제한 시간**: 소식 없이 `rpc_timeout_sec`(기본 5초). 큰 요청이나 답(`fragment_threshold` 초과)이 오는 중이거나 줄에 서 있으면, 중앙 서버 너머라도, 보내는 App이 기다리는 App에게 0.2초마다 알리고 시간을 다시 센다. 연결이 멎거나 끊기면 `rpc_timeout_sec` 뒤에 호출이 실패한다. `max_message_size`를 넘는 요청이나 답은 그 까닭으로 거절한다. LLM처럼 느린 서비스에는 늘린다(`srf service call … --timeout 60`).
  늦게 온 응답은 말없이 버린다. 요청을 보낸 연결이 아닌 다른 연결에서 온 응답도 버린다.
- **보안을 켜면 공개키를 아는 App만 부른다** (`servers`나 `network.apps`). 다른 App만 그 서비스를 주면 호출이 실패하고, 그 App의 이름과 무엇을 더할지를 알려 준다. 그 App에는 아무것도 보내지 않는다. 액션도 같다. 그런 App을 골라(`to`) 낸 토픽도 보내지 않고, 로그에 그렇다고 남긴다.
- **액션**: 같은 `ActionServer` / `ActionClient` API다. 네트워크에서는 `<action>/send_goal`, `<action>/cancel_goal` **서비스** +
  `<action>/_action/event` **이벤트 프레임**(feedback, result)으로 간다. 원격으로 가려면 액션 이름마다 codec(goal · feedback · result)을 등록해야 한다.
- **파라미터**: `<node>/get_parameters`, `set_parameters` 같은 표준 파라미터 서비스가 같은 길로 간다(웹 뷰어의 파라미터 패널).
- **누가 불렀나**: 요청에 부른 App의 id와 노드가 실리므로, 중앙 서버를 거쳐도 처리 함수의 `message_origin()`이 그 둘을 가리킨다.
- **무엇이 불렸나**: [서비스 이벤트](#서비스-이벤트).
- **중앙 서버를 거쳐 간다**: `__services`에는 App 자신의 서비스(hop 0) **더하기 다른 이웃들이 알린 모든 서비스**
  (hop + 1)가 주인 App의 id와 함께 들어 있다. 호출은 hop이 가장 적은 이웃으로 간다. hop 0이라고 말할 수 있는 것은 App 자신의 서비스와 구독뿐이고, hop이 0–8 밖인 줄은 무시한다. 그래서 바로 붙은 App은 늘 자기에게 가는 가장 가까운 길이다. 자기에게 없는 서비스의 요청을 받은 peer는
  새 request id로 주인 쪽에 넘기고, 응답을 부른 쪽에 맞춰 돌려준다. 그래서 `A ← B ← C`에서 C는 A의
  서비스를 부르고, A의 액션에 goal을 보내고, A의 파라미터를 정할 수 있다.
- **액션 이벤트**(feedback, result)도 토픽처럼 `origin · seq`를 싣고, 구독자에게만 가며, 같은 방법으로 넘기고 겹친 것을 버린다.
- **hop 한도**: `kMaxHops`(8)보다 먼 구독과 서비스는 알리지 않고, 요청도 8번 넘게 넘기지 않는다. 그래서
  알림이 자리 잡는 동안 고리에서 도는 것이 없다.
- 테스트: [`net_peer_relays_subscriptions_services_and_actions_through_a_middle_peer`](../tests/test_net.cpp) (줄 `A ← B ← C`)와
  [`net_peer_relay_ring_calls_service_once_and_late_subscriber_gets_latched`](../tests/test_net.cpp).

### 서비스 이벤트

서비스마다 자기에게 일어난 일을 `<service>/_service_event` 토픽으로 알린다(이름과 `event_type` 값은 ROS 2 service introspection의 것, 메시지 타입은 모든 서비스에 `srf_msgs/ServiceEvent` 하나). `srf bag`이 이것을 녹화한다. 액션의 goal과 취소도 서비스다: `<action>/send_goal/_service_event`.

| `event_type` | 내는 쪽 | 담는 것 |
|---|---|---|
| `REQUEST_RECEIVED` | 서버가 있는 App | 부른 App과 노드, 요청 |
| `RESPONSE_SENT` | 서버가 있는 App | 같은 `sequence_number`, 답, 또는 `ok` = false와 오류 |
| `RESPONSE_RECEIVED` | 부른 App. 아무 서버도 답하지 않았을 때(없거나 `rpc_timeout_sec`이 지났다) **만** | `ok` = false와 까닭. 요청은 담지 않는다 |

- **누가 들을 때만**: 그 토픽을 구독한 곳도, App 안에 녹화기도 없으면 만들지도 보내지도 않는다.
- **느린 청취자를 아무도 기다리지 않는다**: 듣는 App으로 가는 보내기 큐가 차 있으면, 처리 함수나 답을 세워 두지 않고 이벤트를 뺀다. 몇 개를 뺐는지는 연결마다 세고(`srf/apps`의 `links[].events_lost`), `srf bag`이 그 수를 녹화에 적는다.
- **토픽 목록에는 없다**(ROS 2도 `_`로 시작하는 이름은 숨긴다): 서비스마다 하나씩 있으니 이름으로 듣는다.
- `data`는 요청이나 답의 바이트이고 codec 이름이 `type`이다. 비어 있으면 까닭이 `contents`에 있다: `WITHHELD`(아래처럼 빼라고 했다), `UNKNOWN_TYPE`(codec이 없다), `NONE`(답이 없었다).
- **ROS 2와 다른 점**: ROS 2에서는 노드가 켜기 전에는(`configure_introspection`) 꺼져 있다. 여기서는 모든 서비스에 있고 내용도 담는다. 엔진이 모르는 (당신의) 서비스도 그렇다. `create_service`(또는 `ActionServer`의 생성자)에 `Metadata`라고 적은 것만 뺀다. 그러니 숨기는 것은 만드는 사람이 정한다.
- **누가 읽을 수 있나**: 다른 토픽처럼, 서버가 있는 App의 토픽을 구독할 수 있는 모든 App이다. 전에는 요청을 부른 쪽 · 서버 · 그 사이의 App만 보았다. 이벤트 토픽을 구독하면 다른 App도 본다. 그래서 **비밀번호, 열쇠, 사람이 친 글을 싣는 서비스는 만들 때 그렇다고 적어야 한다**:

```cpp
create_service<LoginRequest, LoginResponse>("login", handler, srf_engine::ServiceIntrospection::Metadata);
srf_engine::ActionServer<Goal, Feedback, Result> action(node, "sign_in", execute, {}, 1, srf_engine::ServiceIntrospection::Metadata);  // goal, feedback, result가 녹화에 남지 않는다
```

  액션의 `Metadata`는 goal을 서비스 이벤트에서, 내용 모두를 녹화에서 뺄 뿐이다. **네트워크에서 빼는 것이 아니다**: `<action>/_action/event`는 구독한 모든 App에 feedback과 result를 싣고 간다(부른 쪽도 그 길로 결과를 받는다).

  그런 서비스의 이벤트는 누가 언제 불렀고 실패했는지만 말한다. 요청도 답도 오류 글도 없다. 엔진은 `app/add_server`, `app/remove_server`, `app/move_server`와 모든 노드의 `get_parameters`, `set_parameters`, `set_parameters_atomically`를 이렇게 만든다(무엇이 바뀌었는지는 `parameter_events`에 있다).

## 11. 메시지 종류마다의 처리 한눈에

| 종류 | 누구에게 | 큐 | 잃을 수 있나? | 넘겨주나 | 늦게 온 쪽 |
|---|---|---|---|---|---|
| 토픽 KEEP_LAST (센서, 명령) | 구독한 peer | 토픽마다 depth, 넘치면 가장 오래된 것부터 | 예 (최신이 이긴다) | 예 (origin·seq로 저마다 한 번) | 받지 못한다 |
| 토픽 KEEP_ALL | 구독한 peer | 버리지 않는다. 차면 내는 쪽이 많아야 2초 기다린다 | 상대가 2초 넘게 막혀 있으면 | 예 | 받지 못한다 |
| latched 토픽 (지도, 모델, tf_static) | 구독한 peer | 노드마다 가장 새것 `depth`개 | 더 새것에만 밀린다 | 예 | **다시 보낸다** (depth개) |
| 서비스 요청/응답 | 그 서비스를 알린 가장 가까운 peer | 버리지 않는다 (2초 기다림) | 제한 시간 (5초) | 길을 찾아 (많아야 8 hop) | — |
| 액션 goal/취소 | 서비스와 같다 | | | 길을 찾아 | — |
| 액션 feedback/result | 구독한 peer | 기다리지 않는다: feedback은 줄이 차면, result는 그 두 배(8192개나 128 MB)가 차야 버린다. 상대가 떠나면 줄도 없어진다 | 상대가 느리면 | 예 (origin·seq로 저마다 한 번) | — |
| 제어 (`__hello` …) | 그 peer | 버리지 않는다 | | 아니오 | 다시 붙으면 다시 보낸다 |
| 큰 프레임 (`> fragment_threshold`) | | 큰 큐, 32 KiB 조각 | KEEP_LAST면 큰 것부터 버린다 (latched: 버리지 않고 바뀌기만) | 예 | |

## 12. 검사 — 무엇을 확인하고 버리나

| 검사 | 틀리면 |
|---|---|
| 프로토콜 버전 (hello) | 끊는다 + "상대 vX, 이쪽 vY — 같은 srf 버전으로 빌드하라" |
| hello/auth 전의 다른 프레임 | 끊는다 ("인증 전에 데이터를 보냈다" / "프로토콜 버전을 알리지 않았다") |
| 보안이 양쪽 다 켜졌거나 다 꺼졌나, `encrypt`가 같나, 이름과 열쇠가 목록에 있나, 양쪽이 열쇠를 증명하나 | 끊고, 까닭을 로그에 남긴다 |
| 암호화한 연결의 레코드마다 다음 번호로 열리나 | 끊는다 |
| 프레임 길이 ≤ 32 MiB (`kMaxFrame`), ready 전에는 ≤ 4 KiB. 토픽 길이가 프레임 안에 드나 | 그 연결을 버린다 (읽기 실패) |
| 압축 프레임 (type 9): `max_message_size`를 넘는 크기, 메시지와 맞지 않는 옵션, zstd checksum 틀림 | 경고와 함께 프레임을 버린다 (깨진 본문은 절대 전하지 않는다) |
| peer 토픽 헤더가 43바이트 이상인가 | 프레임을 버린다 |
| 이미 본 (origin, seq) · 내 origin | 프레임을 버린다 (`duplicates_dropped`) |
| kind에 codec이 있고 풀리나 | 프레임을 버린다 |
| 토픽 타입이 여기 것과 같나 | 처음 쓴 타입으로 정해지고, 다르면 예외 (이 App 안의 규칙과 같다) |
| 서비스 요청/응답 타입 | 오류 응답 |
| 조각의 차례 (offset) · 전체 길이 ≤ `max_message_size` | 그 조각 묶음을 버린다 (너무 길면 경고와 함께) |

## 13. 스레드와 끄는 차례

```mermaid
flowchart TB
  subgraph PeerNetwork
    ACC["accept 스레드<br/>(host를 정했을 때, 200 ms마다 본다)"]
    CON["connect 스레드<br/>(server마다 하나, 끊기면 1초 뒤 다시)"]
    ANN["announce 스레드<br/>(UDP 알림, 1초)"]
    RPC["RPC 작업 스레드<br/>(받은 서비스 요청을 차례로 처리한다.<br/>app/*에는 따로 하나)"]
    REAP["reaper<br/>(끊긴 peer의 스레드를 거둔다)"]
    subgraph peer마다
      RD["읽기 스레드<br/>프레임 읽기 → on_frame"]
      WR["쓰기 스레드<br/>pending → 작은 큐 → 조각 하나"]
    end
  end
  HOOK["publish hook (내는 스레드에서)<br/>인코딩 · 큐에 넣기 · 빠른 길로 바로 쓰기"] --> WR
```

- 받은 토픽은 **읽기 스레드에서** 이 App 안에 다시 낸다(구독 콜백은 노드의 strand로 간다 — [엔진 개념](README_KO.md)).
- **끄는 차례** (`shutdown`): publish/subscribe/서비스 hook을 뺀다 → 기다리는 RPC를 "PeerNetwork 종료"로 깨운다 → RPC 작업 스레드 → accept와 announce 스레드 →
  듣는 소켓을 닫는다 → 모든 peer를 `close` → connect 스레드 → 모든 스레드가 끝날 때까지 기다린다 → peer를 물리고 거둔다.

## 14. 조절하기 (PeerNetworkOptions)

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `name` | `"srf"` | 알림과 hello에 싣는 이름 (`srf app list`에 나온다). `#` 없이, `/`로 시작하지 않게 |
| `host` | `""` | 들을 주소. 비우면 들어오는 연결을 받지 않는다 (`"0.0.0.0"` = 모든 인터페이스) |
| `port` | `0` | 들을 포트. 0이면 빈 포트를 고른다 (`port()`로 확인) |
| `servers` | `[]` | 붙을 서버들, 저마다 공개 열쇠와 함께: `add_server(host, port, public_key)`, 또는 그냥 `"host:port"` |
| `receive_remap` | `{}` | 원격 토픽 이름 → 여기서의 이름 |
| `relay.enabled` | `false` | 이 App에 붙은 App들을 잇는다: 토픽, 구독, 서비스, 액션을 서로 넘겨준다. 끄면 바로 이어진 peer하고만 말한다. `srf app run router`와 `--peer-port`를 쓴 뷰어가 켠다 ([9절](#누가-누구와-말할-수-있나--relay)) |
| `relay.filter.apps` | `[]` | `relay.enabled`와 함께: 보내는 App이나 받는 App이 이 목록에 있을 때만 넘긴다 ([쓰는 법](#app--노드-고르기)). 두 거르기를 다 비우면 모두 |
| `relay.filter.servers`, `all_servers` | `[]`, `false` | 같은 것을 `servers`의 이 자리들, 또는 모든 자리에 있는 App으로 |
| `fallback` | 없음 | 이 App이 안 되면 여기 붙은 App들이 갈 곳 ([9절](#서버가-안-될-때--fallback)) |
| `rpc_timeout_sec` | `5.0` | 소식 없는 원격 서비스를 기다리는 시간. 큰 요청이나 답이 움직이는 동안은 세지 않는다 |
| `security` | 안 정함 (끔) | `true`: 모든 연결을 열쇠로 확인하고 `clients`만 붙는다. `false`: 누구나, 확인 없이. 아래의 열쇠와 목록도 쓰지 않는다. 안 정하면 끔이고, 보안 칸을 하나라도 적었으면 오류다 ([5절](#5-보안)) |
| `secret_key` | `""` | 이 App의 비밀 열쇠, `read_secret_key_file(path)`로 읽는다. `security`를 켜고 `clients`, `servers`, `apps` 가운데 하나라도 있으면 필요하다 ([5절](#열쇠-app마다-한-쌍)) |
| `clients` | `[]` | 누가 붙고 말할 수 있나, 처음 맞는 줄이 이긴다: `add_client("pc", public_key)`. `security: true`일 때 비우면 아무도 ([5절](#끝에서-끝까지-clients가-있는-app이-받아-주는-것)) |
| `encrypt` | `true` | `security`와 함께: 연결을 암호화한다. 양쪽이 같아야 한다 |
| `apps` | `[]` | 다른 App을 거쳐 닿는 App들의 공개 열쇠: `add_app("pak", public_key)` |
| `trust_known_apps` | `false` | 보고 명령하려고 붙는 App(뷰어, detector)용: 공개 열쇠를 아는 App(`servers`, `apps`)이면 `clients`에 없어도 토픽을 주고받는다. 끄면 그쪽 토픽은 그 App을 이름으로 짚은 구독에만 닿고, 이 App의 토픽은 `clients`에만 간다. 이 App을 부르려면 늘 `clients`에 있어야 한다 |
| `compression_level` | `1` (0 = 끔) | 연결에서 토픽 본문과 서비스 요청/답마다의 무손실 압축, zstd 단계 ([6.2b](#62b-압축한-peer-토픽-type-9)). 한쪽이라도 0이면 양쪽 방향 모두 압축하지 않는다 |
| `compression_min_size` | `1024` | 이보다 작은(바이트) 토픽, 요청, 답의 본문은 압축하지 않는다 |
| `fragment_threshold` | `128 * 1024` | 이보다 큰 프레임은 32 KiB 조각으로 나눈다. `0` = 프레임 하나에 들지 않는 것만 |
| `max_message_size` | 256 MiB | 보내거나 받는 가장 큰 메시지, 압축 전 크기. 더 크면 보내지 않고 로그와 `diagnostics`의 `network/lost`에 오류를 남긴다 |
| `socket_send_buffer` | `0` (OS 기본) | 커널 보내기 버퍼 (예: `128 * 1024`. 나누기와 함께 켠다) |
| `clock_warn_sec` | `0.05` | 다른 App의 시계가 이만큼(초) 넘게 어긋나면 알린다 ([clock-sync.md](clock-sync_KO.md)) |
| `announce` | `true` | 1초마다 UDP 알림 |
| `discovery_port` | `9099` | 알림 포트 |

## 15. 진단과 문제 풀기

| 증상 | 볼 것 |
|---|---|
| 로봇이 보이지 않는다 | `srf app list` — 알림이 오나? broadcast는 서브넷을 넘지 못한다 → `--server host:port`로 주소를 바로 준다 |
| "프로토콜 버전이 다르다" | 양쪽을 같은 srf 커밋으로 빌드한다 |
| "… 은 network.clients 에 없는 이름이다" | 이 App에: 메시지에 나온 공개 열쇠를 그 컴퓨터에서 확인한 뒤 줄을 더한다 |
| "… 의 키가 network.clients 의 N 째 줄과 다르다" | 이름이 맞는 첫 줄의 열쇠가 다르다: 고치거나, 정확한 이름을 넓은 식보다 위로 옮긴다 |
| "이 App 을 받지 않고 끊었다" | 상대 App의 목록에 이 App이 없다: 까닭은 그쪽 로그에 있다 |
| "서버 … 의 public_key 가 그 서버의 것과 다르다" | 그 주소에 다른 App이 있거나, 열쇠 파일이 새것이거나, 가짜다. 거기서 `srf key show`와 견준다 |
| "상대는 보안이 켜져 있는데 이쪽은 꺼져 있다", 또는 그 반대 | 양쪽의 `network.security`를 같게. `srf` 명령과 뷰어에는 `--secret-key-file`과 `--server-public-key`를 준다 |
| "보안이 켜져 있고 clients 가 비어 아무도 붙을 수 없다" | App들을 `network.clients`에 적거나 `network.security: false` |
| "암호화 설정이 다르다" | 양쪽의 `network.encrypt`를 같게 |
| "이쪽은 그 App 의 공개키를 모른다" / "… 의 공개키를 모른다: … 를 부르지 않았다", 또는 그 App의 토픽이 오지 않는다 | 바로 붙을 때는 `--server-public-key` / `servers`, 다른 App 뒤에 있으면 `network.apps` |
| 토픽이 오지 않는다 | `srf topic info -v <topic>`: 누가 내고, 누가 구독하고, QoS는 무엇이고, 구독자가 무엇을 버렸나. `srf topic list --server …`에 있나? 내 프로세스가 **구독**하나? 사용자 타입이면 양쪽에서 `register_topic_type`을 불렀나(같은 kind)? 로그에 "토픽 코덱이 없어" 경고가 있나 |
| 시각이 옛날이나 미래로 보이고, PC 둘 사이의 TF가 실패한다 | 시계가 다르다: 뷰어 Apps 화면의 `시계`와 [clock-sync.md](clock-sync_KO.md)를 본다 |
| 바로 붙으면 되는데 중앙 서버를 거치면 안 된다 | 그 App의 `relay` (`srf app info <app>`) |
| 서비스 제한 시간 초과 | 이어진 App들이 서버가 있는 프로세스까지 닿나(`srf app graph`가 연결을 보여 준다)? 느린 서비스면 `rpc_timeout_sec` / `--timeout` |
| 뷰어가 여럿이면 로봇 Wi-Fi가 가득 찬다 | 바로 붙은 구독자마다 한 벌씩 받는다. 로봇에는 유선 App 하나만 붙이고 뷰어는 거기에 붙인다 ([9절](#구독도-퍼진다--로봇은-한-번만-보낸다)) |
| 명령이 느리다 (카메라와 함께) | `fragment_threshold`를 껐나(`0`)? Linux가 아니면 `socket_send_buffer`도 정한다 |
| "보내기 큐가 가득 차 KEEP_ALL 프레임을 버린다" | 상대가 2초 넘게 받지 못했다 — 연결과 상대의 CPU를 본다 |
| 고리 모양에서 오가는 양이 많다 | 정상이다: 같은 메시지가 여러 길로 와서 버려진다(`duplicates_dropped`). 줄이려면 별 모양으로 잇는다 |
| 무엇이 흐르는지 보고 싶다 | `SRF_PEER_DEBUG=1` (구독 목록을 로그로), `srf topic hz/echo`, `srf bag record -a` |
| 어떤 App이 켜져 있고 어떻게 이어져 있나 | `srf app list`, `srf app graph`. App마다 2초마다 `srf/apps` 토픽에 자기를 알린다(이름, id, rtt · 속도 · 큐 크기가 붙은 연결). 내고 구독하는 토픽과 서비스까지의 전체 정보는 `srf/apps/<id>` 서비스에서 온다 |

## 16. ROS 2 (DDS)와 견주기

| | SRF PeerNetwork | ROS 2 (DDS) |
|---|---|---|
| 설정 | 주소 하나 (`host` / `servers`) | DDS 제품, domain ID, QoS XML, multicast 네트워크 설정 |
| 찾기 | UDP 알림 + 주소 바로 주기 | SPDP/SEDP multicast (막힌 네트워크가 있다) |
| 전송 | TCP 연결 하나에 모두 | UDP (RTPS) + 다시 보내기, 토픽마다 endpoint |
| 아무도 구독하지 않을 때 | 직렬화도 하지 않는다 | 내는 쪽이 그래도 직렬화한다 |
| QoS 전하기 | 프레임마다 depth · latch · lifespan · deadline | endpoint 맞추기 (어긋나면 말없이 데이터가 없다) |
| 여러 장치로 퍼지기 | 넘겨주기 + (origin, seq)로 한 번만 | 모든 참가자가 서로 바로 붙는다 (연결 N²개) |
| 버전이 다를 때 | 붙자마자 분명한 오류 | 말없이 안 된다 |
| 접근 제한 | 기본은 꺼짐. 켜면 App마다 열쇠 한 쌍과 붙을 수 있는 목록, 끝에서 끝까지 확인 | SROS2 (인증서, 권한 XML) |
| 암호화 | 보안을 켜면, 바로 이어진 둘 사이 | SROS2로 된다 |

같은 컴퓨터의 같은 컨테이너(Mac의 Docker, ROS 2 Lyrical, 2026-11-28)에서 잰 프로세스 사이 왕복(64 B)은 **SRF 55 µs, ROS 2 226 µs**이고, 잃지 않고 보낸 양(1 KiB)은
**0.90 M msg/s, 0.002 M msg/s**다.

## 17. 한계

- **`security: false`면 암호화가 없다**. 또 중앙 서버는 넘겨주는 것을 읽을 수 있고 이미지와 point cloud를 바꿀 수 있다([5절](#5-보안)).
- **메시지 하나 ≤ `max_message_size`** (압축 전 256 MiB). 통째로 내면 네트워크가 나누고 붙인다. 길 위의 App은 latched 메시지를 압축한 채로 갖고 있다(삼각형 4.8 M개 지도: 34 MB). 보내지 못한 것은 센다: graph의 연결마다 `lost`, 그리고 `diagnostics`의 `network/lost`(늘었으면 WARN).
- **메시지 안의 문자열**은 `u16 길이 + 바이트`다. 65535바이트부터는 `u16 0xFFFF + u32 길이 + 바이트`(`rpc_codec.hpp`). 이 형식 전에 빌드한 peer는 그렇게 긴 문자열을 읽지 못한다.
- **IPv4로 듣는다** (듣는 소켓은 AF_INET). 붙는 쪽은 `getaddrinfo`로 IPv6 주소에도 닿을 수 있다.
- **알림은 broadcast다** — 같은 서브넷에서만 보인다. 다른 네트워크면 주소를 바로 준다.
- 구독, 서비스, 넘겨주는 요청은 **많아야 8 hop** (`kMaxHops`).
- **연결 모양을 저절로 정하지 않는다** — App은 시킨 곳에 붙는다(`servers`. `--server auto`는 App 을 스스로 고른다). 느린 연결에 토픽마다 한 벌만 흐르게 하는 것은 App을 어떻게 잇느냐에 달렸다([9절](#구독도-퍼진다--로봇은-한-번만-보낸다)).
- **중앙 서버의 목록에 있는 App은 다른 App들로 가는 길이라고 나설 수 있다.** 지나가는 것을 지어내거나 바꾸지는 못하지만(이미지와 point cloud는 빼고), 읽거나 사라지게 할 수는 있다. 바로 붙은 App에는 늘 바로 간다. 그 연결이 3초 동안 조용하고 다른 길이 있을 때만 예외다.
- **중앙 서버 뒤에서 모르게 끊긴 연결**: 중앙 서버가 옛 연결이 죽은 것을 보기 전에(1–2초) 구독자가 다시 붙으면, 그 사이에 낸 latched 값이 다음 값이 나올 때까지 닿지 않을 수 있다. 두 중앙 서버 사이가 끊기고 길이가 같은 다른 길이 이어받을 때도 같다: 내는 쪽에는 달라진 것이 보이지 않는다.
- **이름은 남는다**: App은 들은 App 가운데 마지막 4096개의 이름을 다시 시작할 때까지 기억한다(시작할 때마다 하나로 센다). 그 뒤의 App은 id만 나온다.
- **겹친 것을 알아보는 창은 4096** — 한 origin의 번호가 4096개 나아갈 때까지 돌아오지 않은 아주 늦은 벌은 다시 받을 수 있다(실제 고리의 지연으로는 일어나지 않는다).

---

관련: [엔진 개념 (토픽, QoS, 실행 방식)](README_KO.md) · [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md) · [녹화와 재생](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md) ·
[웹 뷰어 (브라우저 프레임)](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web_KO.md) · [ROS 2 다리](https://github.com/dooboostore-robotics/ros2-bridge-srf/blob/main/README.md)

소스: [`include/srf_engine/net/`](../include/srf_engine/net/) · [`src/net/`](../src/net/) · 테스트 [`tests/test_net.cpp`](../tests/test_net.cpp)
