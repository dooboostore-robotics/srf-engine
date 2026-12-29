[English](README.md) · 한국어

# srf-engine — SRF 핵심 라이브러리

**작은 부품들이 서로 말을 건다.** SRF의 C++20 핵심이다. 노드, 토픽, 타이머, 서비스, 액션, 파라미터를 ROS 2와 같은 이름으로, 정적 라이브러리 하나에 담았다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-engine).

```mermaid
flowchart LR
    P["노드 A<br/>publish"] --> T["토픽<br/>메시지 하나를<br/>같이 본다<br/>(복사 없음)"]
    T --> Q["노드 B 의 줄<br/>한 번에<br/>callback 하나"]
    Q --> W["워커 스레드<br/>모든 노드가<br/>같이 쓴다"]
    C["timer"] --> Q
    W --> B["노드 B 의<br/>callback"]
    T --> N["PeerNetwork<br/>구독한 앱"]
```

| 프로그램 하나든 여럿이든 | 노드 안에 잠금이 없다 | 깔 것이 적다 |
|---|---|---|
| 한 프로그램 안의 노드는 메시지를 복사 없이 같이 본다. 같은 토픽이 네트워크로 다른 프로그램, 다른 기기에도 간다. | 한 노드의 콜백은 한 번에 하나씩 돈다. 그래서 멤버 변수에 mutex가 필요 없다. | 표준 라이브러리와 zlib, zstd, libsodium이면 된다. ROS도 코드 생성기도 깔지 않는다. |

## 해 보기: 노드 둘

한 노드가 1초에 열 번 인사하고, 다른 노드가 듣는다:

```text
heard: hello 0
heard: hello 1
heard: hello 2
```

```cpp
#include <cstdio>
#include <thread>
#include "srf_engine/node.hpp"

int main() {
  using srf_engine::msgs::String;
  int count = 0;
  srf_engine::Context context;
  srf_engine::Node listener(context, "listener"), talker(context, "talker");
  listener.subscribe<String>("chatter", [](const String& message) {
    std::printf("heard: %s\n", message.data.c_str());
  });
  talker.create_timer(0.1, [&] {
    talker.publish("chatter", String{"hello " + std::to_string(count++)});
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
}
```

[내 프로젝트에서 쓰기](#6-내-프로젝트에서-쓰기)의 `CMakeLists.txt`로 빌드한다. Ctrl-C로 끄는 프로그램은 [첫 노드](#첫-노드)에 있다.

## 무엇이 들어 있나

[SRF (Simple Robot Framework)](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md)의 핵심이다: 노드, QoS가 붙은 토픽, executor와 노드별 strand, timer, 파라미터, 서비스, 액션, URDF, 메시지, 로깅, 진단(노드마다 자기 상태를 냄), 프로세스와 머신을 잇는 PeerNetwork, 그리고 내장 노드(diagnostic aggregator). 정적 라이브러리 하나 `srf_engine`(CMake target `srf_engine::srf_engine`)이며, C++20으로 작성했다. **C++ 표준 라이브러리와 zlib, zstd, libsodium만** 쓴다(앱 사이의 토픽은 zstd로, 브라우저로 가는 depth 이미지는 zlib으로 압축, 키 확인과 암호화는 libsodium). TF([srf-tf](https://github.com/dooboostore-robotics/srf-tf)), odometry와 EKF([srf-localization](https://github.com/dooboostore-robotics/srf-localization)), 하드웨어 제어([srf-control](https://github.com/dooboostore-robotics/srf-control)), 내비게이션([srf-nav](https://github.com/dooboostore-robotics/srf-nav)), 팔 경로 계획([srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)), 뷰어, 시뮬레이터, `srf` 명령, ROS 2 브리지, 하드웨어 드라이버는 [각자의 저장소](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리)에 있고 이 라이브러리 위에 만들어진다.

## 흐름

부분, 스레드, 메시지 하나가 가는 길: [architecture](docs/architecture_KO.md). 모든 메시지 타입: [messages](docs/messages_KO.md). ROS 2와 견준 속도: [Peer 네트워킹 §16](docs/peer-network_KO.md#16-ros-2-dds와-견주기).

## 시작하기

블록을 순서대로 복사해 실행한다. 모든 블록은 macOS와 새로 설치한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 확인했다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib, zstd, libsodium — 이것뿐이다.

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 CMake 설치용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

macOS에서 Apple Clang 21 (Xcode 27) + CMake 3.28, Ubuntu 24.04에서 GCC 13 + CMake 3.28, Ubuntu 26.04에서 GCC 15 + CMake 4.2로 테스트했다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git && cd srf-engine
```

### 3. 설정

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

엔진은 C++ 표준 라이브러리와 zlib, zstd, libsodium 외에는 아무것에도 의존하지 않으므로 다운로드하는 것이 없다. libsodium은 `.a`가 있으면 정적으로 링크하므로 앱을 돌리는 기계에는 설치할 것이 없다(엔진을 품은 공유 라이브러리를 만들 때는 `-DSODIUM_LIBRARY=<libsodium.so 경로>`). OpenCL은 있으면 쓴다: CMake가 찾으면 GPU 장치 고르기 `srf_engine/compute/opencl_device.hpp`(cuda → gpu → mps)가 들어가고 `SRF_ENGINE_HAS_OPENCL`이 정의된다. 엔진이 최상위 프로젝트이므로 테스트(`SRF_BUILD_TESTS`)가 켜진다. 빌드를 더 빠르게 하려면 `-G Ninja`를 추가한다(`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1`이 보이면 성공이다(`srf_engine_tests`는 200개가 넘는 케이스를 실행한다: 토픽, QoS, strand, timer, 파라미터, 서비스, 액션, 네트워킹).

### 6. 내 프로젝트에서 쓰기

CMake의 FetchContent를 쓰면 직접 clone할 필요가 없다. 아래 [첫 노드](#첫-노드)를 `main.cpp`로 쓰는 완전한 `CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_engine)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_engine::srf_engine)
```

또는 git submodule로 추가한다([srf-examples](https://github.com/dooboostore-robotics/srf-examples)가 이 방식이다 — 모든 srf 라이브러리가 `libs/` 아래에 있다):

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
```

```cmake
add_subdirectory(libs/srf-engine)
target_link_libraries(my_robot PRIVATE srf_engine::srf_engine)
```

다른 srf 라이브러리보다 엔진을 먼저 추가한다. 다른 라이브러리들은 자기 것을 따로 받아오지 않고 이미 있는 `srf_engine::srf_engine`을 사용한다. `GIT_TAG main`은 최신 커밋을 따라간다. 빌드를 재현 가능하게 하려면 커밋 해시로 고정한다.

### 7. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake가 너무 오래됐다(Ubuntu 22.04에는 3.22가 들어 있다). [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새 버전을 설치한다.
- **`Could NOT find ZLIB`** — `zlib1g-dev`를 설치한다(Ubuntu). macOS에서는 zlib이 Command Line Tools에 들어 있다. macOS를 업데이트한 뒤라면 `xcode-select --install`을 다시 실행한다.
- **`Could not find ZSTD_LIBRARY`** (또는 `ZSTD_INCLUDE_DIR`) — `libzstd-dev`(Ubuntu) / `zstd`(`brew install zstd`)를 설치한다.
- **`Could not find SODIUM_LIBRARY`** (또는 `SODIUM_INCLUDE_DIR`) — `libsodium-dev`(Ubuntu) / `libsodium`(`brew install libsodium`)을 설치한다.
- **`No CMAKE_CXX_COMPILER could be found`** — 컴파일러가 없다: `build-essential`(Ubuntu) 또는 Command Line Tools(macOS)를 설치한다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 빌드 디렉터리가 이전 설정을 캐시하고 있다. 새 디렉터리로 설정하거나(`cmake -S . -B build2 …`) `build/`를 지운다.
- **경쟁 상태(race) 검출** — ThreadSanitizer / AddressSanitizer 빌드는 [테스트](#테스트)를 본다.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile generator에서 숫자 없는 `-j`는 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4`로 적혀 있다. 코어와 RAM이 더 많다면(작업당 약 1 GB) 숫자를 올리거나, 알아서 적당한 수를 고르는 `-G Ninja`로 설정한다.

## 첫 노드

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
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}  // destroying app cleans up timers, subscriptions and the network
```

### 구독 · 서비스 · TF (srf-tf)

```cpp
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

// in a node
subscribe<srf_engine::msgs::LaserScan>("scan", [this](const auto& scan) { on_scan(scan); }, srf_engine::QOS_SENSOR_DATA);

create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
    "enable", [](const auto& request) { return srf_engine::msgs::SetBoolResponse{request.data, "ok"}; });

srf_tf::Buffer buffer;
srf_tf::TransformListener listener(buffer, *this);
const auto map_to_scan = buffer.lookup_transform("map", "base_scan");
```

### 로깅

```cpp
logger().info("goal reached x=%.2f", x);
logger().warn_throttle(1.0, "battery low: %.1fV", v);   // at most once per second from this call site
logger().info_once("controller ready");                 // only the first time
```

로그는 콘솔(별도 스레드가 출력하므로 제어 루프가 막히지 않는다)과 `rosout` 토픽 양쪽으로 가며, file:line이 함께 기록된다. 토픽이기 때문에 기록(record)도 되고 원격에서 볼 수도 있다(`srf topic echo rosout` — [srf 명령](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli_KO.md) 참고). 노드 바깥(executor, timer, 네트워크, TF)에서 나오는 메시지도 `srf_engine::system_log(level, "srf.net", ...)`로 같은 형식을 쓴다.

## 실행 모델

```
Node A strand: [a1, a2, a3] ─┐
Node B strand: [b1]         ─┼─▶ Executor shared queue ─▶ N worker threads
Node C strand: [c1, c2]     ─┘
```

- 모든 callback은 `Executor` 워커 풀 하나에서 돈다(`Context::Options::executor_threads`, 0이면 인라인). timer, 액션 서버, 네트워크, 콘솔은 자기 스레드가 있다([목록](docs/architecture_KO.md#스레드)).
- 각 노드는 **직렬 strand**(`Strand`)를 하나씩 가진다. 스레드가 아니라 큐 하나와 플래그 하나일 뿐이다. 공유 큐에는 노드마다 한 번에 작업 하나만 올라가므로:
  - 한 노드 안의 subscription callback과 timer callback은 **절대 동시에 실행되지 않는다** → 노드 멤버에 lock이 필요 없다.
  - 서로 다른 노드는 같은 풀에서 **병렬로** 실행된다.
  - 대기 중인 작업은 strand에 머물며 워커 스레드를 차지하지 않는다.
- 병렬 실행이 필요한 callback만 `CallbackGroup::Reentrant`로 strand를 우회한다. `TransformListener`가 이렇게 한다(그래서 callback 안의 `lookup_transform(timeout)`이 자기 자신의 TF 업데이트를 기다리며 막히지 않는다).
- 인라인 모드: callback 안에서 자기 노드로 publish해도 재진입하지 않고, 현재 callback이 끝난 직후에 실행된다.
- 서비스 handler와 액션 실행은 strand 밖(호출한 스레드 / 액션 워커)에서 돌아간다. callback과 같은 멤버를 건드린다면 lock이 필요하다. 다른 App에서 온 호출은 그 App의 모든 서비스가 한 줄로 차례로 처리한다. `create_service(name, handler, CallbackGroup::Reentrant)`로 만든 서비스는 자기 줄이 따로 있어, 다른 서비스가 오래 걸려도 바로 답한다(비상 정지).

## 토픽과 QoS

| 프로파일 | History | 용도 |
|---|---|---|
| `QOS_DEFAULT` | 최근 10개 | 일반 토픽 |
| `QOS_SENSOR_DATA` | 최근 5개 | 센서. 느린 subscriber는 오래된 값을 건너뜀 |
| `QOS_COMMAND` | 최근 1개 | 최신 값만 중요한 경우 |
| `QOS_CMD_VEL` | 최근 1개 | 속도 명령: 최신만, 0.3초 넘게 늦은 것은 버린다 |
| `QOS_LATCHED` | 마지막 1개 기억 | 지도, 로봇 모델처럼 늦게 구독한 쪽도 받아야 하는 값 |
| `QOS_TF` / `QOS_TF_STATIC` | 최근 100개 / 마지막 100개 기억 | 좌표 변환 |
| `QOS_PARAMETER_EVENTS` | 최근 1000개 | 파라미터 변경 이벤트 |
| `QOS_DIAGNOSTICS` | 최근 1000개 | 모든 노드의 진단 |
| `QOS_KEEP_ALL` | 버리지 않음 | 잃어버리면 안 되는 이벤트(액션 상태와 결과) |

- 토픽의 타입은 처음 사용한 타입으로 고정된다. 다른 타입으로 publish하거나 subscribe하면 예외가 발생한다.
- 자주 publish하는 토픽은 `create_publisher<T>(topic, qos)` 핸들을 써서 publish할 때마다 이름을 찾는 비용을 피한다.
- **시간 제한** (ROS 2 의 `lifespan` · `deadline`, 기본은 꺼짐): `qos.lifespan = 0.3` 은 0.3 초보다 묵은 메시지를 버리고(시계가 다른 PC 사이에서도), `qos.deadline = 0.2` 는 0.2 초 동안 안 오면 알려 준다([자세히](docs/README_KO.md#lifespan과-deadline)).
- **이름 바꾸기 (remapping)** (ROS 2 의 `from:=to`): `options.remappings = {{"scan", "scan_front"}, {"cmd_vel", "cmd_vel_nav", "controller_server"}};` 로 모든 노드 또는 한 노드의 토픽 · 서비스 · 액션 이름을 코드를 고치지 않고 바꾼다. 처음 맞는 규칙 하나를 한 번만 쓴다([자세히](docs/README_KO.md#이름-바꾸기-remapping)).
- **스위치**: 노드의 모든 토픽은 도는 중에 그 노드의 bool 파라미터로 껐다 켤 수 있다(`enable_scan`, `publish_tf`)([자세히](docs/README_KO.md#토픽-끄고-켜기)).

## 여러 프로세스 · 여러 머신 (PeerNetwork)

`host`(listen할 주소)와 `servers`(연결할 peer)만 주면 프로세스끼리 TCP로 토픽, 서비스, 액션, 파라미터를 주고받는다. 둘 다 비워 두면 네트워크 없이 로컬에서만 동작한다.

```cpp
srf_engine::net::PeerNetworkOptions network;
network.name = "robot";
network.host = "0.0.0.0";            // listen on 9100
network.port = 9100;
network.add_server("192.168.0.12", 9100);
// Security is off by default: anyone on the network may attach. With keys, only listed Apps
network.receive_remap["cmd_vel"] = "cmd_vel_teleop";   // receive remote cmd_vel under another name

srf_engine::App app(create_nodes, network);
```

앱은 직접 붙을 수도 있고 중앙 서버(중계를 켠 앱, `relay: true`)를 거칠 수도 있다. 중앙 서버를 두면 로봇은 한 번만 보내고, 서버가 보는 앱들에 나눠 준다:

```mermaid
flowchart LR
  subgraph direct["직접 붙기: 보는 앱마다 한 벌씩 보낸다"]
    direction LR
    R1["로봇"] -->|"scan"| V1["노트북"]
    R1 -->|"scan"| V2["태블릿"]
  end
  subgraph hub["중앙 서버 거치기: 로봇은 한 번만 보낸다"]
    direction LR
    R2["로봇"] -->|"scan 한 번"| H["중앙 서버<br/>relay: true"]
    H -->|"scan"| V3["노트북"]
    H -->|"scan"| V4["태블릿"]
  end
  direct ~~~ hub
```

- **peer가 구독하는 토픽만** 보낸다. 보는 쪽이 없으면 직렬화조차 하지 않는다.
- **토픽과 서비스의 요청 · 응답은 가는 길에 손실 없이 압축된다**(zstd. 점 구름과 압축 안 된 영상은 먼저 재배열해서 절반쯤으로 줄어든다). 받는 쪽은 원본 바이트 그대로 받는다. `network.compression_level = 0`이면 끈다([방법과 드는 시간](docs/peer-network_KO.md#62b-압축한-peer-토픽-type-9)).
- **QoS도 함께 전달된다.** 각 프레임에 publisher의 history depth, latch 플래그, lifespan, deadline과 보낸 시각이 실려 있고, 받는 쪽은 같은 설정으로 다시 낸다.
- **송신 큐는 토픽마다 publisher의 depth만큼만 메시지를 담는다.** 명령은 최신 것 하나만 보내고, 여러 publisher가 쓰는 `tf`에서는 한 publisher가 다른 publisher의 값을 덮어쓰는 일이 없다.
- latched 토픽은 depth만큼 기억해 두었다가 **나중에 합류한 peer에게 다시 보낸다**(모든 publisher의 static transform 전부).
- 서비스가 로컬에 없으면 호출을 원격 peer로 넘기고 응답은 `request_id`로 짝을 맞춘다(기본 타임아웃 5초). 액션과 파라미터 서비스도 같은 연결을 쓴다.
- **버전 확인**: 연결 직후 프로토콜 버전을 교환하고, 맞지 않으면 "peer v1, local v2 — build both with the same srf version" 같은 명확한 메시지와 함께 연결을 끊는다(조용히 잘못 해석하는 일이 없다).
- **보안(기본 끔: 같은 네트워크의 누구나 붙는다)**: 양쪽에 `network.security: true`를 적으면 켜진다. 켜면 ssh처럼 앱마다 열쇠 한 쌍을 만들고(`srf key new`), 받는 앱이 붙어도 되는 앱의 이름과 공개키를 적는다(`network.clients`, 비면 아무도 못 붙는다). 그러면 그 앱들의 것만 처리하고(토픽 · 구독 · 서비스 · 액션 · 파라미터, 다른 앱을 거쳐 와도) 연결을 암호화한다. 한 줄을 지우면 그 앱만 못 붙는다. 보안 칸(`secret_key_file`, `clients` 등)을 하나라도 적고(비어도) `security` 줄이 없으면 앱이 시작하지 않는다. [켜는 차례](docs/peer-network_KO.md#5-보안). 중앙 서버는 넘기는 내용을 볼 수 있고, 카메라 영상과 점 구름의 내용을 바꿀 수 있다([peer-network.md §5](docs/peer-network_KO.md#5-보안)).
- **플릿 전체 flooding**(`relay = true`, 기본은 끔): 받은 토픽을 구독한 앱 쪽으로 중계한다(체인, 스타 토폴로지). 두 길로 닿는 앱에게는 가까운 길 하나로만 보내고, 루프로 연결되어 있어도(A–B–C–A) **각 메시지는 정확히 한 번만 도착한다**. 서비스, 액션, 파라미터도 중앙 서버를 거쳐 간다(8 홉까지)([peer-network.md §9](docs/peer-network_KO.md#9-무리-전체로-퍼지기--넘겨주기와-고리-막기)).
- **허브 하나에 로봇 여러 대**: 중앙 서버의 app.yaml에 `relay: {enabled: true, filter: {apps: [viz]}}`라고 적으면 목록의 앱이 보내거나 받는 것만 넘긴다. 한 로봇의 `cmd_vel`이 다른 로봇을 몰지 않는다. `srf app run router --relay-filter viz`는 그런 앱만 따로 띄운다. 앱을 고르는 글은 토픽 · 서비스 · 액션 어디서나 같다: 이름 · `이름#id` · `/regex/`의 목록이고, regex는 앱 이름 **전체**에 맞아야 한다(`"/robot.*/"`, 일부만 맞추려면 `"/.*viz.*/"`). 구독은 앱의 노드 하나만도 고른다: `pak:lidar_front` ([모든 꼴](docs/peer-network_KO.md#app--노드-고르기)). 이 필터는 길을 고르는 것이지 보안이 아니다. 이름은 앱이 스스로 붙인다.
- **허브가 죽거나 느려지면**: app.yaml의 서버는 이름이 있고, 소식이 없거나 느릴 때 대신 맡을 서버들(`fallback`)을 적을 수 있다. 허브가 자기 로봇들에게 갈 곳을 주소와 열쇠까지 알려 줄 수도 있어서, 로봇은 그 허브 하나만 알면 된다([자세히](docs/peer-network_KO.md#서버가-안-될-때--fallback)).
- **자동 탐색**: listen 중인 앱은 매초 UDP 9099로 자기 이름과 포트를 알린다(`announce = false`로 끔). `srf app list`가 그 앱들과 그 너머의 앱을 보여 주고, `--server auto`는 하나만 찾은 App 에 붙는다.
- **큰 메시지와 명령**: 지도 · 면 · 영상은 통째로 한 번 낸다. `fragment_threshold`(128 KiB) 를 넘으면 통신층이 64 KiB 조각으로 나눠 그 사이에 명령을 보내고, 다 합친 뒤 콜백을 한 번 부른다. 4 MB/s 링크에서 16 MB 메시지를 보내는 동안 `cmd_vel` 이 1.8 초 대신 64 ms 만에 온다(가운데 값). `max_message_size`(256 MiB) 를 넘는 메시지는 보내지 않고 로그에 오류를 적는다.
- 직접 만든 메시지 타입을 네트워크로 보내고 기록하려면 `srf_engine::net::register_topic_type<T>(kind, encode, decode)`로 한 번 등록한다([예제](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md#내가-만든-메시지-타입-녹화하기)).

**peer가 서로를 찾고, 연결하고, 검증하고, 보내고, flooding하는 방식** — 바이트 단위 메시지 구성까지 다이어그램과 함께: [**peer 네트워킹 문서**](docs/peer-network_KO.md).

## 지도 마커 · 구역 (map_marker)

ROS 2에서 "지도의 어디에 무엇이 있는가"는 RViz Marker(그리기 전용), Nav2 costmap filter(keepout/speed 마스크 이미지), collision_monitor(다각형), waypoint(YAML)에 흩어져 있다. SRF는 이것을 **노드 하나와 메시지 하나**(`srf_msgs/MapMarkers`)로 모은다. 메시지는 이 라이브러리에 있고, `map_marker` 노드와 아래 헬퍼는 [srf-map](https://github.com/dooboostore-robotics/srf-map)에 있다.

- **마커**: 이름이 붙은 3D pose + 크기(작업 위치, 수거함 앞, 접근 pose, 검출된 물체 …)
- **구역**: `polygon`(다각기둥, 높이를 주지 않으면 2D) · `box`(방향이 있는 3D 박스) · `sphere`
- **자유 형식 정보**: `properties` key-value 쌍(예: `speed_limit=0.15`, `category=can`, `capacity=5`). 엔진이 이해하는 구역 kind는 `keepout`(costmap `keepout_filter`가 막음)과 `speed`(`speed_filter`가 `speed_limit`을 publish하고 controller가 따름)이다
- **토픽으로 전달**: `map_markers`(latched — 늦게 합류한 쪽도 현재 목록을 받는다. 네트워크, bag, 웹 어디서나 마찬가지)
- **읽기 · 생성 · 수정 · 삭제**: 토픽(읽기)과 `map_marker/upsert`(생성/수정, 같은 이름이면 수정), `remove`, `set`, `clear` 서비스 — 실행 중에 어떤 노드든 호출할 수 있다. 마커는 `lifetime`(초)이 지나면 사라지고, `persistent=false` 마커는 저장되지 않는다(검출 결과 같은 일시적인 마커)
- **지도에 묶임**: `maps/<map>/markers.yaml` — `map_catalog`가 지도를 불러올 때 마커도 함께 불러오고, 지도와 함께 저장하며, 지도를 내리거나 삭제하면 마커도 지운다. 지도를 불러온 뒤 수정한 내용은 **그 지도 폴더에 바로 저장된다**(`autosave`, 기본값 켜짐)
- **[웹 뷰어](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web_KO.md)** "지도 마커 · 구역" 패널: 지도를 클릭해 마커를 놓고, 다각형·박스·구 구역을 그리고, 정보를 수정하고, 삭제하고, 지도에 저장한다. 2D와 3D 뷰 양쪽에 그려지며, Displays에서 **Map markers / Map zones 레이어를 따로 켜고 끌 수 있다**(`host.addOverlay({key, label, ...})`로 등록한 플러그인 오버레이는 자동으로 Displays 항목이 따로 생긴다)

![지도 마커와 구역 (웹 Viz)](docs/images/map_markers.png)

```yaml
# maps/<map>/markers.yaml (can be written by hand)
markers:
  - name: bin_can
    kind: drop
    position: [7.6, 2.9, 0.1]
    yaw: 0
    properties: {category: can, capacity: 5}
zones:
  - name: walkway
    kind: keepout
    polygon: [[0, 7.2], [24, 7.2], [24, 8.2], [0, 8.2]]
  - name: near_mat
    kind: speed
    polygon: [[3, 3], [5, 3], [5, 5], [3, 5]]
    properties: {speed_limit: 0.12}
  - name: conveyor_space
    kind: info
    shape: box
    position: [13, 12, 1.2]
    size: [9.4, 0.8, 0.7]
```

```cpp
#include "srf_map/nodes/map_marker_node.hpp"   // srf-map

// In task logic: find a position by name, and which zone you are in
const auto* bin = srf_map::find_marker(markers, "bin_can");
auto zones = srf_map::zones_at(markers, x, y);             // zones covering the current position
bool inside = srf_map::zone_contains(zone, x, y, z);       // 3D test (without z, projected onto the floor)
```

## 포함된 것

헤더는 [`include/srf_engine/`](include/srf_engine/) 아래에, 구현은 같은 구조로 [`src/`](src/) 아래에 있다.

| 디렉터리 | 내용 | 문서 |
|---|---|---|
| `include/srf_engine/` · `src/` | 핵심 `srf_engine`: Node/Context, 토픽 + QoS, executor, timer, 파라미터, 서비스, 액션, 수학, URDF, 메시지, PointCloud2 / PLY 도우미(`cloud_io`), PeerNetwork | [엔진 가이드](docs/README_KO.md) · [Peer 네트워킹](docs/peer-network_KO.md) |
| [`nodes/`](include/srf_engine/nodes/) | app · diagnostic_aggregator | [내장 노드](docs/nodes/README_KO.md) |

하드웨어 제어, 내비게이션, 팔 경로 계획은 `srf_engine::srf_engine` 위에 만든 별도 라이브러리다(헤더는 `srf_control/`, `srf_nav/`, `srf_manipulation/` 아래):

| 저장소 | 제공하는 것 | CMake target |
|---|---|---|
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | ros2_control 방식 하드웨어 제어: `ControllerManagerNode`, joint state broadcaster와 trajectory / forward command / diff drive controller | `srf_control::srf_control` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | Nav2 방식 스택(`BtNavigatorNode`, `PlannerServerNode`, `ControllerServerNode`, `BehaviorServerNode`, `CostmapNode`, planner와 controller 플러그인), `NavigatorNode`, `VelocitySmootherNode`, `CollisionMonitorNode`, `FrontierExplorerNode`, nav2 메시지와 그 wire codec | `srf_nav::srf_nav` |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | MoveIt 방식 팔 경로 계획(`MoveGroupNode`, `MoveItPlannerNode`, `MoveItExecutorNode`, kinematics / planner / controller-manager 플러그인), `ArmServoNode`, `ArmChain`, moveit 메시지와 그 wire codec | `srf_manipulation::srf_manipulation` |

각 라이브러리는 자기 메시지(`srf_nav/msgs.hpp`, `srf_map/map_srv.hpp`, `srf_manipulation/msgs.hpp`)를 직접 가지고, 그 wire codec도 엔진의 registry에 직접 등록한다(`net::register_action_codec` / `net::register_rpc_codec`). 그래서 엔진에는 내비게이션이나 팔 관련 타입이 전혀 없다. 엔진에는 범용 액션 기반 코드, `control_msgs`(`follow_joint_trajectory`), `controller_manager_msgs`, `rcl_interfaces`만 남아 있다.

### 확장 기능 — 브리지, 기록

`srf_engine::App`에 extension 목록을 넘기면 노드보다 먼저 `start`, 노드를 만든 뒤 `ready`, 종료할 때 노드보다 먼저 `shutdown`을 호출한다. 엔진은 `srf_engine::Extension` 인터페이스만 알고, 외부 라이브러리는 다른 저장소에 있는 구현 쪽에만 등장한다.

```cpp
#include "ros2_bridge_srf/ros2_bridge.hpp"
#include "srf/bag/recorder.hpp"

srf_engine::App app(create_nodes, options,
             srf_engine::extensions(std::make_unique<ros2_bridge_srf::Ros2Bridge>(),      // connect to ROS 2
                             std::make_unique<srf::bag::Recorder>(bag)));    // record
```

- ROS 2 브리지: [ros2-bridge-srf](https://github.com/dooboostore-robotics/ros2-bridge-srf#readme)
- 기록과 재생(`srf::bag`): [srf bag](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag_KO.md)

### 직접 확장하기

알고리즘은 **가상 기반 클래스 + 파생 클래스 + 이름→팩토리 등록** 방식으로 끼워 넣는다. 플러그인은 부모 `Node&`를 받아 그 노드의 파라미터, 토픽, TF만 쓰고, 서버 내부는 절대 건드리지 않는다.

| 영역 | 기반 클래스 | 내장 구현 |
|---|---|---|
| 로컬 controller ([srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | `NavControllerPlugin` | Pure Pursuit, DWB, MPPI, Rotation Shim |
| 전역 planner ([srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | `NavPlannerPlugin` | Navfn, Theta*, Smac 2D, Smac Hybrid |
| 하드웨어 ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | `Control` | (프로젝트에서 직접 구현) |
| Controller ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | `Controller` | Joint state, trajectory, forward command, diff drive |
| 팔 kinematics / 경로 계획 / 실행 ([srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)) | `MoveItKinematicsPlugin` / `MoveItPlannerPlugin` / `MoveItControllerManagerPlugin` | ArmChain / Cartesian·JointSpace·RRTConnect·TrajOpt / Simple |

뷰어 패널은 [srf-viz](https://github.com/dooboostore-robotics/srf-viz/blob/main/README_KO.md) 쪽에서 끼워 넣는다: Qt는 `VizPluginRegistry`, 웹은 `VizWebPluginRegistry` + `viz/web/front/*.ts` (`.js` 하나로 빌드한다).

### 하드웨어 드라이버

장치 드라이버는 각자의 저장소에 있다. 각 저장소에는 장치(시뮬레이터가 구현할 수 있는 인터페이스 뒤에 있음), 그 장치를 publish하는 srf 센서 / 제어 노드, 단위 테스트, 문서가 들어 있다. srf-engine 옆에 submodule로 추가하고, 엔진 다음에 `add_subdirectory`한 뒤 그 target을 링크한다.

| 저장소 | 하드웨어 | 제공하는 것 |
|---|---|---|
| [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | Intel RealSense D400 (D435) | `RealSenseNode` · `RealSenseHardware` (librealsense2) · `RealSenseSensor` (color / depth `Image`, 진단) · depth→color 정렬 |
| [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) | ROBOTIS LDS-03 2D 라이다 | `Lds03Node` · `Lds03Hardware` · `Lds03Sensor` (`LaserScan`) |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) | ROBOTIS OpenCR 1.0 (TurtleBot3 + OpenMANIPULATOR-X) | `OpenCrNode` · `OpenCrHardware` · `OpenCrControl` (바퀴 + 팔 인터페이스) · `OpenCrImuSensor` (`Imu`) · 보드 펌웨어 |

드라이버들은 [`srf_engine/hardware/hardware.hpp`](include/srf_engine/hardware/hardware.hpp)(장치 수명 주기)와 [`srf_engine/util/serial.hpp`](include/srf_engine/util/serial.hpp)(POSIX 시리얼 헬퍼, `srf_engine::serial`)를 함께 쓴다.


## 테스트

`ctest`([시작하기 › 5](#5-테스트)) 외에:

```bash
cmake -S . -B build-tsan -DSRF_SANITIZE=thread && cmake --build build-tsan --target srf_engine_tests   # race detection (address,undefined also available)
SRF_TEST_FILTER=concurrency ./build/srf_engine_tests   # 이름에 "concurrency"가 들어간 테스트만 실행 (TSan 빌드 권장)
```

테스트는 테스트 프레임워크 없이 [`tests/test_framework.hpp`](tests/test_framework.hpp) 파일 하나로 돌아간다. 토픽, QoS, strand, timer, 파라미터, URDF, 서비스, 액션, 네트워킹, 내장 노드를 다룬다.

## 디렉터리 구조

```
include/srf_engine/   public headers (namespace srf_engine) — app, node, topic, qos, executor, msgs, net, nodes, util …
src/           implementation, mirroring include/srf_engine/
tests/         srf_engine_tests (test_framework.hpp, one test_*.cpp per area)
docs/          the engine guide, built-in nodes, peer networking
```

## 문서

| 문서 | 내용 |
|---|---|
| [엔진 가이드](docs/README_KO.md) | Context · 노드 · 토픽과 QoS · Executor와 노드별 strand · Timer · 파라미터 · 서비스 · 액션 · 수학 · URDF · 메시지 · 로깅 · Extension · 유틸리티 |
| [**Peer 네트워킹 (PeerNetwork)**](docs/peer-network_KO.md) | 로봇과 로봇, 프로세스와 프로세스: 탐색 · 연결 수명 주기 · 보안 · 바이트 단위 메시지 구성 · 송신 스케줄링 · 플릿 전체 flooding과 루프 방지 · 서비스와 액션 · 검증 · ROS 2와 비교 |
| [**라이프사이클**](docs/lifecycle_KO.md) | ROS 2 처럼 상태가 있는 노드: `LifecycleNode`, 전이와 서비스, 장치가 빠졌다 돌아올 때 |
| [**플러그인**](docs/plugins_KO.md) | 갈아끼우는 부분의 공통 바탕: 이름 → 만드는 함수, 도는 중에 바꾸기, 내 것 더하기 |
| [**여러 PC 의 시계**](docs/clock-sync_KO.md) | PC 들의 시계가 얼마나 어긋났는지 보기, 인터넷 없이 chrony로 맞추기 |

### 내장 노드

| 영역 | 문서 |
|---|---|
| 전체 목록 | [내장 노드 한눈에 보기](docs/nodes/README_KO.md) |
| 위치 추정 · 지도 | [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer): [cartographer (SLAM)](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) · [srf-localization](https://github.com/dooboostore-robotics/srf-localization): [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf_KO.md) · [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry_KO.md) · [srf-map](https://github.com/dooboostore-robotics/srf-map): [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md) · [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver_KO.md) · [map_catalog (마지막 지도와 pose 유지)](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) · [map_marker (마커와 구역)](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md) · [map_io](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_io_KO.md) |
| 탐색 · 주행 | [diagnostic_aggregator](docs/nodes/diagnostic_aggregator_KO.md) · [srf-mux](https://github.com/dooboostore-robotics/srf-mux): [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md) · srf-nav: [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer_KO.md) · [navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/navigator_KO.md) · [velocity_smoother](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/velocity_smoother_KO.md) · [collision_monitor](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/collision_monitor_KO.md) |
| 내비게이션 (Nav2, [srf-nav](https://github.com/dooboostore-robotics/srf-nav)) | [개요](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README_KO.md) · [bt_navigator](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/bt_navigator_KO.md) · [planner_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/planner_server_KO.md) · [controller_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/controller_server_KO.md) · [behavior_server](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/behavior_server_KO.md) · [costmap](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/costmap_KO.md) · [로컬 controller](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/controllers_KO.md) · [전역 planner](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/planners_KO.md) |
| 팔 (MoveIt, [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation)) | [개요](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README_KO.md) · [move_group](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/move_group_KO.md) · [Planner](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/planners_KO.md) · [Kinematics](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/kinematics_KO.md) · [Controller](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/controllers_KO.md) |
| 하드웨어 제어 ([srf-control](https://github.com/dooboostore-robotics/srf-control)) | [개요 (Control · ControllerManagerNode)](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) · [joint_state_broadcaster](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/joint_state_broadcaster_KO.md) · [내장 controller (trajectory · forward command · diff drive)](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md#내장-controller-builtin_controllers) |
| 로봇 모델 · TF ([srf-tf](https://github.com/dooboostore-robotics/srf-tf)) | [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher_KO.md) · [tf_echo](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/tf_echo_KO.md) |
| 스케줄링 ([srf-scheduler](https://github.com/dooboostore-robotics/srf-scheduler)) | [scheduler (crontab · 영속 저장 · 실행별 로그)](https://github.com/dooboostore-robotics/srf-scheduler/blob/main/README_KO.md) |
| 시스템 ([srf-system-agent](https://github.com/dooboostore-robotics/srf-system-agent)) | [system_agent (머신 상태 · 명령 · 터미널)](https://github.com/dooboostore-robotics/srf-system-agent/blob/main/README_KO.md) |

## 라이선스

[MIT](LICENSE)
