#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "srf_engine/parameter/parameter_manager.hpp"
#include "srf_engine/service/service_registry.hpp"
#include "srf_engine/topic/topic_registry.hpp"
#include "srf_engine/net/net_peer.hpp"

namespace srf_engine {
namespace device {
class DeviceManager;
}

// 이름 바꾸기 규칙 하나 (ROS 2 의 from:=to · node:from:=to): 노드가 쓰는 토픽 · 서비스 · 액션 이름 from 을 to 로.
struct Remapping {
  std::string from;
  std::string to;
  std::string node = {};  // 이 이름의 노드에만. 비우면 모든 노드
};

// 노드들이 공유하는 묶음: 실행기, 토픽/서비스, 타이머, 파라미터, 시간 원천.
class Context {
 public:
  struct Options {
    // 0이면 inline 실행기 (시뮬레이션/테스트에 결정적이고 빠르다), >0이면 워커 스레드 풀.
    std::size_t executor_threads = 0;
    std::shared_ptr<TimeSource> time_source;  // 없으면 SystemTimeSource
    ParameterManager::Overrides parameters;
    bool publish_parameter_events = true;
    // App 이름. network.name 과 하나다: 한쪽만 바꾸면 다른 쪽도 그 값이 된다 (둘 다 바꾸면 각자).
    std::string name = "srf";
    // App 이 남기는 파일 (지도 · 기록 · 학습물 …) 의 뿌리 폴더. App 의 폴더는 그 아래 <App 이름>/ — 한 PC 에 App 이 여럿이어도
    //   (시뮬레이터의 로봇 여러 대 · viz 중앙 서버) 겹치지 않는다. 없으면 만든다 (Context 를 만들 때). 비우면 쓰지 않는다 (artifacts_directory() 가 빈 문자열)
    std::string artifacts_directory;
    // package:// 를 푸는 표: 패키지 이름 → 그 패키지 폴더 (보통 App 이 AppConfig::packages() 로 넣는다). 비우면 package:// 메시를 못 찾는다
    std::map<std::string, std::string> packages;
    // 이 App 의 글이 있는 폴더 (default.yaml · ko.yaml …, 보통 AppConfig::lang()). 라이브러리의 글 위에 더한다 (i18n::add_folder). 비우면 라이브러리의 것만
    std::string lang;
    // 노드의 토픽 · 서비스 · 액션 이름 바꾸기. 적은 차례로 보아 처음 맞는 규칙 하나만 쓴다 (바뀐 이름을 다시 바꾸지 않는다).
    // 노드 규칙이 먼저가 아니라 앞에 적은 것이 먼저다: 노드 규칙을 전체 규칙 앞에 적는다
    std::vector<Remapping> remappings;
    // 다른 SRF 프로세스와 토픽을 주고받는 peer mesh. 기본은 비활성.
    net::PeerNetworkOptions network;
  };

  Context();
  explicit Context(Options options);
  ~Context();

  Context(const Context&) = delete;
  Context& operator=(const Context&) = delete;

  [[nodiscard]] Executor& executor() { return *executor_; }
  [[nodiscard]] TopicRegistry& topics() { return *topics_; }
  [[nodiscard]] ServiceRegistry& services() { return *services_; }
  [[nodiscard]] TimerManager& timers() { return *timers_; }
  [[nodiscard]] TimerManager& wall_timers() { return *wall_timers_; }  // 벽시계로 도는 타이머 (Node::create_wall_timer)
  [[nodiscard]] ParameterManager& parameters() { return *parameters_; }
  // 하드웨어 노드가 자기 Sensor · Control 을 붙이는 곳 (시간 원천은 이 Context 의 것).
  // 노드는 만들 때 add, 소멸할 때 remove 하고, 앱은 노드를 다 만든 뒤 start, 없애기 전에 stop 한다.
  [[nodiscard]] device::DeviceManager& devices() { return *devices_; }
  [[nodiscard]] TimeSource& time_source() { return *time_source_; }
  [[nodiscard]] net::PeerNetwork* peer_network() { return peer_network_.get(); }
  [[nodiscard]] const net::PeerNetwork* peer_network() const { return peer_network_.get(); }
  [[nodiscard]] double now() const { return time_source_->now(); }
  // 이 App 의 이름 (Options::name, 피어 네트워크에서도 이 이름으로 알린다)
  [[nodiscard]] const std::string& name() const { return name_; }
  // 이 App 의 파일 폴더 = Options::artifacts_directory/<App 이름> (만들어져 있다). 노드는 자기 파일을 이 아래 하위 폴더에 둔다 (예: <artifacts>/maps)
  [[nodiscard]] const std::string& artifacts_directory() const { return artifacts_directory_; }
  // package:// 표 (Options::packages 그대로) — resolve_package_uri(context.packages(), uri) 로 푼다
  [[nodiscard]] const std::map<std::string, std::string>& packages() const { return packages_; }
  // 노드 node 가 쓰는 이름 name 의 실제 이름 (Options::remappings). 돌려준 참조는 규칙의 to 이거나 name 그대로다. 노드 안에서는 Node::resolve_name
  [[nodiscard]] const std::string& resolve_name(const std::string& node, const std::string& name) const;
  // 아직 한 번도 맞지 않은 규칙 ("node:from:=to") — 오타를 알릴 때
  [[nodiscard]] std::vector<std::string> unused_remappings() const;
  // 이 App 의 id: 시작할 때 무작위로 만드는 64비트 (0 이 아니다). 피어가 받는 메시지의 보낸 App 이 이 값이다 (net::message_origin).
  [[nodiscard]] std::uint64_t id() const { return id_; }

  void register_node(const std::string& name);
  [[nodiscard]] std::vector<std::string> node_names() const;

  void shutdown();

 private:
  Context(Options options, std::uint64_t id);

  std::string name_;
  std::string artifacts_directory_;
  std::map<std::string, std::string> packages_;
  std::vector<Remapping> remappings_;
  mutable std::vector<std::atomic<bool>> remapping_used_;  // remappings_ 와 같은 차례
  std::uint64_t id_;
  // 네트워크가 마지막에 소멸하도록 먼저 선언한다 (executor/topics가 먼저 정리된다).
  std::unique_ptr<net::PeerNetwork> peer_network_;
  // 선언 역순으로 소멸한다: parameters -> timers -> services -> topics -> executor -> time_source.
  std::shared_ptr<TimeSource> time_source_;
  std::unique_ptr<Executor> executor_;
  std::unique_ptr<TopicRegistry> topics_;
  std::unique_ptr<ServiceRegistry> services_;
  std::unique_ptr<TimerManager> timers_;
  SystemTimeSource wall_time_;
  std::unique_ptr<TimerManager> wall_timers_;
  std::unique_ptr<ParameterManager> parameters_;
  std::unique_ptr<device::DeviceManager> devices_;
  mutable std::mutex node_mutex_;
  std::set<std::string> node_names_;
  bool shutdown_ = false;
};

}  // namespace srf_engine
