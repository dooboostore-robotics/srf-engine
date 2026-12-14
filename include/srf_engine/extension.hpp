#pragma once

#include <memory>
#include <utility>
#include <vector>

namespace srf_engine {

class Context;

// App에 붙이는 확장 (ROS 2 브리지, bag 녹화/재생 등). 엔진은 이 인터페이스만 알고,
// 구현은 각자 자기 라이브러리(bridges/ros2, bag)에 있다.
//
// 수명 (App이 부른다):
//   start(context)  노드를 만들기 전 — 노드가 생성 중에 내는 latched 토픽(map, tf_static)도 받는다
//   ready()         노드를 다 만든 뒤 — 재생처럼 구독자가 생긴 다음 시작해야 하는 일
//   shutdown()      종료할 때 노드보다 먼저 (여러 번 불러도 안전해야 한다)
// srf끼리의 연결(PeerNetwork)은 확장이 아니라 Context::Options::network로 켠다.
class Extension {
 public:
  virtual ~Extension() = default;
  virtual void start(Context& context) = 0;
  virtual void ready() {}
  virtual void shutdown() = 0;
};

using Extensions = std::vector<std::unique_ptr<Extension>>;

// srf_engine::extensions(std::make_unique<A>(...), std::make_unique<B>(...)) — 목록이다 (체인이 아니다).
template <class... Items>
Extensions extensions(Items&&... items) {
  Extensions result;
  result.reserve(sizeof...(items));
  (result.push_back(std::forward<Items>(items)), ...);
  return result;
}

}  // namespace srf_engine
