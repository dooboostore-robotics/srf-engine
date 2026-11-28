#pragma once

#include <memory>
#include <utility>
#include <vector>

namespace srf {

class Context;

// 다른 미들웨어(예: ROS 2)와 토픽/서비스/액션을 잇는 확장점. 엔진은 이 인터페이스만 알고,
// 구현(bridges/ros2 등)은 각자 자기 라이브러리를 링크한다.
//
// App은 노드를 만들기 전에 start()를 부르고(노드가 생성 중에 내는 latched 토픽도 받도록),
// 종료할 때는 노드보다 먼저 shutdown()을 부른다. srf끼리의 연결(PeerNetwork)은 브리지가 아니라
// Context::Options::network로 켠다.
class Bridge {
 public:
  virtual ~Bridge() = default;
  virtual void start(Context& context) = 0;
  virtual void shutdown() = 0;  // 여러 번 불러도 안전해야 한다
};

using Bridges = std::vector<std::unique_ptr<Bridge>>;

// srf::bridges(std::make_unique<A>(...), std::make_unique<B>(...))
template <class... Items>
Bridges bridges(Items&&... items) {
  Bridges result;
  result.reserve(sizeof...(items));
  (result.push_back(std::forward<Items>(items)), ...);
  return result;
}

}  // namespace srf
