#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/extension.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

namespace srf_engine {

// 부트스트랩: Context를 만들고 node_create 콜백에 넘겨 노드들을 받아 보관한다.
// extensions를 주면 노드보다 먼저 start, 노드를 만든 뒤 ready, 종료할 때 노드보다 먼저 shutdown한다.
// 파라미터 시작 값은 Context::Options::parameters로 준다 ({노드이름: {파라미터: 값}}).
class App {
 public:
  // 노드를 만든다. shutdown (소멸) 때 만든 차례의 반대로 지운다 — 뒤 노드가 앞 노드를 참조해도 된다
  using NodeCreate = std::function<std::vector<std::unique_ptr<Node>>(Context&)>;

  App();
  explicit App(NodeCreate node_create, Context::Options options = {}, Extensions extensions = {});
  // 다른 SRF 프로세스와 연결할 peer 목록("host:port"). port>0이면 이쪽도 listen한다.
  App(NodeCreate node_create, std::vector<std::string> peers, std::uint16_t port = 0);
  // host를 주면 그 주소로 listen하고, servers의 SRF 프로세스들과 통신한다.
  // host/servers가 모두 비면 네트워크 없이 local-only로 동작한다.
  App(NodeCreate node_create, net::PeerNetworkOptions network);
  ~App();

  App(const App&) = delete;
  App& operator=(const App&) = delete;

  [[nodiscard]] Context& context() { return *context_; }
  [[nodiscard]] const Context& context() const { return *context_; }
  [[nodiscard]] const std::vector<std::unique_ptr<Node>>& nodes() const { return nodes_; }
  [[nodiscard]] std::vector<std::unique_ptr<Node>>& nodes() { return nodes_; }

  void shutdown();

 private:
  std::unique_ptr<Context> context_;
  Extensions extensions_;  // context_보다 먼저 소멸한다 (Context&를 들고 있다)
  std::vector<std::unique_ptr<Node>> nodes_;
  bool shutdown_ = false;
};

}  // namespace srf_engine
