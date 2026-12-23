#include "srf_engine/app.hpp"

#include "srf_engine/log/log.hpp"

#include <cstdio>
#include <utility>

namespace srf_engine {

App::App() : App(nullptr, Context::Options{}) {}

namespace {

Context::Options network_options(std::vector<std::string> peers, std::uint16_t port) {
  Context::Options options;
  options.network.servers.assign(peers.begin(), peers.end());
  options.network.port = port;
  if (port != 0) {
    options.network.host = "0.0.0.0";
  }
  return options;
}

Context::Options network_options(net::PeerNetworkOptions network) {
  Context::Options options;
  options.network = std::move(network);
  return options;
}

}  // namespace

App::App(NodeCreate node_create, Context::Options options, Extensions extensions)
    : context_(std::make_unique<Context>(std::move(options))), extensions_(std::move(extensions)) {
  try {
    for (auto& extension : extensions_) {
      extension->start(*context_);
    }
    if (node_create) {
      nodes_ = node_create(*context_);
      for (const auto& node : nodes_) if (node) node->note_class();
    }
    for (auto& extension : extensions_) {
      extension->ready();
    }
  } catch (...) {
    shutdown();
    throw;
  }
  for (const auto& unused : context_->parameters().unused_overrides()) {
    if (unused.find(".enable_") != std::string::npos || unused.ends_with(".publish_tf")) continue;  // 토픽 스위치는 처음 낼 때 선언되기도 한다
    system_log(LogLevel::Warn, "srf.app", "값을 줬는데 선언된 파라미터가 없다 (오타?): %s", unused.c_str());
  }
  for (const auto& unused : context_->unused_remappings()) {
    system_log(LogLevel::Warn, "srf.app", "이름 바꾸기 규칙을 아직 아무 노드도 쓰지 않았다 (오타? 나중에 처음 publish 하는 토픽이면 괜찮다): %s", unused.c_str());
  }
}

App::App(NodeCreate node_create, std::vector<std::string> peers, std::uint16_t port)
    : App(std::move(node_create), network_options(std::move(peers), port)) {}

App::App(NodeCreate node_create, net::PeerNetworkOptions network)
    : App(std::move(node_create), network_options(std::move(network))) {}

App::~App() { shutdown(); }

void App::shutdown() {
  if (shutdown_) {
    return;
  }
  shutdown_ = true;
  for (auto it = extensions_.rbegin(); it != extensions_.rend(); ++it) {
    (*it)->shutdown();
  }
  if (context_) {
    context_->shutdown();
  }
  // 만든 차례의 반대로 지운다 (vector::clear 의 차례는 표준이 정하지 않는다 — libstdc++ 는 앞부터): 나중 노드가 앞 노드를 참조해도 (배차 → 교통 관제) 안전하다
  while (!nodes_.empty()) nodes_.pop_back();
}

}  // namespace srf_engine
