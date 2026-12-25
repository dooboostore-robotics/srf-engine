#include "srf_engine/app.hpp"

#include "srf_engine/log/log.hpp"
#include "srf_engine/nodes/app_node.hpp"

#include <cstdio>
#include <utility>

namespace srf_engine {

App::App() : App(nullptr, Context::Options{}) {}

namespace {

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
    if (const auto* network = context_->peer_network(); network != nullptr && network->security()) {
      app_node_ = std::make_unique<nodes::AppNode>(*context_);
      app_node_->note_class();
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
    system_log(LogLevel::Warn, "srf.app", "a value was given but no such parameter is declared (a typo?): %s", unused.c_str());
  }
  for (const auto& unused : context_->unused_remappings()) {
    system_log(LogLevel::Warn, "srf.app", "no node has used this remapping yet (a typo? fine if the topic is published later for the first time): %s", unused.c_str());
  }
}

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
  app_node_.reset();
  // 만든 차례의 반대로 지운다 (vector::clear 의 차례는 표준이 정하지 않는다 — libstdc++ 는 앞부터): 나중 노드가 앞 노드를 참조해도 (배차 → 교통 관제) 안전하다
  while (!nodes_.empty()) nodes_.pop_back();
}

}  // namespace srf_engine
