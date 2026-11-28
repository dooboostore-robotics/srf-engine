#include "srf/app.hpp"

#include <cstdio>
#include <utility>

namespace srf {

App::App() : App(nullptr, Context::Options{}) {}

namespace {

Context::Options network_options(std::vector<std::string> peers, std::uint16_t port) {
  Context::Options options;
  options.network.servers = std::move(peers);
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

App::App(NodeCreate node_create, Context::Options options) : context_(std::make_unique<Context>(std::move(options))) {
  if (!node_create) {
    return;
  }
  try {
    nodes_ = node_create(*context_);
  } catch (...) {
    context_->shutdown();
    throw;
  }
  for (const auto& unused : context_->parameters().unused_overrides()) {
    std::fprintf(stderr, "[srf] 값을 줬는데 선언된 파라미터가 없다 (오타?): %s\n", unused.c_str());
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
  if (context_) {
    context_->shutdown();
  }
  nodes_.clear();
}

}  // namespace srf
