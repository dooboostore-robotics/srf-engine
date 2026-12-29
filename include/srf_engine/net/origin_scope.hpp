#pragma once

#include <cstdint>
#include <utility>

#include "srf_engine/net/node_name.hpp"
#include "srf_engine/net/origin_state.hpp"

namespace srf_engine::net::detail {

// 콜백 하나가 도는 동안. 받은 메시지를 같은 스레드에서 (inline) 처리하는 콜백이 내는 것은 이 App 의 것이므로 receiving_origin 도 비워 둔다
class OriginScope {
 public:
  explicit OriginScope(std::uint64_t id, const NodeName* node = nullptr)
      : previous_(std::exchange(handling_origin(), id)), previous_node_(std::exchange(handling_node(), node)),
        receiving_(std::exchange(receiving_origin(), 0)), receiving_node_(std::exchange(receiving_node(), nullptr)) {}
  ~OriginScope() { handling_origin() = previous_, handling_node() = previous_node_, receiving_origin() = receiving_, receiving_node() = receiving_node_; }
  OriginScope(const OriginScope&) = delete;
  OriginScope& operator=(const OriginScope&) = delete;

 private:
  std::uint64_t previous_;
  const NodeName* previous_node_;
  std::uint64_t receiving_;
  const NodeName* receiving_node_;
};

}  // namespace srf_engine::net::detail
