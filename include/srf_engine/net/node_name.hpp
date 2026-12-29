#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace srf_engine::net::detail {

// 노드 하나의 이름과 클래스. 한 번 만들면 지우지 않아 (이름은 되풀이된다) 포인터로 나른다 — 노드가 사라진 뒤의 latched 메시지에서도 읽힌다.
struct NodeName {
  std::string node, node_class;
  std::uint64_t id = 0;  // Node::id()
  auto operator<=>(const NodeName&) const = default;
};

// 같은 이름 · 클래스 · id 면 같은 포인터. 모두 limit 개가 찼는데 새것이면 nullptr
const NodeName* node_name(std::string node, std::string node_class, std::uint64_t id, std::size_t limit = SIZE_MAX);

}  // namespace srf_engine::net::detail
