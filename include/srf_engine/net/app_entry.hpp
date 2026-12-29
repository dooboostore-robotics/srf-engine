#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "srf_engine/net/message_origin.hpp"

namespace srf_engine::net {

struct NameRegex;

// App 이나 그 App 의 노드를 고르는 한 항목. 글로는 "이름" · "이름#id" · "#id" · "/regex/", 그 뒤에 ":노드" · ":노드#id" · ":#id" · ":/regex/" (읽는 곳은 parse_app 하나)
//   "pak" = 그 App 전체, "pak:lidar_front" = 그 노드만, ":lidar_front" = 어느 App 이든 그 이름의 노드. ":" 앞이 App, 뒤가 노드
//   id 는 16 진 앞자리 6 자리 이상 — 그 실행 하나다 (App 을 다시 켜면 바뀐다). regex 는 이름 전체에 맞아야 한다 (std::regex_match, ECMAScript, 역참조 없이): "/viz/" 는 "viz" 뿐
struct AppEntry {
  std::uint64_t id = 0;  // 앞의 id_digits 자리만 맞춘 값 (나머지 자리는 0)
  std::string name;
  int id_digits = 0;     // 0 = id 를 보지 않는다, 16 = 전부
  std::shared_ptr<const NameRegex> regex;  // 있으면 name 은 적은 글 그대로 ("/pa.*/")
  std::string node{};                              // "" = 노드를 보지 않는다
  std::shared_ptr<const NameRegex> node_regex{};  // 있으면 node 는 적은 글 그대로
  std::uint64_t node_id = 0;                       // id · id_digits 와 같은 꼴
  int node_id_digits = 0;
  [[nodiscard]] bool names_node() const { return !node.empty() || node_id_digits > 0; }
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name) const;  // App 부분만
  [[nodiscard]] bool matches(std::uint64_t app, const std::string& app_name, const std::string& node_name, std::uint64_t node_id = 0) const;
};

}  // namespace srf_engine::net
