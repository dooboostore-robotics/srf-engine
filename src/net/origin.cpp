#include "srf_engine/net/origin.hpp"

#include <map>
#include <mutex>
#include <utility>

namespace srf_engine::net {

namespace {
std::mutex g_names_mutex;
std::map<std::uint64_t, std::string> g_names;  // shortcut: 연결이 끊긴 App 이름도 남는다 (App 수만큼만 — 수천 개를 돌리면 정리 필요)
}  // namespace

namespace detail {
std::uint64_t& receiving_origin() {
  thread_local std::uint64_t id = 0;
  return id;
}
std::uint64_t& handling_origin() {
  thread_local std::uint64_t id = 0;
  return id;
}
AppFilter& publish_target() {
  thread_local AppFilter to;
  return to;
}
void remember_app(std::uint64_t id, std::string name) {
  if (id == 0) return;
  std::lock_guard<std::mutex> lock(g_names_mutex);
  g_names[id] = std::move(name);
}
std::vector<std::pair<std::uint64_t, std::string>> known_apps() {
  std::lock_guard<std::mutex> lock(g_names_mutex);
  return {g_names.begin(), g_names.end()};
}
}  // namespace detail

std::string app_name(std::uint64_t id) {
  std::lock_guard<std::mutex> lock(g_names_mutex);
  const auto found = g_names.find(id);
  return found == g_names.end() ? std::string() : found->second;
}

MessageOrigin message_origin() {
  const std::uint64_t id = detail::handling_origin();
  return MessageOrigin{id, id == 0 ? std::string() : app_name(id)};
}

}  // namespace srf_engine::net
