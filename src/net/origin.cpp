#include "srf_engine/net/origin.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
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
const NodeName* node_name(std::string node, std::string node_class, std::size_t limit) {
  static std::mutex mutex;
  static std::set<NodeName> names;  // shortcut: 지우지 않는다 (노드 이름 수만큼 — 이름을 매번 새로 짓는 App 이 생기면 정리 필요)
  NodeName name{std::move(node), std::move(node_class)};
  std::lock_guard<std::mutex> lock(mutex);
  if (const auto found = names.find(name); found != names.end()) return &*found;
  return names.size() < limit ? &*names.insert(std::move(name)).first : nullptr;
}
const NodeName*& receiving_node() {
  thread_local const NodeName* node = nullptr;
  return node;
}
const NodeName*& handling_node() {
  thread_local const NodeName* node = nullptr;
  return node;
}
Received& receiving_message() {
  thread_local Received received;
  return received;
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

AppFilter parse_app(std::string_view text) {
  if (text.empty()) throw std::invalid_argument("App 을 고르는 글이 비었다 — \"#id\" 는 셸 · YAML 에서 주석으로 읽히니 따옴표로 감싼다 ('#e2a643')");
  const auto mark = text.find('#');
  if (mark == std::string_view::npos) return app_named(std::string(text));
  const std::string_view digits = text.substr(mark + 1);
  if (digits.size() < 6 || digits.size() > 16 || digits.find_first_not_of("0123456789abcdef") != std::string_view::npos) {
    throw std::invalid_argument("App 을 고르는 글 '" + std::string(text) + "' — '#' 뒤는 id 의 앞자리 (소문자 16 진 6~16 자리) 여야 한다");
  }
  std::string padded(digits);
  padded.resize(16, '0');
  return AppFilter{std::stoull(padded, nullptr, 16), std::string(text.substr(0, mark)), static_cast<int>(digits.size())};
}

namespace {
std::string hex16(std::uint64_t id) {
  char text[17];
  std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(id));
  return text;
}
}  // namespace

std::string to_string(const AppFilter& app) {
  if (app.any()) return "모두";
  return app.name + (app.id_digits > 0 ? "#" + hex16(app.id).substr(0, static_cast<std::size_t>(app.id_digits)) : "");
}

std::string app_tag(std::string_view name, std::uint64_t id, int digits) {
  std::string out(name);
  if (id == 0) return out;
  if (digits == 0) {
    digits = 6;
    std::lock_guard<std::mutex> lock(g_names_mutex);
    for (const auto& [other, known] : g_names) {
      while (other != id && digits < 16 && ((other ^ id) >> (4 * (16 - digits))) == 0) ++digits;
    }
  }
  return out + "#" + hex16(id).substr(0, static_cast<std::size_t>(digits));
}

namespace detail {
void refuse_ambiguous(const AppFilter& to, const std::set<std::uint64_t>& reachable) {
  std::string candidates;
  int count = 0;
  for (const auto id : reachable)
    if (to.matches(id)) candidates += (count++ ? ", " : "") + app_tag(app_name(id), id);
  if (to.id_digits > 0 && count > 1) throw std::invalid_argument("'" + to_string(to) + "' 에 App 이 둘 이상 걸린다: " + candidates + " — id 를 더 길게 적는다");
}
}  // namespace detail

void check_app_name(std::string_view name) {
  if (name.find('#') != std::string_view::npos) {
    throw std::invalid_argument("App 이름 '" + std::string(name) + "' 에 '#' 을 쓸 수 없다 — \"이름#id\" 로 App 을 고르기 때문이다");
  }
}

MessageOrigin message_origin() {
  const std::uint64_t id = detail::handling_origin();
  const detail::NodeName* node = detail::handling_node();
  return MessageOrigin{id, id == 0 ? std::string() : app_name(id), node ? node->node : std::string(), node ? node->node_class : std::string()};
}

}  // namespace srf_engine::net
