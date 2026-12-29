#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/net/received.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/strings.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <mutex>
#include <regex>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "session.hpp"

namespace srf_engine::net {

namespace {
std::mutex g_names_mutex;
struct Known {
  std::string name;
  bool confirmed = false;
};
std::map<std::uint64_t, Known> g_names;  // shortcut: 연결이 끊긴 App 이름도 남는다 (App 수만큼만 — 수천 개를 돌리면 정리 필요)
}  // namespace

namespace detail {
std::uint64_t& receiving_origin() {
  thread_local std::uint64_t id = 0;
  return id;
}
const NodeName* node_name(std::string node, std::string node_class, std::uint64_t id, std::size_t limit) {
  static std::mutex mutex;
  static std::set<NodeName> names;  // shortcut: 지우지 않는다 (id 까지라 상대 App 이 다시 켜질 때마다 그 노드 수만큼 는다 — 수백 번 켜고 끄는 동안 살아 있는 App 이 생기면 정리 필요)
  NodeName name{std::move(node), std::move(node_class), id};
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
const NodeName*& calling_node() {
  thread_local const NodeName* node = nullptr;
  return node;
}
AppFilter& receiving_to() {
  thread_local AppFilter to;
  return to;
}
AppFilter& publish_target() {
  thread_local AppFilter to;
  return to;
}
const std::atomic<bool>*& call_stop() {
  thread_local const std::atomic<bool>* stop = nullptr;
  return stop;
}
bool remember_app(std::uint64_t id, std::string name, bool confirmed) {
  if (id == 0) return false;
  std::lock_guard<std::mutex> lock(g_names_mutex);
  auto& known = g_names[id];
  if (known.confirmed && !confirmed) return false;
  known.confirmed = confirmed;
  if (known.name == name) return false;
  known.name = std::move(name);
  return true;
}
std::vector<std::pair<std::uint64_t, std::string>> known_apps() {
  std::lock_guard<std::mutex> lock(g_names_mutex);
  std::vector<std::pair<std::uint64_t, std::string>> out;
  for (const auto& [id, known] : g_names) out.emplace_back(id, known.name);
  return out;
}
}  // namespace detail

std::string app_name(std::uint64_t id) {
  std::lock_guard<std::mutex> lock(g_names_mutex);
  const auto found = g_names.find(id);
  return found == g_names.end() ? std::string() : found->second.name;
}

// regex 하나와, App 마다 맞춰 본 이름과 결과: 발행 · 중계하는 프레임마다 불린다
struct NameRegex {
  static constexpr std::size_t kMaxResults = 4096;
  std::regex regex;
  mutable std::mutex mutex;
  mutable std::unordered_map<std::uint64_t, std::pair<std::string, bool>> results;
  bool matches(std::uint64_t app, const std::string& name) const {  // app: 결과를 적어 둘 칸 (노드 이름은 그 글의 해시)
    if (name.empty() || name.size() > kMaxMatchedName) return false;
    std::lock_guard<std::mutex> lock(mutex);
    if (results.size() >= kMaxResults && results.count(app) == 0) results.clear();
    auto& [known, result] = results[app];
    if (known != name) known = name, result = fits(name, regex);
    return result;
  }
};

namespace {
bool same_digits(std::uint64_t id, std::uint64_t chosen, int digits) { return digits == 0 || (id != 0 && ((id ^ chosen) >> (4 * (16 - digits))) == 0); }
}  // namespace

bool AppEntry::matches(std::uint64_t app, const std::string& app_name) const {
  if (app == 0) return false;
  if (regex) return regex->matches(app, app_name);
  return same_digits(app, id, id_digits) && (name.empty() || app_name == name);
}
bool AppEntry::matches(std::uint64_t app, const std::string& app_name, const std::string& node_name, std::uint64_t node_id_) const {
  if (!matches(app, app_name) || !same_digits(node_id_, node_id, node_id_digits)) return false;
  return node_regex ? node_regex->matches(std::hash<std::string>{}(node_name), node_name) : node.empty() || node == node_name;
}

namespace {
// "이름#id" 를 가른다. text: 오류에 적을 글 전체
struct Tagged {
  std::string name;
  std::uint64_t id = 0;
  int digits = 0;
};
Tagged read_tag(std::string_view part, std::string_view text) {
  const auto mark = part.find('#');
  if (mark == std::string_view::npos) return {std::string(part)};
  const std::string_view digits = part.substr(mark + 1);
  if (digits.size() < 6 || digits.size() > 16 || digits.find_first_not_of("0123456789abcdef") != std::string_view::npos) {
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.app_selector_after_comes_the", std::string(text).c_str());
  }
  std::string padded(digits);
  padded.resize(16, '0');
  return {std::string(part.substr(0, mark)), std::stoull(padded, nullptr, 16), static_cast<int>(digits.size())};
}
AppEntry read_app(std::string_view text) {
  if (text.empty()) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.the_app_selector_is_empty");
  if (auto regex = parse_name_regex(std::string(text), "App selector")) {
    auto shared = std::make_shared<NameRegex>();
    shared->regex = std::move(*regex);
    return {0, std::string(text), 0, std::move(shared)};
  }
  auto tag = read_tag(text, text);
  return {tag.id, std::move(tag.name), tag.digits, nullptr};
}
AppEntry read_entry(std::string_view text) {
  // regex 안의 ":" ("/(?:pak|pa23)/") 는 가름표가 아니다: "/" 로 시작하면 regex 를 닫는 "/" 바로 뒤의 ":" 이 가름표다
  const auto closed = text.substr(0, 1) == "/" ? text.find("/:", 1) : std::string_view::npos;
  const auto mark = closed != std::string_view::npos ? closed + 1 : text.substr(0, 1) == "/" ? closed : text.find(':');
  if (mark == std::string_view::npos) return read_app(text);
  const std::string node(text.substr(mark + 1));
  if (node.empty()) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.after_comes_a_node", std::string(text).c_str());
  AppEntry entry = mark == 0 ? AppEntry{} : read_app(text.substr(0, mark));
  if (auto regex = parse_name_regex(node, "Node selector")) {
    auto shared = std::make_shared<NameRegex>();
    shared->regex = std::move(*regex);
    entry.node_regex = std::move(shared);
    entry.node = node;
  } else {
    auto tag = read_tag(node, text);
    check_node_name(tag.name);
    entry.node = std::move(tag.name), entry.node_id = tag.id, entry.node_id_digits = tag.digits;
  }
  return entry;
}
template <class Texts>
std::shared_ptr<const std::vector<AppEntry>> read_entries(const Texts& texts) {
  if (texts.size() == 0) return nullptr;
  auto out = std::make_shared<std::vector<AppEntry>>();
  for (const auto& text : texts) out->push_back(read_entry(text));
  return out;
}
}  // namespace

AppFilter::AppFilter(std::initializer_list<std::string_view> texts) : entries_(read_entries(texts)) {}
AppFilter::AppFilter(const std::vector<std::string>& texts) : entries_(read_entries(texts)) {}
AppFilter::AppFilter(std::vector<AppEntry> entries) : entries_(entries.empty() ? nullptr : std::make_shared<const std::vector<AppEntry>>(std::move(entries))) {}
AppFilter apps_named(const std::vector<std::string>& names) {
  std::vector<AppEntry> entries;
  for (const auto& name : names) entries.push_back({0, name, 0, nullptr});
  return AppFilter(std::move(entries));
}
const std::vector<AppEntry>& AppFilter::entries() const {
  static const std::vector<AppEntry> none;
  return entries_ ? *entries_ : none;
}
bool AppFilter::matches(std::uint64_t app, const std::string& app_name) const {
  return any() || std::any_of(entries_->begin(), entries_->end(), [&](const AppEntry& entry) { return entry.matches(app, app_name); });
}
bool AppFilter::matches(std::uint64_t app) const { return any() || (app != 0 && matches(app, exact() != 0 ? std::string() : app_name(app))); }
bool AppFilter::matches(std::uint64_t app, const std::string& app_name, const std::string& node, std::uint64_t node_id) const {
  return any() || std::any_of(entries_->begin(), entries_->end(), [&](const AppEntry& entry) { return entry.matches(app, app_name, node, node_id); });
}
bool AppFilter::matches_own(std::uint64_t self, const std::string& self_name, const std::string& node, std::uint64_t node_id) const {
  return any() || std::any_of(entries_->begin(), entries_->end(), [&](const AppEntry& entry) { return entry.names_node() && entry.matches(self, self_name, node, node_id); });
}
bool AppFilter::names_node() const {
  return entries_ && std::any_of(entries_->begin(), entries_->end(), [](const AppEntry& entry) { return entry.names_node(); });
}
bool AppFilter::names_apps() const {
  return entries_ && std::all_of(entries_->begin(), entries_->end(), [](const AppEntry& entry) { return !entry.name.empty() || entry.id_digits > 0; });
}
AppFilter AppFilter::apps() const {
  if (!names_node()) return *this;
  if (!names_apps()) return {};
  std::vector<AppEntry> out;
  for (const auto& entry : *entries_) out.push_back({entry.id, entry.name, entry.id_digits, entry.regex});
  return AppFilter(std::move(out));
}
AppFilter AppFilter::at(std::uint64_t app) const {
  std::vector<AppEntry> out;
  for (const auto& entry : entries())
    if (entry.matches(app, app_name(app))) out.push_back({app, {}, 16, nullptr, entry.node, entry.node_regex, entry.node_id, entry.node_id_digits});
  return out.empty() ? app_id(app) : AppFilter(std::move(out));
}
std::uint64_t AppFilter::exact() const { return entries_ && entries_->size() == 1 && entries_->front().id_digits == 16 && entries_->front().name.empty() && !entries_->front().names_node() ? entries_->front().id : 0; }

AppFilter parse_app(std::string_view text) { return AppFilter(std::vector<AppEntry>{read_entry(text)}); }

namespace {
std::string hex16(std::uint64_t id) {
  char text[17];
  std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(id));
  return text;
}
}  // namespace

namespace {
std::string entry_text(const AppEntry& entry) {
  const auto digits = [](std::uint64_t id, int count) { return count > 0 ? "#" + hex16(id).substr(0, static_cast<std::size_t>(count)) : std::string(); };
  return entry.name + digits(entry.id, entry.id_digits) + (entry.names_node() ? ":" + entry.node + digits(entry.node_id, entry.node_id_digits) : "");
}
}  // namespace

AppFilter AppFilter::either(const AppFilter& other) const {
  if (any() || other.any()) return {};
  std::map<std::string, AppEntry> out;  // 글 차례로: 같은 것을 합치면 늘 같은 글이다
  for (const auto* entries : {entries_.get(), other.entries_.get()})
    for (const auto& entry : *entries) out.emplace(entry_text(entry), entry);
  std::vector<AppEntry> all;
  for (auto& [text, entry] : out) all.push_back(std::move(entry));
  return AppFilter(std::move(all));
}

std::string to_string(const AppFilter& app) {
  if (app.any()) return "all";
  std::string out;
  for (const auto& entry : app.entries()) out += (out.empty() ? "" : " · ") + entry_text(entry);
  return out;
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
namespace {
constexpr std::size_t kMaxWireEntry = 256, kMaxWire = 4096;
constexpr char kNextEntry = '\1';
void check_wire(const std::string& text) {
  const auto broken = [](unsigned char c) { return c < 0x20 || c == 0x7f; };
  if (text.size() > kMaxWireEntry || std::any_of(text.begin(), text.end(), broken) || (text.find('/') != std::string::npos && text.find('{') != std::string::npos))
    throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.cannot_go_to_another_app", shown(text).c_str(), kMaxWireEntry);
}
std::string candidates(const std::set<std::uint64_t>& apps) {
  std::string out;
  for (const auto id : apps) out += (out.empty() ? "" : ", ") + app_tag(app_name(id), id);
  return out;
}
}  // namespace
std::string wire_text(const AppFilter& to) {
  std::string out;
  for (const auto& entry : to.entries()) {
    const auto text = entry_text(entry);
    check_wire(text);
    out += (out.empty() ? "" : std::string(1, kNextEntry)) + text;
  }
  if (out.size() > kMaxWire) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.too_many_to_send", kMaxWire);
  return out;
}
AppFilter read_wire(const std::string& text) {
  if (text.size() > kMaxWire) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.too_many_to_send", kMaxWire);
  std::vector<std::string> entries = strings::split(text, kNextEntry);
  for (const auto& entry : entries) check_wire(entry);
  return AppFilter(entries);
}
void refuse_ambiguous(const AppFilter& to, const std::set<std::uint64_t>& reachable) {
  for (const auto& entry : to.entries()) {
    if (entry.id_digits == 0) continue;
    std::set<std::uint64_t> found;
    for (const auto id : reachable)
      if (entry.matches(id, app_name(id))) found.insert(id);
    if (found.size() > 1) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.fits_more_than_one_app", entry_text(entry).c_str(), candidates(found).c_str());
  }
}
void refuse_many(const std::string& service, const AppFilter& to, const std::set<std::uint64_t>& owners) {
  if (!to.any() && owners.size() > 1) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.more_than_one_app_fits", to_string(to).c_str(), service.c_str(), candidates(owners).c_str());
}
}  // namespace detail

void check_app_name(std::string_view name) {
  if (name.find_first_of("#:") != std::string_view::npos) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.the_app_name_has_a", std::string(name).c_str());
  if (name.substr(0, 1) == "/") throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.the_app_name_starts_with", std::string(name).c_str());
}
void check_node_name(std::string_view name) {
  if (name.find_first_of("#:") != std::string_view::npos || name.substr(0, 1) == "/") throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.the_node_name_has_a", std::string(name).c_str());
}
void refuse_nodes(const AppFilter& apps, const std::string& where) {
  if (apps.names_node()) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.origin.takes_no_node", where.c_str(), to_string(apps).c_str());
}

MessageOrigin message_origin() {
  const std::uint64_t id = detail::handling_origin();
  const detail::NodeName* node = detail::handling_node();
  return MessageOrigin{id, id == 0 ? std::string() : app_name(id), node ? node->node : std::string(), node ? node->node_class : std::string(), node ? node->id : 0};
}

}  // namespace srf_engine::net
