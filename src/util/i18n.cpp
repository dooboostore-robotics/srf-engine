#include "srf_engine/util/i18n.hpp"

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/util/env.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine::i18n {

namespace {

struct Hash {
  using is_transparent = void;
  std::size_t operator()(std::string_view text) const { return std::hash<std::string_view>{}(text); }
};
using Table = std::unordered_map<std::string, std::string, Hash, std::equal_to<>>;

std::vector<std::pair<std::string_view, const char*>>& tables() {  // (언어, JSON). main 앞의 정적 초기화에서 쌓인다
  static std::vector<std::pair<std::string_view, const char*>> all;
  return all;
}

std::atomic<const Table*> g_table{nullptr};  // nullptr = 영어
std::atomic<Language> g_language{Language::English};
thread_local bool t_own = false;  // InLanguage 안
thread_local const Table* t_table = nullptr;

// 자리표의 차례 → 변환 ("%.2f" → "f", "%zu" → "zu"). 폭의 * 는 값 하나를 따로 먹는다
bool placeholders(std::string_view text, std::map<int, std::string>& out) {
  int next = 1;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (text[i] != '%') continue;
    if (++i < text.size() && text[i] == '%') continue;
    int index = 0;
    std::size_t digits = i;
    while (digits < text.size() && text[digits] >= '0' && text[digits] <= '9') index = std::min(index * 10 + (text[digits++] - '0'), 1000);
    if (digits > i && text[i] != '0' && (digits == text.size() || (std::string_view("$hljztLdiouxXeEfFgGaAcsp").find(text[digits]) == std::string_view::npos && !(text[digits] == '.' && digits + 1 < text.size() && std::string_view("0123456789*").find(text[digits + 1]) != std::string_view::npos)))) {  // Qt 의 %1
      out.emplace(index, "qt");
      i = digits - 1;
      continue;
    }
    const bool positional = digits > i && digits < text.size() && text[digits] == '$';
    if (positional) i = digits + 1;
    for (; i < text.size() && std::string_view("-+ #0123456789.*'").find(text[i]) != std::string_view::npos; ++i)
      if (text[i] == '*') out[next++] = "*";
    std::string kind;
    while (i < text.size() && std::string_view("hljztL").find(text[i]) != std::string_view::npos) kind += text[i++];
    if (i >= text.size() || std::string_view("diouxXeEfFgGaAcsp").find(text[i]) == std::string_view::npos) return false;
    kind += text[i];
    const auto [at, added] = out.emplace(positional ? index : next++, kind);
    if (!added && at->second != kind) return false;
  }
  return true;
}

const Table* korean() {  // 한 번 만들고 지우지 않는다: tr 이 준 글이 끝까지 산다
  static const Table* const table = [] {
    auto* out = new Table;
    for (const auto& [name, text] : tables()) {
      if (name != "ko") continue;
      const Json json = Json::parse(text).value_or(Json::object());
      for (const auto& [key, value] : json.as_object()) {
        const auto mark = key.find('|');
        if (same_placeholders(mark == std::string::npos ? key : key.substr(mark + 1), value.as_string())) out->emplace(key, value.as_string());
        else std::fprintf(stderr, "translation left out, its placeholders differ: %s\n", key.c_str());
      }
    }
    return out;
  }();
  return table;
}

std::string print(const char* format, va_list args) {
  va_list again;
  va_copy(again, args);
  const int size = std::vsnprintf(nullptr, 0, format, again);
  va_end(again);
  if (size < 0) return format;
  std::string out(static_cast<std::size_t>(size), '\0');
  std::vsnprintf(out.data(), out.size() + 1, format, args);
  return out;
}

}  // namespace

std::string_view code(Language language) { return language == Language::Korean ? "ko" : "en"; }

Language choose_language(std::string_view flag, std::string_view chosen) {
  if (flag == "ko") return Language::Korean;
  if (flag == "en") return Language::English;
  if (!flag.empty()) throw std::invalid_argument("--lang takes ko or en, got " + std::string(flag));
  if (!chosen.empty()) return chosen == "ko" ? Language::Korean : Language::English;
  for (const char* name : {"LC_ALL", "LC_MESSAGES", "LANG"})
    if (const std::string value = env::get(name, ""); !value.empty()) return value.rfind("ko", 0) == 0 ? Language::Korean : Language::English;
  return Language::English;
}

void set_language(Language language) {
  g_language.store(language, std::memory_order_relaxed);
  g_table.store(language == Language::Korean ? korean() : nullptr, std::memory_order_release);
}

Language language() { return g_language.load(std::memory_order_relaxed); }

InLanguage::InLanguage(Language language) {
  t_table = language == Language::Korean ? korean() : nullptr;
  t_own = true;
}
InLanguage::~InLanguage() { t_own = false; }

const char* tr(const char* text) {
  const Table* table = t_own ? t_table : g_table.load(std::memory_order_acquire);
  if (table == nullptr) return text;
  const auto found = table->find(std::string_view(text));
  return found == table->end() ? text : found->second.c_str();
}

const char* tr(const char* text, const char* context) {
  const Table* table = t_own ? t_table : g_table.load(std::memory_order_acquire);
  if (table == nullptr) return text;
  const auto found = table->find(std::string(context) + "|" + text);
  return found == table->end() ? tr(text) : found->second.c_str();
}

std::string text(const char* format, ...) {
  va_list args;
  va_start(args, format);
  std::string out = print(tr(format), args);
  va_end(args);
  return out;
}

Both both(const char* format, va_list args) {
  va_list again;
  va_copy(again, args);
  Both out{print(format, args), print(tr(format), again)};
  va_end(again);
  return out;
}

std::string local_message(const std::exception& error) {
  const auto* ours = dynamic_cast<const LocalText*>(&error);
  return ours == nullptr ? tr(error.what()) : ours->local();
}

bool same_placeholders(std::string_view a, std::string_view b) {
  std::map<int, std::string> left, right;
  return placeholders(a, left) && placeholders(b, right) && left == right;
}

bool add_table(const char* language, const char* json) {
  tables().emplace_back(language, json);
  return true;
}

std::string table_json(Language language) {
  std::map<std::string, Json> merged;
  for (const auto& [name, text] : tables()) {
    if (name != code(language)) continue;
    const Json json = Json::parse(text).value_or(Json::object());
    for (const auto& [key, value] : json.as_object()) merged.emplace(key, value);
  }
  Json out = Json::object();
  for (auto& [key, value] : merged) out[key] = std::move(value);
  return out.dump();
}

}  // namespace srf_engine::i18n
