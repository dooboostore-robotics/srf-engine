#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/i18n/in_language.hpp"
#include "srf_engine/util/i18n/language.hpp"
#include "srf_engine/util/i18n/local_text.hpp"
#include "srf_engine/util/i18n/table.hpp"
#include "srf_engine/util/i18n/text.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

#include "srf_engine/util/env.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_engine::i18n {

namespace {

struct Hash {
  using is_transparent = void;
  std::size_t operator()(std::string_view text) const { return std::hash<std::string_view>{}(text); }
};
struct Table {
  Language language;
  std::unordered_map<std::string, std::string, Hash, std::equal_to<>> texts;
};

// 실행 파일에 든 것 (main 앞의 정적 초기화) 다음에 폴더에서 읽은 것 (add_folder). 같은 키는 뒤의 것이 이긴다
std::vector<std::pair<std::string, yaml::Texts>>& files() {  // 레포나 폴더 → (레포/파일 → 글)
  static std::vector<std::pair<std::string, yaml::Texts>> all;
  return all;
}
std::atomic<const Table*> g_table{nullptr};  // nullptr = 영어
thread_local const Table* t_table = nullptr;  // InLanguage 안이면 그 언어
thread_local bool t_reading = false;          // 표를 읽는 중: 그 사이의 글 (yaml 오류) 은 키 그대로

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

std::vector<std::pair<std::string, std::string>> read(const std::string& repo, const yaml::Texts& texts, const std::string& language) {
  std::vector<std::pair<std::string, std::string>> out;
  const std::string own = repo + "/" + language + ".yaml";
  try {
    const Json document = yaml::load(texts.count(own) == 0 ? repo + "/default.yaml" : own, {}, {}, texts);
    for (const auto& [key, value] : document["translation"].as_object()) out.emplace_back(key, value.as_string());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "cannot read the texts of %s: %s\n", own.c_str(), error.what());
  }
  return out;
}

std::map<Language, Table> read_all() {
  t_reading = true;
  std::map<Language, Table> out;
  std::set<Language> all{"en"};
  for (const auto& [repo, texts] : files())
    for (const auto& [path, text] : texts)
      if (const std::string name = path.substr(repo.size() + 1, path.size() - repo.size() - 6); name != "default") all.insert(name);
  for (const auto& language : all) {
    Table& table = out[language];
    table.language = language;
    for (const auto& [repo, texts] : files()) {
      for (auto& [key, value] : read(repo, texts, language)) table.texts.insert_or_assign(std::move(key), std::move(value));
    }
  }
  for (auto& [language, table] : out) {
    for (const auto& [key, original] : out["en"].texts) {
      const auto own = table.texts.find(key);
      if (own == table.texts.end() || same_placeholders(original, own->second)) continue;
      std::fprintf(stderr, "translation left out, its placeholders differ: %s (%s)\n", key.c_str(), language.c_str());
      own->second = original;
    }
  }
  for (auto& [language, table] : out) {  // 다른 App 이 보낸 글 · what() 은 원문이다: 받은 쪽의 tr 이 원문으로도 찾는다
    if (language == "en") continue;
    for (const auto& [key, original] : out["en"].texts) {
      if (const auto own = table.texts.find(key); own != table.texts.end() && own->second != original) table.texts.emplace(original, own->second);
    }
  }
  t_reading = false;
  return out;
}

std::mutex g_reading;  // files() · g_all · g_wanted 를 바꾸는 동안
Language g_wanted;     // set_language 가 받은 것. 아직 글이 없으면 영어로 가다가, add_folder 로 들어오면 그 언어가 된다
std::atomic<const std::map<Language, Table>*> g_all{nullptr};
const std::map<Language, Table>& all() {  // 지우지 않는다: tr 이 준 글이 끝까지 산다
  if (const auto* out = g_all.load(std::memory_order_acquire)) return *out;
  const std::lock_guard lock(g_reading);
  if (g_all.load(std::memory_order_acquire) == nullptr) g_all.store(new std::map<Language, Table>(read_all()), std::memory_order_release);
  return *g_all.load(std::memory_order_acquire);
}
const Table* table_of(const Language& language) {
  const auto found = all().find(language);
  return found == all().end() ? &all().at("en") : &found->second;
}
const Table* current() {
  if (t_table != nullptr) return t_table;
  const Table* chosen = g_table.load(std::memory_order_acquire);
  return chosen == nullptr ? &all().at("en") : chosen;
}
const char* find(const Table& table, std::string_view key) {
  const auto found = table.texts.find(key);
  return found == table.texts.end() ? nullptr : found->second.c_str();
}

template <class T>
void put(std::string& out, const std::string& format, T value) {
  const int size = std::snprintf(nullptr, 0, format.c_str(), value);
  if (size < 0) return;
  const std::size_t before = out.size();
  out.resize(before + static_cast<std::size_t>(size) + 1);
  std::snprintf(out.data() + before, static_cast<std::size_t>(size) + 1, format.c_str(), value);
  out.pop_back();
}

}  // namespace

std::string fill(std::string_view format, std::initializer_list<Value> values) {
  const auto value_at = [&](std::size_t index) { return index >= 1 && index <= values.size() ? values.begin() + index - 1 : nullptr; };
  const auto digit = [&](std::size_t i) { return i < format.size() && format[i] >= '0' && format[i] <= '9'; };
  std::string out;
  std::size_t next = 1;
  for (std::size_t i = 0; i < format.size(); ++i) {
    if (format[i] != '%') { out += format[i]; continue; }
    const std::size_t begin = i++;
    if (i < format.size() && format[i] == '%') { out += '%'; continue; }
    std::size_t index = 0, digits = i;
    while (digit(digits)) index = std::min<std::size_t>(index * 10 + static_cast<std::size_t>(format[digits++] - '0'), 1000);
    if (digits > i && digits < format.size() && format[digits] == '$') i = digits + 1; else index = 0;
    std::string spec = "%";
    for (; i < format.size() && std::string_view("-+ #0123456789.*").find(format[i]) != std::string_view::npos; ++i) {
      if (format[i] != '*') { spec += format[i]; continue; }
      const Value* width = value_at(next++);
      spec += std::to_string(width == nullptr ? 0 : width->integer);
    }
    while (i < format.size() && std::string_view("hljztL").find(format[i]) != std::string_view::npos) ++i;  // 크기는 값이 안다
    const char kind = i < format.size() ? format[i] : '\0';
    const Value* value = value_at(index == 0 ? next : index);
    if (value == nullptr || kind == '\0' || std::string_view("diouxXeEfFgGaAcsp").find(kind) == std::string_view::npos) {
      out += format.substr(begin, i - begin + 1);
      continue;
    }
    if (index == 0) ++next;
    const bool real = std::string_view("eEfFgGaA").find(kind) != std::string_view::npos, bits = std::string_view("ouxX").find(kind) != std::string_view::npos;
    switch (value->kind) {
      case Value::Kind::Signed:
      case Value::Kind::Unsigned:
        if (kind == 'c') put(out, spec + "c", static_cast<int>(value->integer));
        else if (real) put(out, spec + kind, value->kind == Value::Kind::Signed ? static_cast<double>(value->integer) : static_cast<double>(value->natural));
        else if (bits) put(out, spec + "ll" + kind, value->natural);
        else if (value->kind == Value::Kind::Signed) put(out, spec + "lld", value->integer);
        else put(out, spec + "llu", value->natural);
        break;
      case Value::Kind::Real: put(out, spec + (real ? kind : 'g'), value->real); break;
      case Value::Kind::Text: put(out, spec + "s", std::string(value->words).c_str()); break;
      case Value::Kind::Pointer: put(out, spec + "p", value->pointer); break;
    }
  }
  return out;
}

std::vector<Language> languages() {
  std::vector<Language> out;
  for (const auto& [language, table] : all()) out.push_back(language);
  return out;
}

Language choose_language(std::string_view flag, std::string_view chosen) {
  if (!flag.empty()) return Language(flag);
  if (!chosen.empty()) return Language(chosen);
  for (const char* name : {"LC_ALL", "LC_MESSAGES", "LANG"}) {
    const std::string value = env::get(name, "");  // ko_KR.UTF-8
    if (!value.empty()) return value.substr(0, value.find_first_of("_.@"));
  }
  return "en";
}

void set_language(const Language& language) {
  (void)all();  // 잠그기 전에: 처음이면 여기서 읽는다
  const std::lock_guard lock(g_reading);
  g_wanted = language;
  g_table.store(table_of(language), std::memory_order_release);
}

Language language() { return current()->language; }

InLanguage::InLanguage(const Language& language) { t_table = table_of(language); }
InLanguage::~InLanguage() { t_table = nullptr; }

const char* tr(const char* key) {
  if (t_reading) return key;
  const char* found = find(*current(), key);
  return found == nullptr ? key : found;
}

std::string received(std::string_view text) {
  constexpr std::string_view kBetween[] = {": ", " (", ")", "\n", " → ", " / "};
  if (const std::string whole(text), local = tr(whole.c_str()); local != whole) return local;
  std::string out;
  for (;;) {
    std::size_t end = std::string_view::npos;
    std::string_view between;
    for (const auto one : kBetween)
      if (const auto at = text.find(one); at < end) end = at, between = one;
    out += tr(std::string(text.substr(0, end)).c_str());
    if (end == std::string_view::npos) return out;
    out += between;
    text.remove_prefix(end + between.size());
  }
}

const char* english(const char* key) {
  if (t_reading) return key;
  const char* found = find(all().at("en"), key);
  return found == nullptr ? key : found;
}

std::string local_message(const std::exception& error) {
  const auto* ours = dynamic_cast<const LocalText*>(&error);
  return ours == nullptr ? tr(error.what()) : ours->local();
}

bool same_placeholders(std::string_view a, std::string_view b) {
  std::map<int, std::string> left, right;
  return placeholders(a, left) && placeholders(b, right) && left == right;
}

bool add_file(const char* repo, const char* file, const char* yaml) {
  auto& all = files();
  auto found = std::find_if(all.begin(), all.end(), [&](const auto& one) { return one.first == repo; });
  if (found == all.end()) found = all.insert(all.end(), {repo, {}});
  found->second.emplace(std::string(repo) + "/" + file, yaml);
  return true;
}

void add_folder(const std::string& path) {
  const std::string folder = (std::filesystem::path(path) / "").lexically_normal().parent_path().string();  // 같은 폴더는 한 이름으로, extends 도 이 이름으로 찾는다
  yaml::Texts texts;
  std::error_code none;
  for (const auto& entry : std::filesystem::directory_iterator(folder, none)) {
    if (entry.path().extension() != ".yaml") continue;
    std::ifstream file(entry.path());
    texts.emplace(folder + "/" + entry.path().filename().string(), std::string(std::istreambuf_iterator<char>(file), {}));
  }
  if (texts.count(folder + "/default.yaml") == 0) {
    std::fprintf(stderr, "no texts, there is no default.yaml in %s\n", folder.c_str());
    return;
  }
  const std::lock_guard lock(g_reading);
  auto& all = files();
  if (std::any_of(all.begin(), all.end(), [&](const auto& one) { return one.first == folder; })) return;
  all.emplace_back(folder, std::move(texts));
  if (g_all.load(std::memory_order_acquire) == nullptr) return;  // 아직 아무도 읽지 않았다
  const auto* fresh = new std::map<Language, Table>(read_all());  // shortcut: 폴더마다 모두 다시 읽고 옛 표는 남는다 (켜질 때 몇 번). 도는 중에 자주 더하게 되면 더한 것만 합친다
  g_all.store(fresh, std::memory_order_release);
  if (!g_wanted.empty()) g_table.store(table_of(g_wanted), std::memory_order_release);
}

std::string table_json(const Language& language) {
  const std::map<std::string_view, std::string_view> sorted(table_of(language)->texts.begin(), table_of(language)->texts.end());
  std::string out = "{";
  for (const auto& [key, value] : sorted) out += (out.size() == 1 ? "" : ",") + Json(std::string(key)).dump() + ":" + Json(std::string(value)).dump();
  return out + "}";
}

}  // namespace srf_engine::i18n
