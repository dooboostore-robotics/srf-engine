#include "srf_engine/util/yaml.hpp"

#include <filesystem>

#include <cstdio>

#include <cmath>

#include <algorithm>

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <sstream>
#include <vector>

#include "srf_engine/app_config.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine::yaml {

namespace {

struct Line {
  int number = 0;
  int indent = 0;
  std::string content;  // 들여쓰기·주석을 뺀 내용
  std::size_t at = 0;   // content 가 시작하는 글자 (파일 처음부터)
};

// 값이 글의 어디에 적혀 있나: 바뀐 줄만 고치는 update 가 쓴다
struct Child;
struct Span {
  std::size_t begin = 0, end = 0;  // 주석 · 뒤 공백을 뺀 값의 글. 안 적었으면 begin = end
  bool block = false;              // 여러 줄 표기 (아니면 한 줄 안의 값)
  std::vector<Child> children;     // 맵의 칸 · 목록의 항목 (적힌 차례)
};
struct Child {
  std::string key;
  std::size_t begin = 0, after = 0;  // 키나 '-' 가 시작하는 곳 · ':' 나 '-' 바로 뒤
  Span value;
};

// 따옴표 밖의 주석(# 줄 처음 또는 공백 뒤)을 자른다
std::string strip_comment(const std::string& line) {
  char quote = 0;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quote) {
      if (c == '\\' && quote == '"') ++i;
      else if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') quote = c;
    else if (c == '#' && (i == 0 || line[i - 1] == ' ' || line[i - 1] == '\t')) return line.substr(0, i);
  }
  return line;
}

Json scalar(const std::string& raw, int line) {
  const std::string text = srf_engine::strings::trim(raw);
  if (text.empty() || text == "~" || text == "null" || text == "Null" || text == "NULL") return Json();
  if (text == "true" || text == "True" || text == "TRUE") return Json(true);
  if (text == "false" || text == "False" || text == "FALSE") return Json(false);
  if (text.front() == '"') {
    if (text.size() < 2 || text.back() != '"') throw Error(line, i18n::Error("srf-engine.yaml.a_text_is_not_closed", text.c_str()));
    std::string out;
    for (std::size_t i = 1; i + 1 < text.size(); ++i) {
      char c = text[i];
      if (c == '\\' && i + 2 < text.size()) {
        c = text[++i];
        out += c == 'n' ? '\n' : c == 't' ? '\t' : c;
      } else {
        out += c;
      }
    }
    return Json(out);
  }
  if (text.front() == '\'') {
    if (text.size() < 2 || text.back() != '\'') throw Error(line, i18n::Error("srf-engine.yaml.a_text_is_not_closed", text.c_str()));
    return Json(text.substr(1, text.size() - 2));
  }
  if (text[0] == '|' || text[0] == '>') throw Error(line, i18n::Error("srf-engine.yaml.texts_over_several_lines_are"));
  if (text[0] == '&' || text[0] == '*' || text.rfind("!!", 0) == 0) throw Error(line, i18n::Error("srf-engine.yaml.anchors_aliases_and_tags_are"));
  // 숫자 (정수·소수·지수)
  char* end = nullptr;
  const double number = std::strtod(text.c_str(), &end);
  if (end != text.c_str() && *end == '\0' && (std::isdigit(static_cast<unsigned char>(text.back())) || text.back() == '.')) {
    return Json(number);
  }
  return Json(text);
}

// 흐름 표기 [..] {..} 와 그 안의 값
class Flow {
 public:
  Flow(const std::string& text, int line, std::size_t base) : s_(text), line_(line), base_(base) {}

  Json value(Span& span) {
    skip();
    span.begin = base_ + i_;
    Json out = at('[') ? list(span) : at('{') ? map(span) : plain();
    span.end = base_ + i_;
    while (span.end > span.begin && (s_[span.end - base_ - 1] == ' ' || s_[span.end - base_ - 1] == '\t')) --span.end;
    return out;
  }

  void finish() {
    skip();
    if (i_ != s_.size()) throw Error(line_, i18n::Error("srf-engine.yaml.left_over_after_the_brackets", s_.substr(i_).c_str()));
  }

 private:
  bool at(char c) const { return i_ < s_.size() && s_[i_] == c; }
  void skip() {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t')) ++i_;
  }
  void expect(char c) {
    skip();
    if (!at(c)) throw Error(line_, i18n::Error("srf-engine.yaml.is_missing", c, s_.c_str()));
    ++i_;
  }

  // 쉼표·닫는 괄호·콜론(맵 키)까지의 값
  Json plain(bool key = false) {
    skip();
    const std::size_t start = i_;
    if (at('"') || at('\'')) {
      const char q = s_[i_++];
      while (i_ < s_.size() && s_[i_] != q) i_ += s_[i_] == '\\' && q == '"' ? 2 : 1;
      if (i_ >= s_.size()) throw Error(line_, i18n::Error("srf-engine.yaml.a_text_is_not_closed_2"));
      ++i_;
      return scalar(s_.substr(start, i_ - start), line_);
    }
    while (i_ < s_.size() && s_[i_] != ',' && s_[i_] != ']' && s_[i_] != '}' &&
           !(key && s_[i_] == ':' && (i_ + 1 == s_.size() || s_[i_ + 1] == ' ')))
      ++i_;
    return scalar(s_.substr(start, i_ - start), line_);
  }

  Json list(Span& span) {
    expect('[');
    Json out = Json::array();
    skip();
    if (at(']')) {
      ++i_;
      return out;
    }
    while (true) {
      skip();
      span.children.push_back({{}, base_ + i_, base_ + i_, {}});
      out.push(value(span.children.back().value));
      skip();
      if (at(',')) {
        ++i_;
        continue;
      }
      expect(']');
      return out;
    }
  }

  Json map(Span& span) {
    expect('{');
    Json out = Json::object();
    skip();
    if (at('}')) {
      ++i_;
      return out;
    }
    while (true) {
      skip();
      const std::size_t begin = base_ + i_;
      const std::string key = plain(true).as_string();
      expect(':');
      span.children.push_back({key, begin, base_ + i_, {}});
      out[key] = value(span.children.back().value);
      skip();
      if (at(',')) {
        ++i_;
        continue;
      }
      expect('}');
      return out;
    }
  }

  std::string s_;
  int line_;
  std::size_t base_, i_ = 0;
};

// at: text 의 첫 글자가 파일의 몇째 글자인가
Json inline_value(const std::string& text, int line, std::size_t at, Span& span) {
  const std::string t = srf_engine::strings::trim(text);
  span.begin = at + (t.empty() ? 0 : text.find(t)), span.end = span.begin + t.size();
  if (!t.empty() && (t[0] == '[' || t[0] == '{')) {
    Flow flow(t, line, span.begin);
    Json out = flow.value(span);
    flow.finish();
    return out;
  }
  return scalar(t, line);
}

bool is_item(const std::string& content) { return content == "-" || content.rfind("- ", 0) == 0; }

// "key: rest" 의 콜론 위치 (따옴표·괄호 밖, 뒤가 공백이거나 줄 끝). 없으면 npos
std::size_t key_colon(const std::string& content) {
  char quote = 0;
  int depth = 0;
  for (std::size_t i = 0; i < content.size(); ++i) {
    const char c = content[i];
    if (quote) {
      if (c == '\\' && quote == '"') ++i;
      else if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') quote = c;
    else if (c == '[' || c == '{') ++depth;
    else if (c == ']' || c == '}') --depth;
    else if (c == ':' && depth == 0 && (i + 1 == content.size() || content[i + 1] == ' ')) return i;
  }
  return std::string::npos;
}

class Parser {
 public:
  explicit Parser(std::vector<Line> lines) : lines_(std::move(lines)) {}

  Json document(Span& span) {
    if (lines_.empty()) return Json();
    Json out = node(lines_[0].indent, span);
    if (i_ < lines_.size()) throw Error(lines_[i_].number, i18n::Error("srf-engine.yaml.the_indent_does_not_fit"));
    return out;
  }

 private:
  Json node(int indent, Span& span) {
    const Line& line = lines_[i_];
    if (is_item(line.content)) return sequence(indent, span);
    if (key_colon(line.content) != std::string::npos) return mapping(indent, span);
    ++i_;
    return inline_value(line.content, line.number, line.at, span);  // 문서 전체가 값 하나
  }

  // key: 뒤가 비었을 때 오는 값: 더 깊은 블록, 같은 깊이의 목록, 없으면 null
  Json block_after(int indent, std::size_t after, Span& span) {
    span.begin = span.end = after;
    if (i_ < lines_.size() && (lines_[i_].indent > indent || (lines_[i_].indent == indent && is_item(lines_[i_].content)))) {
      return node(lines_[i_].indent, span);
    }
    return Json();
  }

  void close(Span& span) const { span.end = lines_[i_ - 1].at + lines_[i_ - 1].content.size(); }

  Json mapping(int indent, Span& span) {
    Json out = Json::object();
    span.block = true, span.begin = lines_[i_].at;
    while (i_ < lines_.size() && lines_[i_].indent == indent && !is_item(lines_[i_].content)) {
      const Line line = lines_[i_];
      const auto colon = key_colon(line.content);
      if (colon == std::string::npos) throw Error(line.number, i18n::Error("srf-engine.yaml.write_name_value_with_a", line.content.c_str()));
      const std::string key = scalar(line.content.substr(0, colon), line.number).as_string();
      if (out.contains(key)) throw Error(line.number, i18n::Error("srf-engine.yaml.the_same_key_twice", key.c_str()));
      const std::string rest = srf_engine::strings::trim(line.content.substr(colon + 1));
      ++i_;
      const std::size_t after = line.at + colon + 1;
      span.children.push_back({key, line.at, after, {}});
      Span& value = span.children.back().value;
      out[key] = rest.empty() ? block_after(indent, after, value) : inline_value(line.content.substr(colon + 1), line.number, after, value);
    }
    close(span);
    if (i_ < lines_.size() && lines_[i_].indent > indent) throw Error(lines_[i_].number, i18n::Error("srf-engine.yaml.the_indent_does_not_fit"));
    return out;
  }

  Json sequence(int indent, Span& span) {
    Json out = Json::array();
    span.block = true, span.begin = lines_[i_].at;
    while (i_ < lines_.size() && lines_[i_].indent == indent && is_item(lines_[i_].content)) {
      Line& line = lines_[i_];
      const std::string rest = line.content == "-" ? std::string() : line.content.substr(2);
      const std::string body = srf_engine::strings::trim(rest);
      const std::size_t after = line.at + 1;
      span.children.push_back({{}, line.at, after, {}});
      Span& value = span.children.back().value;
      if (body.empty()) {
        ++i_;
        out.push(block_after(indent, after, value));
      } else if (body[0] != '[' && body[0] != '{' && key_colon(body) != std::string::npos) {
        // "- key: v" → 이 줄을 항목 안쪽 깊이의 맵 첫 줄로 바꿔 읽는다
        const std::size_t first = line.content.find_first_not_of(" \t", 1);  // '-' 뒤 첫 글자 위치
        line.indent = indent + static_cast<int>(first), line.at += first;
        line.content = body;
        out.push(mapping(line.indent, value));
      } else {
        ++i_;
        out.push(inline_value(line.content.substr(1), line.number, after, value));
      }
    }
    close(span);
    return out;
  }

  std::vector<Line> lines_;
  std::size_t i_ = 0;
};

Json parse_spans(std::string_view text, Span& span) {
  std::vector<Line> lines;
  std::istringstream stream{std::string(text)};
  std::string raw;
  int number = 0;
  std::size_t next = 0;
  while (std::getline(stream, raw)) {
    ++number;
    const std::size_t start = next;
    next += raw.size() + 1;
    if (!raw.empty() && raw.back() == '\r') raw.pop_back();
    if (raw.rfind("---", 0) == 0 || raw.rfind("...", 0) == 0) {
      if (lines.empty()) continue;  // 문서 시작 표시는 허용
      throw Error(number, i18n::Error("srf-engine.yaml.several_documents_are_not_supported"));
    }
    if (raw.find('\t') != std::string::npos && raw.find_first_not_of(" \t") != std::string::npos &&
        raw.find('\t') < raw.find_first_not_of(" \t")) {
      throw Error(number, i18n::Error("srf-engine.yaml.a_tab_cannot_indent"));
    }
    const std::string body = strip_comment(raw);
    const auto first = body.find_first_not_of(' ');
    if (first == std::string::npos) continue;
    std::string content = body.substr(first);
    content.erase(content.find_last_not_of(" \t") + 1);
    if (content.empty()) continue;
    lines.push_back({number, static_cast<int>(first), content, start + first});
  }
  return Parser(std::move(lines)).document(span);
}

}  // namespace

Json parse(std::string_view text) {
  Span span;
  return parse_spans(text, span);
}

namespace {
// ./ 없이 적은 경로의 기준 폴더 (Paths::base). base 는 그 프로젝트의 것이라 남의 package 안의 파일에는 쓰지 않는다
std::filesystem::path base_of(const std::string& file, const Paths& paths) {
  const auto within = [](const std::filesystem::path& path, const std::filesystem::path& folder) {
    const auto rest = std::filesystem::weakly_canonical(path).lexically_relative(std::filesystem::weakly_canonical(folder / "."));
    return !rest.empty() && *rest.begin() != "..";
  };
  const auto beside = std::filesystem::absolute(file).lexically_normal().parent_path();
  std::filesystem::path package;
  for (const auto& [name, folder] : paths.packages)
    if (const auto root = std::filesystem::absolute(folder); within(beside, root) && (package.empty() || within(root, package))) package = root;
  if (!paths.base.empty() && (package.empty() || within(paths.base, package))) return std::filesystem::absolute(paths.base);
  for (auto at = beside; at != at.parent_path(); at = at.parent_path()) if (at.filename() == "configs") return at.parent_path();
  return package.empty() ? beside : package;
}
}  // namespace

std::string resolve_path(const std::string& value, const std::string& file, const Paths& paths) {
  if (const auto resolved = resolve_package_uri(paths.packages, value)) {
    const std::filesystem::path path = *resolved, beside = (std::filesystem::path(file).parent_path() / path).lexically_normal();
    if (file.empty() || path.empty() || path.is_absolute() || *path.begin() == "." || *path.begin() == "..") return beside.string();
    const auto base = base_of(file, paths), out = (base / path).lexically_normal();
    if (std::filesystem::exists(beside) && !std::filesystem::exists(out)) throw i18n::Error("srf-engine.yaml.a_path_without_dot_is", file.c_str(), value.c_str(), base.c_str(), value.c_str());
    return out.string();
  }
  int number = 0, found = 0;
  std::ifstream lines(file);
  for (std::string line; found == 0 && std::getline(lines, line);)
    if (++number; line.find(value) != std::string::npos) found = number;
  std::string known;
  for (const auto& [name, folder] : paths.packages) known += " " + name;
  const std::string at = file + (found ? ":" + std::to_string(found) : std::string());
  if (known.empty()) throw i18n::Error("srf-engine.yaml.unknown_package_the_app_gives", at.c_str(), strings::hide_keys_in_path(value).c_str());
  throw i18n::Error("srf-engine.yaml.unknown_package_known", at.c_str(), strings::hide_keys_in_path(value).c_str(), known.c_str());
}

namespace {

std::string chain(const std::vector<std::string>& stack) {
  std::string out;
  for (const auto& item : stack) out += item + " → ";
  return out;
}

Json parse_file(const std::string& path, const std::string& text) {
  try {
    return parse(text);
  } catch (const Error& error) {
    throw Error(path, error);
  }
}

Json read_file(const std::string& path, const std::string& canonical, const std::vector<std::string>& stack, const Texts& texts) {
  for (const auto& [name, text] : texts)
    if (std::filesystem::weakly_canonical(name).string() == canonical) return parse_file(path, text);
  std::ifstream file(path);
  if (!file) throw i18n::Error("srf-engine.yaml.cannot_open_the_yaml", (chain(stack) + path).c_str());
  std::stringstream text;
  text << file.rdbuf();
  return parse_file(path, text.str());
}

// 맵은 키마다 합치고, 값 · 목록은 자식 것으로 바꾼다
}  // namespace

Json merge(const Json& base, const Json& over) {
  if (!base.is_object() || !over.is_object()) return over;
  Json out = base;
  for (const auto& [key, value] : over.as_object()) out[key] = out.contains(key) ? merge(out[key], value) : value;
  return out;
}

namespace {

// stack: 읽는 중인 파일 (정규 경로) — 돌고 도는 extends 를 막는다
struct Sources {
  const Paths& paths;
  const EachFile& each_file;
  const Texts& texts;
};

Json resolve_extends(const Json& node, const std::filesystem::path& path, std::vector<std::string>& stack, const Sources& sources, bool top);

Json load_extends(const std::filesystem::path& path, std::vector<std::string>& stack, const Sources& sources) {
  const std::string canonical = std::filesystem::weakly_canonical(path).string();
  if (std::find(stack.begin(), stack.end(), canonical) != stack.end()) {
    throw i18n::Error("srf-engine.yaml.yaml_extends_goes_in_a", (chain(stack) + canonical).c_str());
  }
  Json doc = read_file(path.string(), canonical, stack, sources.texts);
  if (sources.each_file) sources.each_file(doc, path.string());
  stack.push_back(canonical);
  Json out = resolve_extends(doc, path, stack, sources, true);
  stack.pop_back();
  return out;
}

// 이 파일에 적힌 맵마다 (안쪽부터) 제 extends 를 읽어 덮어 합친다
Json resolve_extends(const Json& node, const std::filesystem::path& path, std::vector<std::string>& stack, const Sources& sources, bool top) {
  if (node.is_array()) {
    Json out = Json::array();
    for (const auto& item : node.as_array()) out.push(resolve_extends(item, path, stack, sources, false));
    return out;
  }
  if (!node.is_object()) return node;
  // 안쪽 맵의 extends 가 맵이면 이름이 같은 보통 칸이다 (스키마 파일이 extends 라는 항목을 설명한다)
  const bool inherits = node.contains("extends") && (top || !node["extends"].is_object());
  Json own = Json::object();
  for (const auto& [key, value] : node.as_object())
    if (!inherits || key != "extends") own[key] = resolve_extends(value, path, stack, sources, false);
  if (!inherits) return own;
  const Json& extends = node["extends"];
  std::vector<std::string> bases;
  if (extends.is_string()) bases.push_back(extends.as_string());
  else if (extends.is_array()) for (const auto& item : extends.as_array()) bases.push_back(item.as_string());
  if (bases.empty() || std::find(bases.begin(), bases.end(), "") != bases.end())
    throw i18n::Error("srf-engine.yaml.extends_takes_a_path_or", path.string().c_str());
  Json merged = Json::object();
  for (const auto& base : bases) merged = merge(merged, load_extends(resolve_path(base, path.string(), sources.paths), stack, sources));
  return merge(merged, own);
}

}  // namespace

Json load(const std::string& path, const Paths& paths, const EachFile& each_file, const Texts& texts) {
  std::vector<std::string> stack;
  return load_extends(path, stack, {paths, each_file, texts});
}


namespace {

std::string quote(const std::string& text) {
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') out += '\\', out += c;
    else if (c == '\n') out += "\\n";
    else if (c == '\t') out += "\\t";
    else out += c;
  }
  return out + "\"";
}

bool plain_key(const std::string& key) {
  if (key.empty() || key[0] == '-' || !scalar(key, 0).is_string()) return false;  // 숫자 · true 같은 이름은 따옴표로
  for (const char c : key) {
    if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '.' || c == '/')) return false;
  }
  return true;
}

std::string number(double value) {
  char buffer[64];
  if (std::isfinite(value) && value == std::floor(value) && std::abs(value) < 1e15) {
    std::snprintf(buffer, sizeof(buffer), "%.0f", value);
  } else {
    std::snprintf(buffer, sizeof(buffer), "%.15g", value);
  }
  return buffer;
}

bool nested(const Json& value) {
  return (value.is_object() && !value.as_object().empty()) || (value.is_array() && !value.as_array().empty() &&
         std::any_of(value.as_array().begin(), value.as_array().end(),
                     [](const Json& item) { return item.is_object() || item.is_array(); }));
}

// 한 줄에 쓸 수 있는 값 (스칼라 · 빈 객체/목록 · 값만 든 목록)
std::string inline_value(const Json& value) {
  if (value.is_null()) return "null";
  if (value.is_bool()) return value.as_bool() ? "true" : "false";
  if (value.is_number()) return number(value.as_double());
  if (value.is_string()) return quote(value.as_string());
  if (value.is_object()) return "{}";
  std::string out = "[";
  for (std::size_t i = 0; i < value.as_array().size(); ++i) out += (i ? ", " : "") + inline_value(value.as_array()[i]);
  return out + "]";
}

void emit(const Json& value, int indent, std::string& out);

void emit_object(const Json& value, int indent, std::string& out, bool first_inline) {
  bool first = true;
  for (const auto& [key, item] : value.as_object()) {
    if (!(first && first_inline)) out += std::string(static_cast<std::size_t>(indent), ' ');
    first = false;
    out += (plain_key(key) ? key : quote(key)) + ":";
    if (nested(item)) {
      out += "\n";
      emit(item, indent + 2, out);
    } else {
      out += " " + inline_value(item) + "\n";
    }
  }
}

void emit(const Json& value, int indent, std::string& out) {
  if (value.is_object() && !value.as_object().empty()) {
    emit_object(value, indent, out, false);
  } else if (value.is_array() && nested(value)) {
    for (const auto& item : value.as_array()) {
      out += std::string(static_cast<std::size_t>(indent), ' ') + "- ";
      if (item.is_object() && !item.as_object().empty()) {
        emit_object(item, indent + 2, out, true);
      } else if (nested(item)) {
        out += "\n";
        emit(item, indent + 2, out);
      } else {
        out += inline_value(item) + "\n";
      }
    }
  } else {
    out += std::string(static_cast<std::size_t>(indent), ' ') + inline_value(value) + "\n";
  }
}

}  // namespace

std::string dump(const Json& value) {
  std::string out;
  emit(value, 0, out);
  return out;
}

namespace {

// 적었을 때 같은 글이 되는 값인가: 칸의 차례는 안 보고, 숫자는 적히는 자리까지만 본다
bool same(const Json& a, const Json& b) {
  if (a.type() != b.type()) return false;
  if (a.is_number()) return number(a.as_double()) == number(b.as_double());
  if (a.is_array()) return std::equal(a.as_array().begin(), a.as_array().end(), b.as_array().begin(), b.as_array().end(), same);
  if (!a.is_object()) return a.dump() == b.dump();
  return a.as_object().size() == b.as_object().size() &&
         std::all_of(a.as_object().begin(), a.as_object().end(), [&](const auto& item) { return b.contains(item.first) && same(item.second, b[item.first]); });
}

bool filled(const Json& value) { return (value.is_object() && !value.as_object().empty()) || (value.is_array() && !value.as_array().empty()); }

// 사람이 적듯이: 헷갈리지 않는 글은 따옴표 없이 (yes · on · 숫자로 시작하는 글은 다른 YAML 읽기가 달리 읽는다)
std::string word(const std::string& text) {
  static const std::vector<std::string> kSpecial{"yes", "no", "on", "off", "y", "n", "true", "false", "null"};
  std::string lower = text;
  for (char& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  const bool plain = !text.empty() && (std::isalpha(static_cast<unsigned char>(text[0])) || text[0] == '_' || text.rfind("./", 0) == 0 || text.rfind("../", 0) == 0) && text.back() != ':' &&
                     std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-' || c == '.' || c == '/' || c == ':'; }) &&
                     std::find(kSpecial.begin(), kSpecial.end(), lower) == kSpecial.end() && scalar(text, 0).is_string();
  return plain ? text : quote(text);
}

std::string name(const std::string& key) { return plain_key(key) ? key : quote(key); }

// 한 줄 표기
std::string flow(const Json& value) {
  if (value.is_string()) return word(value.as_string());
  if (!filled(value)) return inline_value(value);
  std::string out;
  if (value.is_array()) {
    for (const auto& item : value.as_array()) out += (out.empty() ? "" : ", ") + flow(item);
    return "[" + out + "]";
  }
  for (const auto& [key, item] : value.as_object()) out += (out.empty() ? "" : ", ") + name(key) + ": " + flow(item);
  return "{" + out + "}";
}

constexpr std::size_t kLineWidth = 100;  // 새로 적는 맵 · 목록이 이보다 길면 여러 줄로
bool fits(const std::string& text, std::size_t column, const Json& value) { return !filled(value) || column + text.size() <= kLineWidth; }

// 새로 적는 칸 하나 · 맵이나 목록 하나 (줄바꿈으로 끝난다)
std::string block(const Json& value, std::size_t indent);
std::string entry(const std::string& head, const Json& value, std::size_t indent) {
  const std::string line = std::string(indent, ' ') + head + " " + flow(value);
  return fits(line, 0, value) ? line + "\n" : std::string(indent, ' ') + head + "\n" + block(value, indent + 2);
}
std::string block(const Json& value, std::size_t indent) {
  std::string out;
  if (!filled(value)) out = std::string(indent, ' ') + flow(value) + "\n";
  else if (value.is_array()) for (const auto& item : value.as_array()) out += entry("-", item, indent);
  else for (const auto& [key, item] : value.as_object()) out += entry(name(key) + ":", item, indent);
  return out;
}

// 글과 새 값을 견주어 다른 자리만 고친다. 고칠 곳은 앞에서부터, 서로 겹치지 않는다
class Updater {
 public:
  explicit Updater(const std::string& text) : text_(text) {}

  std::string run(const Span& root, const Json& old, const Json& now) {
    if (filled(old) && filled(now) && old.type() == now.type()) children(root, old, now);
    else if (!same(old, now)) put(root.end > root.begin ? line(root.begin) : text_.size(), root.end > root.begin ? below(root.end) : text_.size(), block(now, 0));
    std::stable_sort(edits_.begin(), edits_.end(), [](const Edit& a, const Edit& b) { return a.begin != b.begin ? a.begin < b.begin : a.end == a.begin && b.end > b.begin; });  // 같은 자리면 넣기 먼저
    std::string out;
    std::size_t at = 0;
    for (const auto& edit : edits_) out += text_.substr(at, edit.begin - at) + edit.text, at = edit.end;
    return out + text_.substr(at);
  }

 private:
  struct Edit {
    std::size_t begin, end;
    std::string text;
  };

  void put(std::size_t begin, std::size_t end, std::string text) { edits_.push_back({begin, end, std::move(text)}); }
  std::size_t line(std::size_t at) const { return at == 0 ? 0 : text_.rfind('\n', at - 1) + 1; }  // 그 줄의 처음 (npos + 1 = 0)
  std::size_t below(std::size_t at) const { return text_.find('\n', at) + 1; }                    // 다음 줄의 처음 (글은 줄바꿈으로 끝난다)
  std::size_t column(std::size_t at) const { return at - line(at); }
  std::size_t last(const Child& child) const { return std::max(child.after, child.value.end); }
  bool first_word(std::size_t at) const { return text_.find_first_not_of(' ', line(at)) == at; }

  // 칸 하나의 값을 통째로 바꾼다
  void set(const Child& child, const Json& now, bool block_parent) {
    const Span& value = child.value;
    const std::string text = flow(now);
    if (!block_parent) return value.end > value.begin ? put(value.begin, value.end, text) : put(child.after, child.after, " " + text);
    const std::size_t indent = column(child.begin) + 2;
    if (value.block && !first_word(value.begin)) {  // "- a: 1": 맵이 '-' 줄에서 시작한다
      std::string body = fits(text, column(value.begin), now) ? text : block(now, column(value.begin)).substr(column(value.begin));
      if (body.back() == '\n') body.pop_back();
      return put(value.begin, value.end, body);
    }
    const bool fit = fits(text, column(child.after) + 1, now);
    if (value.block) {
      if (fit) put(child.after, child.after, " " + text);
      return put(line(value.begin), below(value.end), fit ? "" : block(now, std::max(column(value.begin), indent)));
    }
    if (fit) return value.end > value.begin ? put(value.begin, value.end, text) : put(child.after, child.after, " " + text);
    if (value.end > value.begin) put(child.after, value.end, "");
    put(below(last(child)), below(last(child)), block(now, indent));
  }

  void value(const Child& child, const Json& old, const Json& now, bool block_parent) {
    if (same(old, now)) return;
    if (filled(old) && filled(now) && old.type() == now.type()) return children(child.value, old, now);
    set(child, now, block_parent);
  }

  void remove(const Span& span, const std::vector<bool>& kept) {
    const auto& list = span.children;
    std::size_t end = list.size();
    if (!span.block) {  // 뒤쪽을 빼면 앞의 쉼표도, 나머지는 뒤의 쉼표도
      while (end > 0 && !kept[end - 1]) --end;
      if (end < list.size()) put(last(list[end - 1]), last(list.back()), "");
    }
    for (std::size_t i = 0; i < end; ++i) {
      if (kept[i]) continue;
      if (!span.block) put(list[i].begin, list[i + 1].begin, "");
      else if (first_word(list[i].begin)) put(line(list[i].begin), below(last(list[i])), "");
      else put(text_.find_last_not_of(' ', list[i].begin - 1) + 1, below(last(list[i])) - 1, "");  // '-' 는 남긴다
    }
  }

  void children(const Span& span, const Json& old, const Json& now) {
    const auto& list = span.children;
    std::vector<bool> kept(list.size(), true);
    if (old.is_array()) {
      const auto &a = old.as_array(), &b = now.as_array();
      std::size_t front = 0, back = 0;
      while (front < std::min(a.size(), b.size()) && same(a[front], b[front])) ++front;
      while (back < std::min(a.size(), b.size()) - front && same(a[a.size() - 1 - back], b[b.size() - 1 - back])) ++back;
      const std::size_t both = std::min(a.size(), b.size()) - back;
      for (std::size_t i = front; i < both; ++i) value(list[i], a[i], b[i], span.block);
      for (std::size_t i = both; i < a.size() - back; ++i) kept[i] = false;
      remove(span, kept);
      std::string added;
      for (std::size_t i = both; i < b.size() - back; ++i) added += span.block ? entry("-", b[i], column(list[0].begin)) : both > 0 ? ", " + flow(b[i]) : flow(b[i]) + ", ";
      const std::size_t at = both > 0 ? (span.block ? below(last(list[both - 1])) : last(list[both - 1])) : span.block ? line(list[0].begin) : list[0].begin;
      if (!added.empty()) put(at, at, added);
      return;
    }
    std::vector<std::string> added;
    for (const auto& [key, item] : now.as_object()) if (!old.contains(key)) added.push_back(key);
    for (std::size_t i = 0; i < list.size(); ++i) {
      const Child& child = list[i];
      if (now.contains(child.key)) {
        value(child, old[child.key], now[child.key], span.block);
        continue;
      }
      // 값이 같은 새 이름이 있으면 이름만 바꾼 것이다: 안의 주석이 남는다
      const auto renamed = std::find_if(added.begin(), added.end(), [&](const std::string& key) { return filled(now[key]) && same(now[key], old[child.key]); });
      kept[i] = renamed != added.end();
      if (!kept[i]) continue;
      put(child.begin, child.after - 1, name(*renamed));
      added.erase(renamed);
    }
    std::size_t end = list.size();
    while (end > 0 && !kept[end - 1]) --end;
    if (end == 0) {  // 남는 칸이 없다: 첫 칸 자리에 새로 적는다
      kept[0] = true;
      put(list[0].begin, list[0].after, name(added[0]) + ":");
      value(list[0], old[list[0].key], now[added[0]], span.block);
      added.erase(added.begin()), end = 1;
    }
    remove(span, kept);
    std::string text;
    for (const auto& key : added) text += span.block ? entry(name(key) + ":", now[key], column(list[0].begin)) : ", " + name(key) + ": " + flow(now[key]);
    const std::size_t at = span.block ? below(span.end) : last(list[end - 1]);
    if (!text.empty()) put(at, at, text);
  }

  const std::string& text_;
  std::vector<Edit> edits_;
};

void write(const std::string& text, const std::string& path) {
  const std::filesystem::path target(path);
  std::error_code ec;
  if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path(), ec);
  const std::string temp = path + ".tmp";
  {
    std::ofstream file(temp);
    if (!file) throw i18n::Error("srf-engine.yaml.cannot_write_the_yaml", temp.c_str());
    file << text << std::flush;
    if (!file) throw i18n::Error("srf-engine.yaml.cannot_write_the_yaml", temp.c_str());
  }
  std::filesystem::rename(temp, target, ec);
  if (ec) throw i18n::Error("srf-engine.yaml.cannot_rename_the_yaml", path.c_str(), ec.message().c_str());
}

}  // namespace

std::string update(const std::string& text, const Json& value) {
  Span span;
  const Json old = parse_spans(text, span);
  if (same(old, value)) return text;
  const bool windows = text.find("\r\n") != std::string::npos, ended = text.empty() || text.back() == '\n';
  const std::string work = ended ? text : text + "\n";
  std::string out = Updater(work).run(span, old, value);
  if (!ended && !out.empty() && out.back() == '\n') out.pop_back();
  if (windows) {  // 새로 적은 줄도 그 파일의 줄바꿈으로
    std::string lines;
    for (const char c : out) lines += c == '\n' && (lines.empty() || lines.back() != '\r') ? "\r\n" : std::string(1, c);
    out = lines;
  }
  if (!same(parse(out), value)) throw i18n::Error("srf-engine.yaml.yaml_the_edited_text_reads");
  return out;
}

void save(const Json& value, const std::string& path, const std::string& header) {
  std::string text;
  std::istringstream lines(header);
  for (std::string line; std::getline(lines, line);) text += "# " + line + "\n";
  write(text + dump(value), path);
}

void save_update(const Json& value, const std::string& path, const std::string& opened) {
  std::stringstream text;
  if (!opened.empty() && std::filesystem::exists(opened)) {
    std::ifstream file(opened);
    text << file.rdbuf();
    if (!file) throw i18n::Error("srf-engine.yaml.cannot_open_the_yaml", opened.c_str());
  }
  const std::string now = update(text.str(), value);
  std::error_code ec;
  if (now != text.str() || !std::filesystem::equivalent(path, opened, ec)) write(now, path);
}

namespace {

// 값에서 칸 하나를 꺼내 옮긴다
Json moved(const Json& document, const std::vector<std::string>& from, const std::vector<std::string>& to) {
  const auto words = [](const std::vector<std::string>& path) {
    std::string out;
    for (const auto& key : path) out += (out.empty() ? "" : ".") + key;
    return out;
  };
  if (from.empty() || to.empty()) throw i18n::Error("srf-engine.yaml.yaml_the_field_to_move");
  if (to.size() >= from.size() && std::equal(from.begin(), from.end(), to.begin())) throw i18n::Error("srf-engine.yaml.yaml_a_field_cannot_move", words(from).c_str(), words(to).c_str());
  const std::function<Json(const Json&, std::size_t)> cut = [&](const Json& node, std::size_t depth) {
    if (!node.is_object() || !node.contains(from[depth])) throw i18n::Error("srf-engine.yaml.yaml_no_such_field_to", words(from).c_str());
    Json out = Json::object();
    for (const auto& [key, item] : node.as_object())
      if (key != from[depth]) out[key] = item;
      else if (depth + 1 < from.size()) out[key] = cut(item, depth + 1);
    return out;
  };
  Json value = document, out = cut(document, 0);
  for (const auto& key : from) value = Json(value[key]);
  Json* at = &out;
  for (std::size_t i = 0; i + 1 < to.size(); ++i) {
    at = &(*at)[to[i]];
    if (at->is_null()) *at = Json::object();
    if (!at->is_object()) throw i18n::Error("srf-engine.yaml.yaml_a_field_moves_only", words(to).c_str());
  }
  if (at->contains(to.back())) throw i18n::Error("srf-engine.yaml.yaml_the_name_is_taken", words(to).c_str());
  (*at)[to.back()] = value;
  return out;
}

const Child* find(const Span& span, const std::string& key) {
  for (const auto& child : span.children) if (child.key == key) return &child;
  return nullptr;
}

}  // namespace

std::string move(const std::string& text, const std::vector<std::string>& from, const std::vector<std::string>& to) {
  std::string work = text.empty() || text.back() == '\n' ? text : text + "\n";
  Span root;
  const Json after = moved(parse_spans(work, root), from, to);
  const auto line = [&](std::size_t at) { return at == 0 ? 0 : work.rfind('\n', at - 1) + 1; };
  const auto below = [&](std::size_t at) { return work.find('\n', at) + 1; };

  const Span* parent = &root;
  for (std::size_t i = 0; i + 1 < from.size(); ++i) parent = &find(*parent, from[i])->value;
  const Child& child = *find(*parent, from.back());
  const Span* target = &root;
  std::size_t made = 0;  // to 가운데 이미 있는 맵의 수
  while (made + 1 < to.size()) {
    const Child* next = find(*target, to[made]);
    if (next == nullptr) break;
    target = &next->value, ++made;
  }
  std::size_t begin = line(child.begin);
  const std::size_t column = child.begin - begin, end = below(std::max(child.after, child.value.end));
  if (!parent->block || !target->block || work.find_first_not_of(' ', begin) != child.begin) return update(text, after);

  while (begin > 0) {  // 바로 위에 붙은, 같은 깊이의 주석 줄
    const std::size_t above = line(begin - 1);
    if (work.find_first_not_of(' ', above) != above + column || work[above + column] != '#') break;
    begin = above;
  }
  std::size_t indent = target->begin - line(target->begin);
  std::string piece;
  for (std::size_t i = made; i + 1 < to.size(); ++i, indent += 2) piece += std::string(indent, ' ') + name(to[i]) + ":\n";
  for (std::size_t at = begin; at < end; at = below(at)) {
    std::string one = work.substr(at, below(at) - at);
    if (at == line(child.begin)) one = std::string(column, ' ') + name(to.back()) + one.substr(child.after - 1 - at);
    const std::size_t spaces = std::min(one.find_first_not_of(' '), column);
    piece += (one.find_first_not_of(" \r\n") == std::string::npos ? "" : std::string(indent, ' ')) + one.substr(spaces);
  }
  const std::size_t put = below(target->end);
  std::string out = put <= begin ? work.substr(0, put) + piece + work.substr(put, begin - put) + work.substr(end) : work.substr(0, begin) + work.substr(end, put - end) + piece + work.substr(put);
  if (work.size() != text.size()) out.pop_back();
  return update(out, after);  // 비게 된 맵을 {} 로, 그리고 값이 맞는지
}

}  // namespace srf_engine::yaml
