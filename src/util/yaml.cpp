#include "srf_engine/util/yaml.hpp"

#include <filesystem>

#include <cstdio>

#include <cmath>

#include <algorithm>

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>

#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_engine::yaml {

namespace {

struct Line {
  int number = 0;
  int indent = 0;
  std::string content;  // 들여쓰기·주석을 뺀 내용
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
    if (text.size() < 2 || text.back() != '"') throw Error(line, i18n::Error("a text is not closed: %s", text.c_str()));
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
    if (text.size() < 2 || text.back() != '\'') throw Error(line, i18n::Error("a text is not closed: %s", text.c_str()));
    return Json(text.substr(1, text.size() - 2));
  }
  if (text[0] == '|' || text[0] == '>') throw Error(line, i18n::Error("texts over several lines are not supported"));
  if (text[0] == '&' || text[0] == '*' || text.rfind("!!", 0) == 0) throw Error(line, i18n::Error("anchors, aliases and tags are not supported"));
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
  Flow(const std::string& text, int line) : s_(text), line_(line) {}

  Json value() {
    skip();
    if (at('[')) return list();
    if (at('{')) return map();
    return plain();
  }

  void finish() {
    skip();
    if (i_ != s_.size()) throw Error(line_, i18n::Error("left over after the brackets: %s", s_.substr(i_).c_str()));
  }

 private:
  bool at(char c) const { return i_ < s_.size() && s_[i_] == c; }
  void skip() {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t')) ++i_;
  }
  void expect(char c) {
    skip();
    if (!at(c)) throw Error(line_, i18n::Error("'%c' is missing: %s", c, s_.c_str()));
    ++i_;
  }

  // 쉼표·닫는 괄호·콜론(맵 키)까지의 값
  Json plain(bool key = false) {
    skip();
    const std::size_t start = i_;
    if (at('"') || at('\'')) {
      const char q = s_[i_++];
      while (i_ < s_.size() && s_[i_] != q) i_ += s_[i_] == '\\' && q == '"' ? 2 : 1;
      if (i_ >= s_.size()) throw Error(line_, i18n::Error("a text is not closed"));
      ++i_;
      return scalar(s_.substr(start, i_ - start), line_);
    }
    while (i_ < s_.size() && s_[i_] != ',' && s_[i_] != ']' && s_[i_] != '}' &&
           !(key && s_[i_] == ':' && (i_ + 1 == s_.size() || s_[i_ + 1] == ' ')))
      ++i_;
    return scalar(s_.substr(start, i_ - start), line_);
  }

  Json list() {
    expect('[');
    Json out = Json::array();
    skip();
    if (at(']')) {
      ++i_;
      return out;
    }
    while (true) {
      out.push(value());
      skip();
      if (at(',')) {
        ++i_;
        continue;
      }
      expect(']');
      return out;
    }
  }

  Json map() {
    expect('{');
    Json out = Json::object();
    skip();
    if (at('}')) {
      ++i_;
      return out;
    }
    while (true) {
      const std::string key = plain(true).as_string();
      expect(':');
      out[key] = value();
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
  std::size_t i_ = 0;
};

Json inline_value(const std::string& text, int line) {
  const std::string t = srf_engine::strings::trim(text);
  if (!t.empty() && (t[0] == '[' || t[0] == '{')) {
    Flow flow(t, line);
    Json out = flow.value();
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

  Json document() {
    if (lines_.empty()) return Json();
    Json out = node(lines_[0].indent);
    if (i_ < lines_.size()) throw Error(lines_[i_].number, i18n::Error("the indent does not fit"));
    return out;
  }

 private:
  Json node(int indent) {
    const Line& line = lines_[i_];
    if (is_item(line.content)) return sequence(indent);
    if (key_colon(line.content) != std::string::npos) return mapping(indent);
    ++i_;
    return inline_value(line.content, line.number);  // 문서 전체가 값 하나
  }

  // key: 뒤가 비었을 때 오는 값: 더 깊은 블록, 같은 깊이의 목록, 없으면 null
  Json block_after(int indent) {
    if (i_ < lines_.size() && (lines_[i_].indent > indent || (lines_[i_].indent == indent && is_item(lines_[i_].content)))) {
      return node(lines_[i_].indent);
    }
    return Json();
  }

  Json mapping(int indent) {
    Json out = Json::object();
    while (i_ < lines_.size() && lines_[i_].indent == indent && !is_item(lines_[i_].content)) {
      const Line line = lines_[i_];
      const auto colon = key_colon(line.content);
      if (colon == std::string::npos) throw Error(line.number, i18n::Error("not in the form key: value: %s", line.content.c_str()));
      const std::string key = scalar(line.content.substr(0, colon), line.number).as_string();
      if (out.contains(key)) throw Error(line.number, i18n::Error("the same key twice: %s", key.c_str()));
      const std::string rest = srf_engine::strings::trim(line.content.substr(colon + 1));
      ++i_;
      out[key] = rest.empty() ? block_after(indent) : inline_value(rest, line.number);
    }
    if (i_ < lines_.size() && lines_[i_].indent > indent) throw Error(lines_[i_].number, i18n::Error("the indent does not fit"));
    return out;
  }

  Json sequence(int indent) {
    Json out = Json::array();
    while (i_ < lines_.size() && lines_[i_].indent == indent && is_item(lines_[i_].content)) {
      Line& line = lines_[i_];
      const std::string rest = line.content == "-" ? std::string() : line.content.substr(2);
      const std::string body = srf_engine::strings::trim(rest);
      if (body.empty()) {
        ++i_;
        out.push(block_after(indent));
      } else if (body[0] != '[' && body[0] != '{' && body[0] != '"' && body[0] != '\'' &&
                 key_colon(body) != std::string::npos) {
        // "- key: v" → 이 줄을 항목 안쪽 깊이의 맵 첫 줄로 바꿔 읽는다
        line.indent = indent + static_cast<int>(line.content.find_first_not_of(" \t", 1));  // '-' 뒤 첫 글자 위치
        line.content = body;
        out.push(mapping(line.indent));
      } else {
        ++i_;
        out.push(inline_value(body, line.number));
      }
    }
    return out;
  }

  std::vector<Line> lines_;
  std::size_t i_ = 0;
};

}  // namespace

Json parse(std::string_view text) {
  std::vector<Line> lines;
  std::istringstream stream{std::string(text)};
  std::string raw;
  int number = 0;
  while (std::getline(stream, raw)) {
    ++number;
    if (!raw.empty() && raw.back() == '\r') raw.pop_back();
    if (raw.rfind("---", 0) == 0 || raw.rfind("...", 0) == 0) {
      if (lines.empty()) continue;  // 문서 시작 표시는 허용
      throw Error(number, i18n::Error("several documents are not supported"));
    }
    if (raw.find('\t') != std::string::npos && raw.find_first_not_of(" \t") != std::string::npos &&
        raw.find('\t') < raw.find_first_not_of(" \t")) {
      throw Error(number, i18n::Error("a tab cannot indent"));
    }
    const std::string body = strip_comment(raw);
    const auto first = body.find_first_not_of(' ');
    if (first == std::string::npos) continue;
    std::string content = body.substr(first);
    content.erase(content.find_last_not_of(" \t") + 1);
    if (content.empty()) continue;
    lines.push_back({number, static_cast<int>(first), content});
  }
  return Parser(std::move(lines)).document();
}

namespace {

Json read_file(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw i18n::Error("cannot open the yaml: %s", path.c_str());
  std::stringstream text;
  text << file.rdbuf();
  return parse(text.str());
}

// 맵은 키마다 합치고, 값 · 목록은 자식 것으로 바꾼다
Json merge(const Json& base, const Json& over) {
  if (!base.is_object() || !over.is_object()) return over;
  Json out = base;
  for (const auto& [key, value] : over.as_object()) out[key] = out.contains(key) ? merge(out[key], value) : value;
  return out;
}

// stack: 읽는 중인 파일 (정규 경로) — 돌고 도는 extends 를 막는다
Json load_extends(const std::filesystem::path& path, std::vector<std::string>& stack) {
  const std::string canonical = std::filesystem::weakly_canonical(path).string();
  if (std::find(stack.begin(), stack.end(), canonical) != stack.end()) {
    std::string chain;
    for (const auto& item : stack) chain += item + " → ";
    throw i18n::Error("yaml extends goes in a circle: %s", (chain + canonical).c_str());
  }
  Json doc = read_file(path.string());
  if (!doc.is_object() || !doc.contains("extends")) return doc;
  const Json& extends = doc["extends"];
  std::vector<std::string> bases;
  if (extends.is_string()) bases.push_back(extends.as_string());
  else if (extends.is_array()) for (const auto& item : extends.as_array()) bases.push_back(item.as_string());
  if (bases.empty() || std::find(bases.begin(), bases.end(), "") != bases.end())
    throw i18n::Error("%s: extends takes a path or a list of paths", path.string().c_str());
  stack.push_back(canonical);
  Json merged = Json::object();
  for (const auto& base : bases) merged = merge(merged, load_extends(path.parent_path() / base, stack));
  stack.pop_back();
  Json own = Json::object();
  for (const auto& [key, value] : doc.as_object())
    if (key != "extends") own[key] = value;
  return merge(merged, own);
}

}  // namespace

Json load(const std::string& path) {
  std::vector<std::string> stack;
  return load_extends(path, stack);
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
  if (key.empty()) return false;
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

void save(const Json& value, const std::string& path, const std::string& header) {
  const std::filesystem::path target(path);
  std::error_code ec;
  if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path(), ec);
  const std::string temp = path + ".tmp";
  {
    std::ofstream file(temp);
    if (!file) throw i18n::Error("cannot write the yaml: %s", temp.c_str());
    std::istringstream lines(header);
    for (std::string line; std::getline(lines, line);) file << "# " << line << "\n";
    file << dump(value);
    if (!file) throw i18n::Error("cannot write the yaml: %s", temp.c_str());
  }
  std::filesystem::rename(temp, target, ec);
  if (ec) throw i18n::Error("cannot rename the yaml: %s (%s)", path.c_str(), ec.message().c_str());
}

}  // namespace srf_engine::yaml
