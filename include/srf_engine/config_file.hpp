#pragma once
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_engine {

// 사람이 적는 설정 파일의 한 칸 (맵). 값을 꺼내며 검사하고, 틀리면 "<파일>: <칸 이름>: <까닭>" 의 std::runtime_error. null 인 칸은 안 적은 것과 같다
class ConfigNode {
 public:
  ConfigNode() : ConfigNode(Json::object(), Json(), "") {}
  ConfigNode(Json value, Json origin, std::string name) : value_(std::move(value)), origin_(std::move(origin)), name_(std::move(name)) {}

  void only(const std::vector<std::string>& known) const;  // 모르는 칸이 있으면 알려진 이름을 말하고 멈춘다
  [[nodiscard]] bool has(const std::string& key) const;
  [[nodiscard]] std::optional<double> number(const std::string& key) const;
  [[nodiscard]] std::optional<bool> flag(const std::string& key) const;
  [[nodiscard]] std::optional<std::string> text(const std::string& key) const;
  [[nodiscard]] std::optional<std::vector<double>> numbers(const std::string& key, std::size_t count) const;
  [[nodiscard]] ConfigNode map(const std::string& key) const;                  // 없으면 빈 맵
  [[nodiscard]] std::vector<std::pair<std::string, ConfigNode>> maps() const;  // 이름 → 맵 (적힌 차례). null 인 이름은 뺀다
  [[nodiscard]] std::string file(const std::string& key = {}) const;           // 이 칸을 마지막으로 적은 파일 (비우면 이 맵의 아무 칸). 모르면 ""
  [[nodiscard]] std::vector<std::string> inherited() const;                    // 이 맵이 extends 로 물려받은 파일들 (먼 것부터)
  [[nodiscard]] ConfigNode over(const ConfigNode& base) const;             // base 위에 이 맵을 덮은 것. 칸마다 어디서 왔는지도 같이 합친다
  [[nodiscard]] const Json& value() const { return value_; }
  template <class... Values>
  [[noreturn]] void fail(const std::string& key, const char* why, const Values&... values) const {  // i18n::Error: 까닭은 글의 키 (artifacts/lang)
    fail(key, i18n::Error(why, values...));
  }
  [[noreturn]] void fail(const std::string& key, const std::string& why) const { fail(key, "%s", why.c_str()); }  // 이미 만든 글 (번역 없이)
  [[noreturn]] void fail(const std::string& key, const std::exception& error) const;  // 다른 곳이 말한 까닭 (번역도 그대로)

 private:
  Json value_, origin_;
  std::string name_;
};

struct ConfigFileOptions {
  std::map<std::string, std::string> packages;  // package:// 를 푸는 표 (AppConfig::packages())
  std::set<std::string> paths;                  // 경로를 적는 칸 이름 (mesh · texture …): 그 줄이 적힌 파일 기준 상대 경로 · package:// 를 풀어 둔다. 절대 경로는 거절
  std::map<std::string, std::string> texts;     // 경로 → 디스크 대신 읽을 글 (아직 저장하지 않은 문서). extends 로 물려받는 파일도
  std::vector<std::string> removable;           // 이름 = null 로 물려받은 것을 빼는 맵의 칸 이름 (어느 깊이든). 없는 이름을 빼면 멈춘다
  std::string variants;                             // 이 칸 (one_of) 의 이름마다 그 칸을 든 맵 위에 덮인다: 거기서는 그 맵이 정한 이름도 null 로 뺄 수 있다
};

// 파일 하나를 extends 까지 합쳐 읽는다 (yaml::load). 못 읽으면 std::runtime_error
ConfigNode load_config_file(const std::string& path, const ConfigFileOptions& options);

// 파일에 적을 경로: package 폴더 안이면 package://<이름>/…, 아니면 적을 파일 (from) 기준 상대 경로. 절대 경로는 적지 않는다
std::string portable_path(const std::string& path, const std::string& from, const std::map<std::string, std::string>& packages);

// now 를 만들려면 base 위에 무엇을 덮어야 하나: 같은 칸은 빼고, 사라진 칸은 null. 합치기의 반대
Json config_changes(const Json& base, const Json& now);

}  // namespace srf_engine
