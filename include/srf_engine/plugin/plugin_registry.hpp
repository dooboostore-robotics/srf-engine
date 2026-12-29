#pragma once

// 이름 → 만드는 함수의 표. pluginlib 대신이다 (정적 연결)
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace srf_engine {

template <class T>
class PluginRegistry {
 public:
  using Factory = std::function<std::unique_ptr<T>()>;
  void add(const std::string& type, Factory factory) { factories_[type] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<T> create(const std::string& type) const {  // 없으면 nullptr
    const auto it = factories_.find(type);
    return it == factories_.end() ? nullptr : it->second();
  }
  [[nodiscard]] bool contains(const std::string& type) const { return factories_.count(type) != 0; }
  [[nodiscard]] std::vector<std::string> names() const {
    std::vector<std::string> out;
    for (const auto& [type, factory] : factories_) out.push_back(type);
    return out;
  }

 private:
  std::map<std::string, Factory> factories_;
};

}  // namespace srf_engine
