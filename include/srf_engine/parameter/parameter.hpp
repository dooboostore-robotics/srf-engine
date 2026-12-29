#pragma once

#include <string>
#include <utility>

namespace srf_engine {

class ParameterManager;

// 선언한 파라미터 하나의 손잡이. value()는 항상 현재 값이다.
template <class T>
class Parameter {
 public:
  Parameter() = default;
  Parameter(ParameterManager* manager, std::string node, std::string name)
      : manager_(manager), node_(std::move(node)), name_(std::move(name)) {}

  [[nodiscard]] T value() const;
  operator T() const { return value(); }  // NOLINT(google-explicit-constructor)
  void set(const T& value);

  [[nodiscard]] const std::string& node() const { return node_; }
  [[nodiscard]] const std::string& name() const { return name_; }

 private:
  ParameterManager* manager_ = nullptr;
  std::string node_;
  std::string name_;
};

}  // namespace srf_engine
