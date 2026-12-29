#pragma once

// 갈아 끼우는 알고리즘 (플래너 · 제어기 …) 의 공통 부모. 라이브러리가 종류마다 인터페이스를 정하고 (srf-nav 의 NavPlannerPlugin …), 앱은 그것을 상속받아 표 (plugin_registry.hpp) 에 더한다. 만드는 법: docs/plugins.md
#include <string>

namespace srf_engine {

// 모든 종류가 같이 가지는 것. 준비 (configure · initialize) 는 종류마다 받는 것이 달라 각자 정한다
class Plugin {
 public:
  virtual ~Plugin() = default;
  [[nodiscard]] virtual std::string type() const = 0;                       // 등록한 이름과 같게
  [[nodiscard]] virtual std::string description() const { return type(); }  // 사람이 읽는 한 줄 (list_plugins · viz)
};

}  // namespace srf_engine
