[English](plugins.md) · 한국어

# 플러그인

> **요약**: 노드에서 갈아끼울 수 있는 부분(경로 계획기, 제어기)이 플러그인이다. srf-engine 이 공통 바탕을 주고, 라이브러리가 그 종류가 할 일을 정하고, 앱이 자기 것을 더한다. 지금 쓰는 것은 앱이 도는 중에 서비스로 바꾼다.

## 세 층

| 층 | 가진 것 | 예 |
|---|---|---|
| srf-engine (`srf_engine/plugin.hpp`) | `Plugin`(이름과 한 줄 설명), `PluginRegistry<T>`(이름 → 만드는 함수), `PluginSlot<T>`(불러온 것들과 지금 것) | |
| 라이브러리 | 종류: `Plugin` 을 상속받고 노드가 부를 함수를 정한 클래스, 그리고 기본 플러그인들 | srf-nav `NavPlannerPlugin` · `NavControllerPlugin`, srf-manipulation `MoveItPlannerPlugin` · `MoveItKinematicsPlugin` · `MoveItControllerManagerPlugin` |
| 앱 | 라이브러리의 종류를 상속받아 만든 클래스를 registry 에 더한 것 | 아래의 `my_app::StraightPlanner` |

```mermaid
classDiagram
  class Plugin {
    <<srf-engine>>
    type()* string
    description() string
  }
  class NavPlannerPlugin {
    <<srf-nav>>
    create_plan()*
  }
  class MoveItPlannerPlugin {
    <<srf-manipulation>>
    plan()*
  }
  class NavfnPlanner { <<srf-nav>> }
  class RRTConnectPlanner { <<srf-manipulation>> }
  class StraightPlanner { <<your app>> }
  Plugin <|-- NavPlannerPlugin
  Plugin <|-- MoveItPlannerPlugin
  NavPlannerPlugin <|-- NavfnPlanner
  NavPlannerPlugin <|-- StraightPlanner
  MoveItPlannerPlugin <|-- RRTConnectPlanner
  class PluginRegistry~T~ {
    add(type, factory)
    create(type)
    contains(type)
    names()
  }
  class PluginSlot~T~ {
    load(id, type)
    set(id or type)
    find(id)
    serve()
  }
  PluginSlot --> PluginRegistry : makes from
  PluginSlot o-- Plugin : keeps every loaded one
```

종류끼리는 이것 말고 묶지 않는다. 바퀴의 길과 팔의 궤적은 입력도 결과도 실패도 다르다.

## 내 플러그인 만들기

라이브러리의 종류를 상속받고, registry 에 `add` 하고, 그 registry 를 노드에 넘긴다. 이 플래너는 srf-nav 의 `tests/test_nav2_concurrency.cpp` 에서 빌드하고 돌려 본 코드다:

```cpp
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_nav/planners/planner_plugins.hpp"

namespace my_app {
class StraightPlanner final : public srf_nav::NavPlannerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override {
    NavPlannerPlugin::configure(node, name);
    step_ = node.declare_parameter<double>(name + ".step", 0.1, [](double value) { return value > 0.0; });
  }
  std::vector<std::pair<double, double>> create_plan(const srf_nav::Costmap& costmap, const srf_nav::Pose2& start, const srf_nav::Pose2& goal) override {
    const int count = std::max(1, static_cast<int>(std::ceil(std::hypot(goal.x - start.x, goal.y - start.y) / step_.value())));
    std::vector<std::pair<double, double>> points;
    for (int i = 0; i <= count; ++i) {
      const double t = static_cast<double>(i) / count;
      points.emplace_back(start.x + (goal.x - start.x) * t, start.y + (goal.y - start.y) * t);
      if (costmap.cost_at(points.back().first, points.back().second) >= srf_nav::LETHAL_OBSTACLE)
        throw srf_nav::PlannerError(srf_nav::ComputePathToPoseResult::NO_VALID_PATH, "something is on the straight line");
    }
    return points;
  }
  [[nodiscard]] std::string type() const override { return "my_app::StraightPlanner"; }
  [[nodiscard]] std::string description() const override { return "A straight line, or nothing"; }

 private:
  srf_engine::Parameter<double> step_;
};
}  // namespace my_app

srf_nav::PlannerRegistry registry = srf_nav::builtin_planners();
registry.add("my_app::StraightPlanner", [] { return std::make_unique<my_app::StraightPlanner>(); });
srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"StraightPlanner.step", 0.04}}, registry);
```

이제 목록에 나오고, `set_plugin`(아래)으로 고를 수 있다. 처음부터 쓰려면 파라미터 `planner_plugins` 와 `<id>.plugin` 에 적는다.

## 도는 중에 보고 바꾸기

| 서비스 | 요청 → 답 (`std_msgs/String`) |
|---|---|
| `<노드>/list_plugins` | (안 읽는다) → `{"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}` |
| `<노드>/set_plugin` | 불러온 id 또는 type → `{"ok": true}` 또는 `{"ok": false, "error": "…"}` |

이 서비스가 있는 노드: `planner_server`, `controller_server`(srf-nav), `moveit_planner`(srf-manipulation).

```bash
srf service call planner_server/set_plugin my_app::StraightPlanner
```

- 아직 안 불러온 type 을 고르면 그때 불러온다. id 는 클래스 이름(`StraightPlanner`)이고 파라미터는 `<id>.*` 이다. `moveit_planner` 에서는 type 이 그대로 id 다.
- 한 번 불러온 플러그인은 노드가 사는 동안 없애지 않는다. 그래서 옛 플러그인으로 하던 일은 안전하게 끝난다.
- 플러그인을 준비하지 못하면 답에 까닭이 오고, 지금 것이 그대로 남는다.
- 플러그인을 적은 목표(`planner_id`, `controller_id`)는 적은 것을 쓴다. 비워 둔 목표만 바꾼 것을 따른다.
- 고른 것은 저장되지 않는다. 다시 켜면 파라미터가 정한다.

srf-cartographer 는 한 노드에 자리가 여럿이라 `set_plugin` 에 `자리=이름` 을 준다([README](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md)). srf-control 은 registry 만 쓴다.

## 내 노드에 자리 만들기

```cpp
srf_engine::PluginRegistry<Shape> registry_;
srf_engine::PluginSlot<Shape> shapes_{*this, registry_, [this](Shape& shape, const std::string& id) { shape.configure(*this, id); }};

shapes_.load("A", "test::Square");  // 생성자에서. 처음 불러온 것이 지금 것이다
shapes_.serve();                    // <노드>/list_plugins · <노드>/set_plugin
Shape* shape = shapes_.find();      // 지금 것. 일 하나마다 다시 묻는다
```

registry 를 자리보다 먼저 선언한다. 준비하는 함수는 플러그인마다 한 번 불리고, 던져도 되고, 자기 노드의 서비스를 불러도 된다. `find` · `set` · 두 서비스는 어느 스레드에서 불러도 된다.
