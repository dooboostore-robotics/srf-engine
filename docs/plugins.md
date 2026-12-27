English · [한국어](plugins_KO.md)

# Plugins

> **Summary**: a part of a node that can be swapped (a planner, a controller) is a plugin. srf-engine gives the common base, a library decides what one kind must do, and an app adds its own. The one in use is changed by a service while the app runs.

## Three layers

| Layer | Has | Example |
|---|---|---|
| srf-engine (`srf_engine/plugin.hpp`) | `Plugin` (a name and one line about itself), `PluginRegistry<T>` (name → factory), `PluginSlot<T>` (the loaded ones and the current one) | |
| A library | A kind: a class derived from `Plugin` with the functions its node calls, and the built-in ones | srf-nav `NavPlannerPlugin` · `NavControllerPlugin`, srf-manipulation `MoveItPlannerPlugin` · `MoveItKinematicsPlugin` · `MoveItControllerManagerPlugin` |
| An app | Its own class derived from the library's kind, added to the registry | `my_app::StraightPlanner` below |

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

The kinds share nothing else: a wheel path and an arm trajectory have different inputs, results and failures.

## Your own plugin

Derive from the library's kind, `add` it to the registry, pass the registry to the node. This planner is built and run in srf-nav's `tests/test_nav2_concurrency.cpp`:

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

It is now in the list and can be chosen with `set_plugin` (below) or, from the start, with the parameters `planner_plugins` and `<id>.plugin`.

## Listing and switching while it runs

| Service | Request → Reply (`std_msgs/String`) |
|---|---|
| `<node>/list_plugins` | (ignored) → `{"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}` |
| `<node>/set_plugin` | a loaded id, or a type → `{"ok": true}` or `{"ok": false, "error": "…"}` |

Nodes that have them: `planner_server`, `controller_server` (srf-nav), `moveit_planner` (srf-manipulation).

```bash
srf service call planner_server/set_plugin my_app::StraightPlanner
```

- A type that is not loaded yet is loaded then. Its id is the class name (`StraightPlanner`), and its parameters are `<id>.*`. In `moveit_planner` the id is the type itself.
- Loaded plugins are never destroyed while the node lives, so work that is running on the old one finishes safely.
- When a plugin cannot be prepared, the reply says why and the current one stays.
- A goal that names its plugin (`planner_id`, `controller_id`) uses that one. Only goals that leave it empty follow the switch.
- The choice is not saved: after a restart the parameters decide again.

srf-cartographer has several slots in one node, so its `set_plugin` takes `slot=name` ([its README](https://github.com/dooboostore-robotics/srf-cartographer#plugins-swappable)). srf-control uses only the registry.

## A slot in your own node

```cpp
srf_engine::PluginRegistry<Shape> registry_;
srf_engine::PluginSlot<Shape> shapes_{*this, registry_, [this](Shape& shape, const std::string& id) { shape.configure(*this, id); }};

shapes_.load("A", "test::Square");  // in the constructor; the first one loaded is the current one
shapes_.serve();                    // <node>/list_plugins · <node>/set_plugin
Shape* shape = shapes_.find();      // the current one, asked again for every piece of work
```

Declare the registry before the slot. The function that prepares a plugin runs once per plugin and may throw; it may also call services of its own node. Threads: `find`, `set` and both services can be called from any thread.
