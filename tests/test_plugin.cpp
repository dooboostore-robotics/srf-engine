// 플러그인 표와 슬롯: 처음 것 · 바꾸기 · 서비스 둘 · 준비가 던질 때 · 준비 안에서 자기 서비스 · 쓰는 중에 바꾸기
#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/plugin/plugin.hpp"
#include "srf_engine/plugin/plugin_registry.hpp"
#include "srf_engine/plugin/plugin_slot.hpp"
#include "test_framework.hpp"

namespace {

using srf_engine::Json;
using srf_engine::msgs::String;

struct Shape : srf_engine::Plugin {
  virtual void configure(srf_engine::Node& node, const std::string& id) { size = node.declare_parameter<std::int64_t>(id + ".size", std::int64_t{1}).value(); }
  [[nodiscard]] virtual std::int64_t area() const = 0;
  std::int64_t size = 0;
};
struct Square : Shape {
  std::int64_t area() const override { return size * size; }
  std::string type() const override { return "test::Square"; }
  std::string description() const override { return "a square"; }
};
struct Line : Shape {
  std::int64_t area() const override { return 0; }
  std::string type() const override { return "test::Line"; }
};
struct Broken : Line {
  void configure(srf_engine::Node&, const std::string&) override { throw std::runtime_error("no such device"); }
  std::string type() const override { return "test::Broken"; }
};
// 준비하는 동안 자기 노드의 서비스를 부른다
struct Curious : Line {
  void configure(srf_engine::Node& node, const std::string&) override {
    seen = node.call_service<String, String>(node.name() + "/list_plugins", {}).data;
    (void)node.call_service<String, String>(node.name() + "/set_plugin", {"A"});
  }
  std::string type() const override { return "test::Curious"; }
  std::string seen;
};

srf_engine::PluginRegistry<Shape> shapes() {
  srf_engine::PluginRegistry<Shape> registry;
  registry.add("test::Square", [] { return std::make_unique<Square>(); });
  registry.add("test::Line", [] { return std::make_unique<Line>(); });
  registry.add("test::Broken", [] { return std::make_unique<Broken>(); });
  registry.add("test::Curious", [] { return std::make_unique<Curious>(); });
  return registry;
}

struct ShapeNode : srf_engine::Node {
  explicit ShapeNode(srf_engine::Context& context) : Node(context, "shapes", {{"A.size", std::int64_t{3}}}) {
    slot.load("B", "test::Line");
    slot.load("A", "test::Square");
    slot.serve();
  }
  ~ShapeNode() override { shutdown(); }
  std::string ask(const std::string& service, const std::string& text = {}) { return call_service<String, String>("shapes/" + service, {text}).data; }
  srf_engine::PluginRegistry<Shape> registry = shapes();
  srf_engine::PluginSlot<Shape> slot{*this, registry, [this](Shape& shape, const std::string& id) { shape.configure(*this, id); }};
};

}  // namespace

SRF_TEST(plugin_registry_makes_what_was_added) {
  const auto registry = shapes();
  CHECK(registry.names() == (std::vector<std::string>{"test::Broken", "test::Curious", "test::Line", "test::Square"}));
  CHECK(registry.contains("test::Line") && !registry.contains("Line"));
  CHECK_EQ(std::string("a square"), registry.create("test::Square")->description());
  CHECK_EQ(std::string("test::Line"), registry.create("test::Line")->description());  // 안 적으면 type
  CHECK(registry.create("nothing") == nullptr);
}

SRF_TEST(plugin_slot_switches_and_keeps_what_works) {
  srf_engine::Context context;
  ShapeNode node(context);
  CHECK(node.slot.find() == node.slot.find("B"));  // 처음 부른 것
  CHECK(node.slot.find("test::Curious") == nullptr);
  CHECK_EQ(std::string(R"({"ok":true})"), node.ask("set_plugin", "A"));
  Shape* const square = node.slot.find();
  CHECK_EQ(9, square->area());  // 자기 파라미터 (A.size)
  CHECK_EQ(std::string(R"({"current":"A","loaded":[{"id":"A","type":"test::Square","description":"a square"},{"id":"B","type":"test::Line","description":"test::Line"}],)"
                       R"("available":[{"type":"test::Broken","description":"test::Broken"},{"type":"test::Curious","description":"test::Curious"},{"type":"test::Line","description":"test::Line"},{"type":"test::Square","description":"a square"}]})"),
           node.ask("list_plugins"));

  CHECK_EQ(std::string(R"({"ok":false,"error":"unknown plugin: Nope"})"), node.ask("set_plugin", "Nope"));
  CHECK_EQ(std::string(R"({"ok":false,"error":"no such device"})"), node.ask("set_plugin", "test::Broken"));
  CHECK(node.slot.find() == square && node.slot.find("Broken") == nullptr);

  CHECK_EQ(std::string(R"({"ok":true})"), node.ask("set_plugin", "test::Line"));  // 안 불러온 type: id 는 클래스 이름, 그때 준비한다
  CHECK(node.slot.find() == node.slot.find("Line"));
  CHECK_EQ(1, node.slot.find()->size);
  CHECK_EQ(std::string(R"({"ok":true})"), node.ask("set_plugin", "test::Line"));  // 다시 골라도 하나
  CHECK(node.slot.ids() == (std::vector<std::string>{"A", "B", "Line"}));
  CHECK(node.slot.find("A") == square);  // 바꿔도 없애지 않는다
}

SRF_TEST(plugin_slot_a_plugin_may_call_the_services_while_it_is_prepared) {
  srf_engine::Context context;
  ShapeNode node(context);
  CHECK_EQ(std::string(R"({"ok":true})"), node.ask("set_plugin", "test::Curious"));
  const auto* curious = dynamic_cast<Curious*>(node.slot.find());
  CHECK(curious != nullptr && curious->seen.rfind(R"({"current":"B")", 0) == 0);
}

// 한 박자 동안 포인터를 쥐고 쓰는 스레드 (제어기) 와 여럿이 바꾸는 서비스. TSan 으로도 돈다
SRF_TEST(plugin_slot_switches_while_it_is_used) {
  srf_engine::Context context;
  ShapeNode node(context);
  std::atomic<bool> stop{false};
  std::atomic<int> wrong{0};
  std::thread user([&] {
    while (!stop) {
      const Shape* shape = node.slot.find();
      std::this_thread::yield();
      if (shape == nullptr || (shape->area() != 9 && shape->area() != 0)) ++wrong;
    }
  });
  std::vector<std::thread> people;
  for (int i = 0; i < 3; ++i)
    people.emplace_back([&] {
      for (int turn = 0; turn < 100; ++turn) {
        for (const char* wanted : {"A", "test::Line", "B"}) if (node.ask("set_plugin", wanted) != R"({"ok":true})") ++wrong;
        if (!Json::parse(node.ask("list_plugins"))) ++wrong;
      }
    });
  for (auto& one : people) one.join();
  stop = true;
  user.join();
  CHECK_EQ(0, wrong.load());
  CHECK_EQ(std::size_t{3}, node.slot.ids().size());
}
