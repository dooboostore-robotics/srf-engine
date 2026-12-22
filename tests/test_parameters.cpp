#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"

#include "test_framework.hpp"

SRF_TEST(parameter_defaults_type_and_validator) {
  srf_engine::ParameterManager manager;
  auto value = manager.declare<double>("node", "speed", 1.5, [](double item) { return item > 0.0; });
  CHECK_NEAR(1.5, value.value(), 1e-12);
  value.set(2.0);
  CHECK_NEAR(2.0, value.value(), 1e-12);
  CHECK_THROWS_AS(value.set(-1.0), srf_engine::ParameterRejectedError);
  CHECK_THROWS_AS(manager.set("node", "speed", std::int64_t{3}), srf_engine::ParameterTypeError);
  CHECK_THROWS_AS(manager.get("node", "missing"), srf_engine::ParameterNotDeclaredError);
  CHECK_THROWS_AS(manager.declare<double>("node", "speed", 2.0), srf_engine::ParameterAlreadyDeclaredError);
}

SRF_TEST(parameter_overrides_precedence) {
  srf_engine::ParameterManager::Overrides overrides;
  overrides["node"]["value"] = static_cast<std::int64_t>(7);
  srf_engine::ParameterManager manager(overrides);
  manager.set_node_overrides("node", {{"value", static_cast<std::int64_t>(5)}});
  auto value = manager.declare<std::int64_t>("node", "value", std::int64_t{1});
  CHECK_EQ(std::int64_t{7}, value.value());
}

SRF_TEST(parameter_on_change_and_events) {
  srf_engine::ParameterManager manager;
  std::vector<srf_engine::ParameterEvent> events;
  manager.set_event_callback([&](const srf_engine::ParameterEvent& event) { events.push_back(event); });
  double observed = 0.0;
  auto value = manager.declare<double>(
      "node", "value", 1.0, {}, [&](double next) { observed = next; });
  value.set(2.5);
  CHECK_NEAR(2.5, observed, 1e-12);
  CHECK_EQ(2u, events.size());
  if (events.size() == 2) {
    CHECK(events[0].declared);
    CHECK(!events[1].declared);
    CHECK(events[1].old_value.has_value());
  }
}

SRF_TEST(parameter_vectors_and_strings) {
  srf_engine::ParameterManager manager;
  auto diagonal = manager.declare<std::vector<double>>("node", "diag", {1.0, 2.0, 3.0});
  CHECK_EQ(3u, diagonal.value().size());
  auto text = manager.declare<std::string>("node", "frame", "odom");
  CHECK_EQ(std::string("odom"), text.value());
  CHECK_THROWS_AS(manager.set("node", "diag", std::vector<std::int64_t>{1}), srf_engine::ParameterTypeError);
  std::string reason;  // yaml 의 따옴표 없는 0.15 는 숫자다: 오류가 고치는 법을 말한다
  try {
    manager.set("node", "frame", 0.15);
  } catch (const srf_engine::ParameterTypeError& error) {
    reason = error.what();
  }
  CHECK(reason.find("'0.15'") != std::string::npos);
}

SRF_TEST(node_accepts_int_parameters) {
  srf_engine::Context context;
  srf_engine::Node node(context, "int_parameter");
  auto count = node.declare_parameter("count", 3);
  CHECK_EQ(std::int64_t{3}, count.value());
  node.set_parameter("count", 7);
  CHECK_EQ(std::int64_t{7}, count.value());
  CHECK_THROWS_AS(node.set_parameter("count", 7.5), srf_engine::ParameterTypeError);
}

SRF_TEST(parameter_unused_overrides) {
  srf_engine::ParameterManager::Overrides overrides;
  overrides["node"]["typo"] = true;
  overrides["node"]["used"] = static_cast<std::int64_t>(1);
  srf_engine::ParameterManager manager(overrides);
  (void)manager.declare<std::int64_t>("node", "used", std::int64_t{0});
  const auto unused = manager.unused_overrides();
  CHECK_EQ(1u, unused.size());
  if (!unused.empty()) {
    CHECK_EQ(std::string("node.typo"), unused[0]);
  }
}
