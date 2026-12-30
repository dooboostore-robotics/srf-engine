#include <cmath>
#include <string>

#include "srf_engine/urdf.hpp"

#include "test_framework.hpp"

namespace {
const char* kUrdf = R"(
<robot name="test_bot">
  <material name="blue"><color rgba="0.0 0.0 0.8 1.0"/></material>
  <link name="base_footprint"/>
  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.01" rpy="0 0 0"/>
  </joint>
  <link name="base_link">
    <collision>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry><box size="0.2 0.2 0.1"/></geometry>
    </collision>
  </link>
  <joint name="wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_link"/>
    <origin xyz="0 0.1 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit effort="2.5" velocity="3"/>
  </joint>
  <link name="wheel_link">
    <visual>
      <geometry><cylinder radius="0.03" length="0.02"/></geometry>
      <material name="blue"/>
    </visual>
  </link>
  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="base_scan"/>
    <origin xyz="-0.05 0 0.12" rpy="0 0 0"/>
  </joint>
  <link name="base_scan"/>
</robot>
)";
}

SRF_TEST(urdf_parses_tree_and_geometry) {
  const srf_engine::UrdfRobot robot = srf_engine::parse_urdf(kUrdf);
  CHECK_EQ(std::string("test_bot"), robot.name);
  CHECK_EQ(std::string("base_footprint"), robot.root);
  CHECK_EQ(4u, robot.links.size());
  CHECK_EQ(3u, robot.joints.size());
  CHECK_EQ(1u, robot.materials.size());
  const auto* base = robot.find_link("base_link");
  CHECK(base != nullptr);
  if (base != nullptr) {
    CHECK_EQ(1u, base->collisions.size());
    CHECK(base->collisions[0].geometry.type == srf_engine::UrdfGeometryType::Box);
    CHECK_NEAR(0.2, base->collisions[0].geometry.size[0], 1e-12);
  }
  const auto* wheel = robot.find_link("wheel_link");
  CHECK(wheel != nullptr);
  if (wheel != nullptr) {
    CHECK_EQ(1u, wheel->visuals.size());
    CHECK(wheel->visuals[0].geometry.type == srf_engine::UrdfGeometryType::Cylinder);
    CHECK_NEAR(0.03, wheel->visuals[0].geometry.radius, 1e-12);
  }
  bool found_movable = false;
  for (const auto& joint : robot.joints) {
    if (joint.name == "wheel_joint") {
      found_movable = joint.movable();
      CHECK_NEAR(2.5, joint.effort, 1e-12);
    } else {
      CHECK_NEAR(0.0, joint.effort, 1e-12);  // 적지 않았다
    }
  }
  CHECK(found_movable);
}

SRF_TEST(urdf_inline_visual_material_color) {
  // visual 안에 색을 직접 적은 재질도 읽고, 같은 이름의 최상위 재질이 우선한다.
  const auto robot = srf_engine::parse_urdf(R"(
<robot name="m">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="a">
    <visual><geometry><box size="1 1 1"/></geometry><material name="teal"><color rgba="0.1 0.5 0.55 1"/></material></visual>
    <visual><geometry><box size="1 1 1"/></geometry><material name="grey"><color rgba="0 0 0 1"/></material></visual>
    <visual><geometry><box size="1 1 1"/></geometry><material name="grey"/></visual>
  </link>
</robot>)");
  CHECK_EQ(2u, robot.materials.size());
  CHECK(std::abs(robot.materials.at("teal")[1] - 0.5) < 1e-9);
  CHECK(std::abs(robot.materials.at("grey")[0] - 0.5) < 1e-9);
}

SRF_TEST(urdf_mass_of_a_link) {
  const auto robot = srf_engine::parse_urdf(R"(
<robot name="x">
  <link name="a"><inertial><origin xyz="0.1 0 -0.2" rpy="0 0 0"/><mass value="1.5"/></inertial></link>
  <link name="b"/>
  <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
</robot>)");
  CHECK(std::abs(robot.links[0].mass - 1.5) < 1e-9);
  CHECK(std::abs(robot.links[0].center_of_mass[0] - 0.1) < 1e-9 && std::abs(robot.links[0].center_of_mass[2] + 0.2) < 1e-9);
  CHECK(robot.links[1].mass == 0.0);
}

SRF_TEST(urdf_xacro_namespace_substitution) {
  const std::string text = R"(<robot name="x"><link name="${robot_name}base"/></robot>)";
  const auto robot = srf_engine::parse_urdf(text, {{"robot_name", "tb3_"}});
  CHECK_EQ(std::string("tb3_base"), robot.links[0].name);
  CHECK_THROWS_AS(srf_engine::parse_urdf(text), srf_engine::UrdfError);
}

SRF_TEST(urdf_validation_errors) {
  CHECK_THROWS_AS(srf_engine::parse_urdf("<not_robot/>"), srf_engine::UrdfError);
  CHECK_THROWS_AS(srf_engine::parse_urdf("<robot name='x'></robot>"), srf_engine::UrdfError);
  CHECK_THROWS_AS(srf_engine::parse_urdf(R"(
<robot name="x">
  <link name="a"/>
  <link name="a"/>
</robot>)"),
                  srf_engine::UrdfError);
  CHECK_THROWS_AS(srf_engine::parse_urdf(R"(
<robot name="x">
  <link name="a"/>
  <link name="b"/>
  <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
  <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
</robot>)"),
                  srf_engine::UrdfError);
  CHECK_THROWS_AS(srf_engine::parse_urdf(R"(
<robot name="x">
  <link name="a"/>
  <joint name="j" type="fixed"><parent link="a"/><child link="missing"/></joint>
</robot>)"),
                  srf_engine::UrdfError);
}
