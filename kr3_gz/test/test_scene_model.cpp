#include <gtest/gtest.h>

#include <cmath>

#include <shape_msgs/msg/solid_primitive.hpp>

#include "kr3_gz/scene_model.hpp"

using kr3_gz::ModelParams;
using moveit_msgs::msg::CollisionObject;
using shape_msgs::msg::SolidPrimitive;

namespace
{
CollisionObject box(const std::string & id, double x, double y, double z)
{
  CollisionObject co;
  co.id = id;
  SolidPrimitive p;
  p.type = SolidPrimitive::BOX;
  p.dimensions = {x, y, z};
  co.primitives.push_back(p);
  co.primitive_poses.resize(1);
  co.primitive_poses[0].orientation.w = 1.0;
  co.pose.orientation.w = 1.0;
  return co;
}
}  // namespace

TEST(SceneModel, GripperSizedPartsAreDynamicFixturesStatic)
{
  const ModelParams mp;
  EXPECT_TRUE(kr3_gz::is_dynamic(box("block", 0.03, 0.03, 0.05), mp));
  EXPECT_FALSE(kr3_gz::is_dynamic(box("table", 1.0, 0.8, 0.04), mp));
  EXPECT_FALSE(kr3_gz::is_dynamic(box("tray", 0.16, 0.40, 0.005), mp));
  CollisionObject cyl;
  SolidPrimitive c;
  c.type = SolidPrimitive::CYLINDER;
  c.dimensions = {0.05, 0.014};
  cyl.primitives.push_back(c);
  EXPECT_TRUE(kr3_gz::is_dynamic(cyl, mp));
  EXPECT_NEAR(kr3_gz::mass_of(cyl, mp), 700.0 * M_PI * 0.014 * 0.014 * 0.05, 1e-12);
}

TEST(SceneModel, MassAndSdf)
{
  const ModelParams mp;
  const auto b = box("block_2", 0.03, 0.03, 0.05);
  EXPECT_NEAR(kr3_gz::mass_of(b, mp), 700.0 * 0.03 * 0.03 * 0.05, 1e-12);  // 31.5 g
  const std::string dyn = kr3_gz::sdf_for(b, true, mp);
  EXPECT_NE(dyn.find("<model name=\"block_2\">"), std::string::npos);
  EXPECT_NE(dyn.find("<static>false</static>"), std::string::npos);
  EXPECT_NE(dyn.find("<inertial>"), std::string::npos);
  EXPECT_NE(dyn.find("<size>0.03 0.03 0.05</size>"), std::string::npos);
  EXPECT_NE(dyn.find("<mu>0.8</mu>"), std::string::npos);
  const std::string st = kr3_gz::sdf_for(box("table", 1.0, 0.8, 0.04), false, mp);
  EXPECT_NE(st.find("<static>true</static>"), std::string::npos);
  EXPECT_EQ(st.find("<inertial>"), std::string::npos);
  EXPECT_TRUE(kr3_gz::sdf_for(CollisionObject(), true, mp).empty());
  const std::string carried = kr3_gz::sdf_for(b, false, mp, false);  // carried copy: visual only
  EXPECT_EQ(carried.find("<collision"), std::string::npos);
  EXPECT_NE(carried.find("<visual"), std::string::npos);
}

TEST(SceneModel, WorldPoseComposesPrimitivePose)
{
  auto b = box("b", 0.03, 0.03, 0.05);
  b.pose.position.x = 0.3;
  b.primitive_poses[0].position.z = 0.02;
  const auto p = kr3_gz::world_pose(b);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->p[0], 0.3, 1e-12);
  EXPECT_NEAR(p->p[2], 0.02, 1e-12);
  EXPECT_NEAR(p->q[3], 1.0, 1e-12);
  kr3_gz::Pose a, c;
  c.p = {0.003, 0.004, 0.0};
  EXPECT_NEAR(kr3_gz::distance(a, c), 0.005, 1e-12);
}
