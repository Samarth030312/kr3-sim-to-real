#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "kr3_gripper_sim/gripper_logic.hpp"

using namespace kr3_gripper_sim;
using moveit_msgs::msg::CollisionObject;
using shape_msgs::msg::SolidPrimitive;

namespace
{
CollisionObject obj(const std::string & id, double x, double y, double z,
                    uint8_t type = SolidPrimitive::BOX, std::vector<double> dims = {0.03, 0.03, 0.05})
{
  CollisionObject co;
  co.id = id;
  co.pose.position.x = x;
  co.pose.position.y = y;
  co.pose.position.z = z;
  co.pose.orientation.w = 1.0;
  SolidPrimitive p;
  p.type = type;
  p.dimensions.assign(dims.begin(), dims.end());
  geometry_msgs::msg::Pose ident;
  ident.orientation.w = 1.0;
  co.primitives = {p};
  co.primitive_poses = {ident};
  return co;
}

int run_cli(std::vector<std::string> args, std::string & out)
{
  std::vector<char *> argv;
  static std::string prog = "grip_force";
  argv.push_back(prog.data());
  for (auto & a : args) {argv.push_back(a.data());}
  return grip_force_main(static_cast<int>(argv.size()), argv.data(), out);
}
}  // namespace

TEST(GripForce, RoadmapExample37N)
{
  // m = 0.5 kg, a = 5 m/s^2, mu = 0.2, n = 2, S = 2  ->  37 N (roadmap Ch. 10)
  EXPECT_NEAR(required_grip_force(0.5, 5.0, 0.2, 2, 2.0), 37.0, 0.05);
}

TEST(GripForce, InputValidation)
{
  EXPECT_THROW(required_grip_force(0.5, 5.0, 0.0), std::invalid_argument);
  EXPECT_THROW(required_grip_force(-1.0), std::invalid_argument);
}

TEST(GripForce, PayloadBudget)
{
  PayloadBudget b{{{"adapter", 0.12}, {"gripper", 0.45}, {"fingers", 0.06}, {"cables", 0.05},
    {"part", 1.0}}};
  EXPECT_NEAR(b.total_kg(), 1.68, 1e-9);
  EXPECT_TRUE(b.ok());
  EXPECT_NEAR(b.margin_kg(), 0.32, 1e-9);
  EXPECT_FALSE((PayloadBudget{{{"heavy gripper", 1.2}, {"part", 1.0}}}).ok());
}

TEST(GripForce, CliExitCode)
{
  std::string out;
  EXPECT_EQ(run_cli({"--mass", "0.5"}, out), 0);
  EXPECT_NE(out.find("37.0 N"), std::string::npos) << out;
  EXPECT_EQ(run_cli({"--mass", "1.8", "--gripper-mass", "0.6"}, out), 1);
  EXPECT_NE(out.find("OVER"), std::string::npos);
  EXPECT_EQ(run_cli({}, out), 2);
  EXPECT_EQ(run_cli({"--mass", "abc"}, out), 2);
}

TEST(Grasp, Widths)
{
  SolidPrimitive box;
  box.type = SolidPrimitive::BOX;
  box.dimensions = {0.04, 0.03, 0.1};
  EXPECT_DOUBLE_EQ(*primitive_width(box), 0.03);
  SolidPrimitive cyl;
  cyl.type = SolidPrimitive::CYLINDER;
  cyl.dimensions = {0.05, 0.014};
  EXPECT_DOUBLE_EQ(*primitive_width(cyl), 0.028);
  SolidPrimitive cone;
  cone.type = SolidPrimitive::CONE;
  cone.dimensions = {0.05, 0.01};
  EXPECT_FALSE(primitive_width(cone).has_value());
}

TEST(Grasp, SelectNearestGraspable)
{
  std::vector<CollisionObject> objs{obj("far", 0.5, 0, 0.03), obj("near", 0.32, 0.005, 0.03),
    obj("table", 0.32, 0, 0.0, SolidPrimitive::BOX, {1.0, 0.8, 0.04})};
  auto c = select_object(objs, {0.32, 0.0, 0.03}, 0.05, 0.02);
  ASSERT_NE(c.object, nullptr);
  EXPECT_EQ(c.object->id, "near");
  EXPECT_DOUBLE_EQ(c.width, 0.03);
  EXPECT_NEAR(object_centre(*c.object)[1], 0.005, 1e-12);
}

TEST(Grasp, NothingInReachOrTooWide)
{
  std::vector<CollisionObject> wide{obj("wide", 0.32, 0, 0.03, SolidPrimitive::BOX, {0.06, 0.06, 0.05})};
  EXPECT_EQ(select_object(wide, {0.32, 0.0, 0.03}, 0.05, 0.02).object, nullptr);
  std::vector<CollisionObject> far{obj("a", 0.40, 0, 0.03)};
  EXPECT_EQ(select_object(far, {0.32, 0.0, 0.03}, 0.05, 0.02).object, nullptr);
}

TEST(Grasp, ObjectCentreComposesPrimitivePose)
{
  auto co = obj("rot", 0.1, 0.0, 0.0);
  co.pose.orientation.z = std::sqrt(0.5);  // 90 deg about z
  co.pose.orientation.w = std::sqrt(0.5);
  co.primitive_poses[0].position.x = 0.02;  // offset along object x -> world +y
  auto c = object_centre(co);
  EXPECT_NEAR(c[0], 0.1, 1e-9);
  EXPECT_NEAR(c[1], 0.02, 1e-9);
}

TEST(Grasp, UnsetQuaternionIsIdentity)
{
  auto co = obj("q0", 0.1, 0.2, 0.3);
  co.pose.orientation.w = 0.0;
  co.primitive_poses[0].position.z = 0.01;
  auto c = object_centre(co);
  EXPECT_NEAR(c[2], 0.31, 1e-12);
}
