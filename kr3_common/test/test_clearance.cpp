#include <gtest/gtest.h>

#include <cmath>

#include "kr3_common/clearance.hpp"
#include "test_urdf_string.hpp"

using namespace kr3_common;

namespace
{
JointValues q(double a1, double a2, double a3, double a4, double a5, double a6)
{
  const double d[6] = {a1, a2, a3, a4, a5, a6};
  JointValues out;
  for (int i = 0; i < 6; ++i) out["joint_a" + std::to_string(i + 1)] = deg2rad(d[i]);
  return out;
}
Box box(double cx, double cy, double cz, double sx, double sy, double sz, double yaw = 0.0)
{
  Box b;
  b.id = "b";
  b.center = Vec3(cx, cy, cz);
  b.size = Vec3(sx, sy, sz);
  b.yaw = yaw;
  return b;
}
}  // namespace

TEST(Clearance, PointBoxSignedDistance)
{
  const Box b = box(0, 0, 0, 2, 2, 2);
  EXPECT_NEAR(point_box_distance(Vec3(3, 0, 0), b), 2.0, 1e-12);          // face
  EXPECT_NEAR(point_box_distance(Vec3(2, 2, 1), b), std::sqrt(2.0), 1e-12);  // edge
  EXPECT_NEAR(point_box_distance(Vec3(0.5, 0, 0), b), -0.5, 1e-12);       // inside
  // a 45 deg yaw brings the corner towards +x: sqrt(2) from the centre instead of 1
  EXPECT_NEAR(point_box_distance(Vec3(2, 0, 0), box(0, 0, 0, 2, 2, 2, M_PI / 4)), 2.0 - std::sqrt(2.0), 1e-12);
}

TEST(Clearance, CapsuleTakesTheClosestPointAndItsRadius)
{
  Capsule c;
  c.a = Vec3(-1, 0, 1);
  c.b = Vec3(1, 0, 0.5);  // slopes down to 0.5 above the box top (z = 0)
  c.radius = 0.1;
  EXPECT_NEAR(capsule_box_clearance(c, box(0.5, 0, -0.5, 1, 1, 1)), 0.5 - 0.1, 1e-3);
  c.b = Vec3(1, 0, -0.2);  // into the box
  EXPECT_LT(capsule_box_clearance(c, box(0.5, 0, -0.5, 1, 1, 1)), 0.0);
}

TEST(Clearance, ArmAtHomeAgainstAWallInFrontAndTheTable)
{
  const UrdfKinematics kin{kr3_test_urdf()};
  const auto qh = q(0, -90, 90, 0, 90, 0);
  const auto caps = arm_capsules(kin, qh, kr3_segments());
  ASSERT_EQ(caps.size(), 4u);
  // upper arm: A2 axis (20 mm, 0, 345 mm) straight up to A3 at 605 mm
  EXPECT_TRUE(caps[0].a.isApprox(Vec3(0.020, 0, 0.345), 1e-9));
  EXPECT_TRUE(caps[0].b.isApprox(Vec3(0.020, 0, 0.605), 1e-9));
  // a wall 10 mm in front of the most forward capsule surface
  double front = -1e9;
  for (const auto & c : caps) front = std::max(front, std::max(c.a.x(), c.b.x()) + c.radius);
  const auto hit = min_clearance(caps, box(front + 0.01 + 0.05, 0, 0.3, 0.1, 2, 2));
  EXPECT_NEAR(hit.clearance, 0.01, 1e-6);
  // the table top (z = 0): the lowest capsule surface decides
  double low = 1e9;
  for (const auto & c : caps) low = std::min(low, std::min(c.a.z(), c.b.z()) - c.radius);
  EXPECT_NEAR(min_clearance(caps, box(0.2, 0, -0.02, 1.0, 0.8, 0.04)).clearance, low, 1e-6);
}

TEST(Clearance, ToolOffsetEndsTheToolCapsuleAtTheTcp)
{
  const UrdfKinematics kin{kr3_test_urdf()};
  const auto qh = q(0, -90, 90, 0, 90, 0);
  const Vec3 off(0.0367, 0.0002, 0.0324);  // TOOL_DATA[1] "HO1" of the cell (2026-11-09), flange frame
  const auto caps = arm_capsules(kin, qh, kr3_segments("flange", 0.04, off));
  const Mat4 f = kin.fk(qh, "base_link", "flange");
  EXPECT_TRUE(caps[3].a.isApprox(f.block<3, 1>(0, 3), 1e-12));
  EXPECT_TRUE(caps[3].b.isApprox(f.block<3, 3>(0, 0) * off + f.block<3, 1>(0, 3), 1e-12));
  EXPECT_NEAR((caps[3].b - caps[3].a).norm(), off.norm(), 1e-12);
}
