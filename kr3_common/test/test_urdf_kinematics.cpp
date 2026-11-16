#include <gtest/gtest.h>

#include "kr3_common/urdf_kinematics.hpp"
#include "test_urdf_string.hpp"

using namespace kr3_common;

namespace
{
JointValues q(double a1, double a2, double a3, double a4, double a5, double a6)
{
  const double d[6] = {a1, a2, a3, a4, a5, a6};
  JointValues out;
  for (int i = 0; i < 6; ++i) {
    out["joint_a" + std::to_string(i + 1)] = deg2rad(d[i]);
  }
  return out;
}
}  // namespace

class Fk : public ::testing::Test
{
protected:
  UrdfKinematics kin{kr3_test_urdf()};
};

TEST_F(Fk, ZeroPoseIsStretched)
{
  EXPECT_TRUE(kin.fk(q(0, 0, 0, 0, 0, 0)).col(3).head(3).isApprox(Vec3(0.615, 0, 0.365), 1e-9));
}

TEST_F(Fk, KukaHome)
{
  EXPECT_TRUE(kin.fk(q(0, -90, 90, 0, 0, 0)).col(3).head(3).isApprox(Vec3(0.355, 0, 0.625), 1e-9));
}

TEST_F(Fk, A1PositiveIsClockwiseFromAbove)
{
  EXPECT_NEAR(kin.fk(q(90, 0, 0, 0, 0, 0))(1, 3), -0.615, 1e-9);
}

TEST_F(Fk, Tool0ZIsFlangeNormal)
{
  const Mat4 tf = kin.fk(q(10, -80, 70, 20, 30, 40));
  const Mat4 tt = kin.fk(q(10, -80, 70, 20, 30, 40), "base_link", "tool0");
  EXPECT_TRUE(tt.col(2).head(3).isApprox(tf.col(0).head(3), 1e-9));
}

TEST_F(Fk, ToolDownAtA5_90)
{
  const Mat4 t = kin.fk(q(0, -90, 90, 0, 90, 0), "base_link", "tool0");
  EXPECT_TRUE(t.col(2).head(3).isApprox(Vec3(0, 0, -1), 1e-9));
}

TEST_F(Fk, MimicAndPrismatic)
{
  JointValues qq = q(0, 0, 0, 0, 0, 0);
  qq["s"] = 0.02;
  EXPECT_TRUE(kin.fk(qq, "tool0", "slider").col(3).head(3).isApprox(Vec3(0, 0.02, 0), 1e-12));
  EXPECT_TRUE(kin.fk(qq, "tool0", "slider2").col(3).head(3).isApprox(Vec3(0, -0.02, 0), 1e-12));
}

TEST_F(Fk, MovableJointsAndLimits)
{
  const std::vector<std::string> expected{"joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                          "joint_a5", "joint_a6", "s"};
  EXPECT_EQ(kin.movable_joints(), expected);
  EXPECT_TRUE(kin.within_limits(q(0, -90, 90, 0, 0, 0)));
  EXPECT_FALSE(kin.within_limits(q(0, 60, 0, 0, 0, 0)));
}

TEST_F(Fk, BadChainAndUnknownLink)
{
  EXPECT_THROW(kin.chain("flange", "base_link"), std::out_of_range);
  EXPECT_THROW(kin.fk({}, "base_link", "nope"), std::out_of_range);
}

TEST_F(Fk, SiblingFrames)
{
  // KUKA 'base' is a sibling of the arm chain: FK must still work
  EXPECT_TRUE(kin.fk(q(0, 0, 0, 0, 0, 0), "base", "flange").col(3).head(3)
              .isApprox(Vec3(0.615, 0, 0.365), 1e-9));
}

TEST(UrdfParse, MalformedThrows)
{
  EXPECT_THROW(UrdfKinematics("<robot"), std::runtime_error);
  EXPECT_THROW(UrdfKinematics("<notarobot/>"), std::runtime_error);
}
