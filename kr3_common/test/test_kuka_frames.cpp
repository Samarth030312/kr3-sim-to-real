#include <gtest/gtest.h>

#include <random>

#include "kr3_common/kuka_frames.hpp"

using namespace kr3_common;

namespace
{
std::mt19937 rng(42);
double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
}  // namespace

TEST(KukaFrames, AbcEqualsRpyReordered)
{
  for (int i = 0; i < 200; ++i) {
    const double a = uni(-180, 180), b = uni(-89, 89), c = uni(-180, 180);
    const Rpy r = abc_to_rpy(a, b, c);
    EXPECT_TRUE(abc_to_matrix(a, b, c).isApprox(rpy_to_matrix(r.roll, r.pitch, r.yaw), 1e-12));
  }
}

TEST(KukaFrames, AbcRoundtrip)
{
  for (int i = 0; i < 500; ++i) {
    const double a = uni(-179, 179), b = uni(-89, 89), c = uni(-179, 179);
    const Abc back = matrix_to_abc(abc_to_matrix(a, b, c));
    EXPECT_NEAR(back.a, a, 1e-7);
    EXPECT_NEAR(back.b, b, 1e-7);
    EXPECT_NEAR(back.c, c, 1e-7);
  }
}

TEST(KukaFrames, QuaternionRoundtrip)
{
  for (int i = 0; i < 500; ++i) {
    const double a = uni(-179, 179), b = uni(-89, 89), c = uni(-179, 179);
    const Quat q = abc_to_quaternion(a, b, c);
    EXPECT_NEAR(std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), 1.0, 1e-12);
    EXPECT_GE(q[3], 0.0);
    EXPECT_TRUE(quaternion_to_matrix(q).isApprox(abc_to_matrix(a, b, c), 1e-9));
  }
}

TEST(KukaFrames, KnownValues)
{
  EXPECT_TRUE((abc_to_matrix(90, 0, 0) * Vec3::UnitX()).isApprox(Vec3::UnitY(), 1e-12));
  const Quat q = abc_to_quaternion(0, 0, 180);  // tool pointing down
  EXPECT_NEAR(q[0], 1.0, 1e-9);
  EXPECT_NEAR(q[1], 0.0, 1e-9);
  EXPECT_NEAR(q[2], 0.0, 1e-9);
  EXPECT_NEAR(q[3], 0.0, 1e-9);
}

TEST(KukaFrames, WrongOrderIsDetected)
{
  // Passing (A,B,C) as (roll,pitch,yaw) is the classic bug: it must differ.
  const Mat3 wrong = rpy_to_matrix(deg2rad(30), deg2rad(20), deg2rad(10));
  EXPECT_FALSE(wrong.isApprox(abc_to_matrix(30, 20, 10), 1e-6));
}

TEST(KukaFrames, GimbalLockStillReconstructsMatrix)
{
  const Mat3 r = abc_to_matrix(40, 90, 10);
  const Abc abc = matrix_to_abc(r);
  EXPECT_TRUE(abc_to_matrix(abc.a, abc.b, abc.c).isApprox(r, 1e-9));
}

TEST(KukaFrames, KukaFrameMmToM)
{
  const Mat4 t = kuka_frame_to_matrix({100, -200, 300, 0, 0, 0});
  EXPECT_TRUE(t.col(3).head(3).isApprox(Vec3(0.1, -0.2, 0.3)));
  const KukaFrame f = matrix_to_kuka_frame(t);
  EXPECT_NEAR(f.x, 100, 1e-9);
  EXPECT_NEAR(f.y, -200, 1e-9);
  EXPECT_NEAR(f.z, 300, 1e-9);
}

TEST(KukaFrames, RotationAngle)
{
  EXPECT_NEAR(rotation_angle_deg(Mat3::Identity(), abc_to_matrix(0, 0, 5)), 5.0, 1e-9);
}

TEST(KukaFrames, ZeroQuaternionThrows)
{
  EXPECT_THROW(quaternion_to_matrix({0, 0, 0, 0}), std::invalid_argument);
}
