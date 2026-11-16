// KUKA <-> ROS frame conventions. Write it once, test it, use it everywhere.
//
// KUKA reports orientation as A, B, C [deg]: rotation about Z (A), then the new Y (B),
// then the new X (C) -- intrinsic Z-Y'-X''. That equals R = Rz(A) * Ry(B) * Rx(C).
// ROS RPY (URDF rpy) is roll about fixed X, pitch about fixed Y, yaw about fixed Z,
// which is the SAME matrix R = Rz(yaw) * Ry(pitch) * Rx(roll).
// So: A = yaw, B = pitch, C = roll (degrees vs radians). Positions: KUKA mm, ROS m.
// The classic bug is passing (A, B, C) as (roll, pitch, yaw). Do not.
#pragma once

#include <array>

#include <Eigen/Dense>

namespace kr3_common
{

using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Vec3 = Eigen::Vector3d;
/// Quaternion stored as (x, y, z, w), as in ROS messages.
using Quat = std::array<double, 4>;

struct Rpy { double roll, pitch, yaw; };          // radians
struct Abc { double a, b, c; };                   // degrees
struct KukaFrame { double x, y, z, a, b, c; };    // mm, degrees

constexpr double kPi = 3.14159265358979323846;
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

Mat3 rot_x(double a);
Mat3 rot_y(double a);
Mat3 rot_z(double a);

/// URDF/ROS fixed-axis roll-pitch-yaw [rad] -> rotation.
Mat3 rpy_to_matrix(double roll, double pitch, double yaw);
/// Rotation -> roll, pitch, yaw [rad]; pitch in [-pi/2, pi/2]; gimbal lock folds into yaw.
Rpy matrix_to_rpy(const Mat3 & r);

/// KUKA A, B, C [deg] -> rotation.
Mat3 abc_to_matrix(double a_deg, double b_deg, double c_deg);
Abc matrix_to_abc(const Mat3 & r);
Rpy abc_to_rpy(double a_deg, double b_deg, double c_deg);
Abc rpy_to_abc(double roll, double pitch, double yaw);

/// Rotation -> quaternion (x, y, z, w) with w >= 0.
Quat matrix_to_quaternion(const Mat3 & r);
Mat3 quaternion_to_matrix(const Quat & q);
Quat abc_to_quaternion(double a_deg, double b_deg, double c_deg);
Abc quaternion_to_abc(const Quat & q);

/// KUKA FRAME {X,Y,Z,A,B,C} (mm, deg) -> 4x4 homogeneous transform in metres.
Mat4 kuka_frame_to_matrix(const KukaFrame & f);
KukaFrame matrix_to_kuka_frame(const Mat4 & t);

/// Angle of the relative rotation a^T b [deg] (orientation error metric).
double rotation_angle_deg(const Mat3 & a, const Mat3 & b);

}  // namespace kr3_common
