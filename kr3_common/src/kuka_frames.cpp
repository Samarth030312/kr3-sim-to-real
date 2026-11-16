#include "kr3_common/kuka_frames.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kr3_common
{

Mat3 rot_x(double a)
{
  const double c = std::cos(a), s = std::sin(a);
  Mat3 m;
  // cppcheck-suppress constStatement ; Eigen comma initializer, not the comma operator
  m << 1, 0, 0, 0, c, -s, 0, s, c;
  return m;
}

Mat3 rot_y(double a)
{
  const double c = std::cos(a), s = std::sin(a);
  Mat3 m;
  // cppcheck-suppress constStatement ; Eigen comma initializer, not the comma operator
  m << c, 0, s, 0, 1, 0, -s, 0, c;
  return m;
}

Mat3 rot_z(double a)
{
  const double c = std::cos(a), s = std::sin(a);
  Mat3 m;
  // cppcheck-suppress constStatement ; Eigen comma initializer, not the comma operator
  m << c, -s, 0, s, c, 0, 0, 0, 1;
  return m;
}

Mat3 rpy_to_matrix(double roll, double pitch, double yaw)
{
  return rot_z(yaw) * rot_y(pitch) * rot_x(roll);
}

Rpy matrix_to_rpy(const Mat3 & r)
{
  const double sp = std::clamp(-r(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sp);
  if (std::abs(sp) < 1.0 - 1e-9) {
    return {std::atan2(r(2, 1), r(2, 2)), pitch, std::atan2(r(1, 0), r(0, 0))};
  }
  return {0.0, pitch, std::atan2(-r(0, 1), r(1, 1))};  // gimbal lock: fold into yaw
}

Mat3 abc_to_matrix(double a_deg, double b_deg, double c_deg)
{
  return rot_z(deg2rad(a_deg)) * rot_y(deg2rad(b_deg)) * rot_x(deg2rad(c_deg));
}

Abc matrix_to_abc(const Mat3 & r)
{
  const Rpy rpy = matrix_to_rpy(r);
  return {rad2deg(rpy.yaw), rad2deg(rpy.pitch), rad2deg(rpy.roll)};
}

Rpy abc_to_rpy(double a_deg, double b_deg, double c_deg)
{
  return {deg2rad(c_deg), deg2rad(b_deg), deg2rad(a_deg)};
}

Abc rpy_to_abc(double roll, double pitch, double yaw)
{
  return {rad2deg(yaw), rad2deg(pitch), rad2deg(roll)};
}

Quat matrix_to_quaternion(const Mat3 & m)
{
  double x, y, z, w;
  const double tr = m(0, 0) + m(1, 1) + m(2, 2);
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    w = 0.25 * s;
    x = (m(2, 1) - m(1, 2)) / s;
    y = (m(0, 2) - m(2, 0)) / s;
    z = (m(1, 0) - m(0, 1)) / s;
  } else if (m(0, 0) > m(1, 1) && m(0, 0) > m(2, 2)) {
    const double s = std::sqrt(1.0 + m(0, 0) - m(1, 1) - m(2, 2)) * 2.0;
    w = (m(2, 1) - m(1, 2)) / s;
    x = 0.25 * s;
    y = (m(0, 1) + m(1, 0)) / s;
    z = (m(0, 2) + m(2, 0)) / s;
  } else if (m(1, 1) > m(2, 2)) {
    const double s = std::sqrt(1.0 + m(1, 1) - m(0, 0) - m(2, 2)) * 2.0;
    w = (m(0, 2) - m(2, 0)) / s;
    x = (m(0, 1) + m(1, 0)) / s;
    y = 0.25 * s;
    z = (m(1, 2) + m(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + m(2, 2) - m(0, 0) - m(1, 1)) * 2.0;
    w = (m(1, 0) - m(0, 1)) / s;
    x = (m(0, 2) + m(2, 0)) / s;
    y = (m(1, 2) + m(2, 1)) / s;
    z = 0.25 * s;
  }
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  x /= n; y /= n; z /= n; w /= n;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  return {x, y, z, w};
}

Mat3 quaternion_to_matrix(const Quat & q)
{
  double x = q[0], y = q[1], z = q[2], w = q[3];
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (n == 0.0) {
    throw std::invalid_argument("zero quaternion");
  }
  x /= n; y /= n; z /= n; w /= n;
  Mat3 m;
  m << 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
       2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
       // cppcheck-suppress constStatement ; Eigen comma initializer, not the comma operator
       2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y);
  return m;
}

Quat abc_to_quaternion(double a_deg, double b_deg, double c_deg)
{
  return matrix_to_quaternion(abc_to_matrix(a_deg, b_deg, c_deg));
}

Abc quaternion_to_abc(const Quat & q)
{
  return matrix_to_abc(quaternion_to_matrix(q));
}

Mat4 kuka_frame_to_matrix(const KukaFrame & f)
{
  Mat4 t = Mat4::Identity();
  t.block<3, 3>(0, 0) = abc_to_matrix(f.a, f.b, f.c);
  t.block<3, 1>(0, 3) = Vec3(f.x / 1000.0, f.y / 1000.0, f.z / 1000.0);
  return t;
}

KukaFrame matrix_to_kuka_frame(const Mat4 & t)
{
  const Abc abc = matrix_to_abc(t.block<3, 3>(0, 0));
  return {t(0, 3) * 1000.0, t(1, 3) * 1000.0, t(2, 3) * 1000.0, abc.a, abc.b, abc.c};
}

double rotation_angle_deg(const Mat3 & a, const Mat3 & b)
{
  const Mat3 r = a.transpose() * b;
  const double cos_t = std::clamp((r.trace() - 1.0) / 2.0, -1.0, 1.0);
  return rad2deg(std::acos(cos_t));
}

}  // namespace kr3_common
