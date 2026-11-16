#include "kr3_gripper_sim/gripper_logic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace kr3_gripper_sim
{

double required_grip_force(double m, double a, double mu, int n, double safety)
{
  if (m < 0 || a < 0 || mu <= 0 || n <= 0 || safety < 1) {
    throw std::invalid_argument("invalid sizing input");
  }
  return m * (G + a) * safety / (mu * n);
}

double PayloadBudget::total_kg() const
{
  double s = 0.0;
  for (const auto & kv : items) {s += kv.second;}
  return s;
}

std::optional<double> primitive_width(const shape_msgs::msg::SolidPrimitive & prim)
{
  using SP = shape_msgs::msg::SolidPrimitive;
  const auto & d = prim.dimensions;
  if (prim.type == SP::BOX && d.size() >= 2) {return std::min(d[0], d[1]);}
  if (prim.type == SP::CYLINDER && d.size() >= 2) {return 2.0 * d[1];}
  if (prim.type == SP::SPHERE && d.size() >= 1) {return 2.0 * d[0];}
  return std::nullopt;
}

namespace
{
struct Tf
{
  double r[3][3];
  double t[3];
};

Tf pose_tf(const geometry_msgs::msg::Pose & p)
{
  double x = p.orientation.x, y = p.orientation.y, z = p.orientation.z, w = p.orientation.w;
  double n = std::sqrt(x * x + y * y + z * z + w * w);
  Tf tf{};
  if (n == 0.0) {  // unset quaternion: identity
    x = y = z = 0.0;
    w = 1.0;
  } else {
    x /= n; y /= n; z /= n; w /= n;
  }
  const double r[3][3] = {
    {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
    {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
    {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {tf.r[i][j] = r[i][j];}
  }
  tf.t[0] = p.position.x;
  tf.t[1] = p.position.y;
  tf.t[2] = p.position.z;
  return tf;
}
}  // namespace

std::array<double, 3> object_centre(const moveit_msgs::msg::CollisionObject & co)
{
  const Tf a = pose_tf(co.pose);
  std::array<double, 3> c{a.t[0], a.t[1], a.t[2]};
  if (!co.primitive_poses.empty()) {
    const auto & p = co.primitive_poses[0].position;
    const double v[3] = {p.x, p.y, p.z};
    for (int i = 0; i < 3; ++i) {
      c[i] = a.t[i] + a.r[i][0] * v[0] + a.r[i][1] * v[1] + a.r[i][2] * v[2];
    }
  }
  return c;
}

Candidate select_object(const std::vector<moveit_msgs::msg::CollisionObject> & objects,
                        const std::array<double, 3> & tcp, double max_gap, double tolerance)
{
  Candidate best;
  double best_d = std::numeric_limits<double>::infinity();
  for (const auto & co : objects) {
    if (co.primitives.size() != 1) {continue;}
    auto w = primitive_width(co.primitives[0]);
    if (!w || *w >= max_gap) {continue;}
    auto c = object_centre(co);
    const double d = std::sqrt((c[0] - tcp[0]) * (c[0] - tcp[0]) + (c[1] - tcp[1]) * (c[1] - tcp[1]) +
        (c[2] - tcp[2]) * (c[2] - tcp[2]));
    if (d <= tolerance && d < best_d) {
      best_d = d;
      best.object = &co;
      best.width = *w;
    }
  }
  return best;
}

int grip_force_main(int argc, char ** argv, std::string & out)
{
  double mass = -1.0, accel = 5.0, mu = 0.2, safety = 2.0, gripper_mass = 0.45;
  int surfaces = 2;
  auto usage = [&]() {
      out = "usage: grip_force --mass KG [--accel M/S2] [--mu MU] [--surfaces N] [--safety S] "
        "[--gripper-mass KG]\n";
      return 2;
    };
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    if (k == "-h" || k == "--help") {return usage();}
    if (i + 1 >= argc) {return usage();}
    try {
      std::string v = argv[++i];
      if (k == "--mass") {mass = std::stod(v);}
      else if (k == "--accel") {accel = std::stod(v);}
      else if (k == "--mu") {mu = std::stod(v);}
      else if (k == "--surfaces") {surfaces = std::stoi(v);}
      else if (k == "--safety") {safety = std::stod(v);}
      else if (k == "--gripper-mass") {gripper_mass = std::stod(v);}
      else {return usage();}
    } catch (const std::exception &) {
      return usage();
    }
  }
  if (mass < 0) {return usage();}
  double f;
  try {
    f = required_grip_force(mass, accel, mu, surfaces, safety);
  } catch (const std::invalid_argument & e) {
    out = std::string("error: ") + e.what() + "\n";
    return 2;
  }
  PayloadBudget b{{{"gripper+adapter", gripper_mass}, {"part", mass}}};
  char buf[256];
  std::snprintf(buf, sizeof(buf),
    "required grip force: %.1f N\npayload: %.2f kg of %.1f kg rated -> %s (margin %+.2f kg)\n",
    f, b.total_kg(), b.rated_kg, b.ok() ? "OK" : "OVER", b.margin_kg());
  out = buf;
  return b.ok() ? 0 : 1;
}

}  // namespace kr3_gripper_sim
