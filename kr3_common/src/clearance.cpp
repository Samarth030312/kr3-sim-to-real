#include "kr3_common/clearance.hpp"

#include <algorithm>
#include <cmath>

namespace kr3_common
{

double point_box_distance(const Vec3 & p, const Box & box)
{
  // into the box frame: translate, then rotate by -yaw about z
  const Vec3 d = p - box.center;
  const double c = std::cos(box.yaw), s = std::sin(box.yaw);
  const Vec3 local(c * d.x() + s * d.y(), -s * d.x() + c * d.y(), d.z());
  const Vec3 q = local.cwiseAbs() - 0.5 * box.size;
  const double outside = q.cwiseMax(0.0).norm();
  const double inside = std::min(std::max(q.x(), std::max(q.y(), q.z())), 0.0);
  return outside + inside;
}

double capsule_box_clearance(const Capsule & c, const Box & box, double step)
{
  const Vec3 ab = c.b - c.a;
  const double len = ab.norm();
  const int n = std::max(1, static_cast<int>(std::ceil(len / std::max(step, 1e-4))));
  double best = 1e9;
  for (int i = 0; i <= n; ++i) {
    best = std::min(best, point_box_distance(c.a + ab * (static_cast<double>(i) / n), box));
  }
  return best - c.radius;
}

std::vector<Segment> kr3_segments(const std::string & tool_link, double tool_radius, const Vec3 & tool_offset)
{
  return {{"upper_arm", "link_2", "link_3", 0.055, Vec3::Zero()},
          {"forearm", "link_3", "link_5", 0.045, Vec3::Zero()},
          {"wrist", "link_5", "flange", 0.040, Vec3::Zero()},
          {"tool", "flange", tool_link, tool_radius, tool_offset}};
}

std::vector<Capsule> arm_capsules(const UrdfKinematics & kin, const JointValues & q,
                                  const std::vector<Segment> & segments, const std::string & base)
{
  std::vector<Capsule> out;
  out.reserve(segments.size());
  for (const auto & s : segments) {
    Capsule c;
    c.name = s.name;
    c.a = kin.fk(q, base, s.from_link).block<3, 1>(0, 3);
    const Mat4 t = kin.fk(q, base, s.to_link);
    c.b = t.block<3, 3>(0, 0) * s.to_offset + t.block<3, 1>(0, 3);
    c.radius = s.radius;
    out.push_back(c);
  }
  return out;
}

ClearanceHit min_clearance(const std::vector<Capsule> & capsules, const Box & box)
{
  ClearanceHit h;
  for (const auto & c : capsules) {
    const double d = capsule_box_clearance(c, box);
    if (d < h.clearance) {
      h.clearance = d;
      h.segment = c.name;
    }
  }
  return h;
}

}  // namespace kr3_common
