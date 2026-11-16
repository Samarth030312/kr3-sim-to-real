#include "kr3_apps/path_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace kr3_apps
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
const Vec3 kUp(0.0, 0.0, 1.0);
// tool z pointing down: 180 deg about y (w, x, y, z)
const Eigen::Quaterniond kDown(0.0, 0.0, 1.0, 0.0);
}  // namespace

std::optional<Circle> circle_from_points(const Vec3 & a, const Vec3 & b, const Vec3 & c)
{
  const Vec3 ab = b - a;
  const Vec3 ac = c - a;
  const Vec3 n = ab.cross(ac);
  const double n2 = n.squaredNorm();
  if (n2 < 1e-14) return std::nullopt;
  // circumcenter of triangle abc
  const Vec3 center = a + (ac.squaredNorm() * n.cross(ab) + ab.squaredNorm() * ac.cross(n)) / (2.0 * n2);
  Circle circ;
  circ.center = center;
  circ.normal = n.normalized();
  circ.radius = (a - center).norm();
  const Vec3 u = (a - center).normalized();
  const Vec3 v = circ.normal.cross(u);
  auto angle_of = [&](const Vec3 & p) {
      const Vec3 d = p - center;
      double ang = std::atan2(d.dot(v), d.dot(u));
      if (ang < 0) ang += 2.0 * kPi;
      return ang;
    };
  circ.sweep = angle_of(c);  // a -> b -> c is counter-clockwise about n by construction
  return circ;
}

double seam_length(const Seam & s)
{
  if (s.type == Seam::Type::Line) return (s.end - s.start).norm();
  auto c = circle_from_points(s.start, s.mid, s.end);
  return c ? c->radius * c->sweep : (s.end - s.start).norm();
}

std::vector<Vec3> sample_seam(const Seam & s, double step)
{
  const double len = seam_length(s);
  const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
  std::vector<Vec3> out;
  out.reserve(n + 1);
  if (s.type == Seam::Type::Line) {
    for (int i = 0; i <= n; ++i) out.push_back(s.start + (s.end - s.start) * (double(i) / n));
    return out;
  }
  auto c = circle_from_points(s.start, s.mid, s.end);
  if (!c) {
    for (int i = 0; i <= n; ++i) out.push_back(s.start + (s.end - s.start) * (double(i) / n));
    return out;
  }
  const Vec3 u = (s.start - c->center).normalized();
  const Vec3 v = c->normal.cross(u);
  for (int i = 0; i <= n; ++i) {
    const double ang = c->sweep * double(i) / n;
    out.push_back(c->center + c->radius * (std::cos(ang) * u + std::sin(ang) * v));
  }
  return out;
}

Vec3 seam_direction(const Seam & s)
{
  if (s.type == Seam::Type::Line) return (s.end - s.start).normalized();
  auto c = circle_from_points(s.start, s.mid, s.end);
  if (!c) return (s.end - s.start).normalized();
  return c->normal.cross(s.start - c->center).normalized();
}

std::vector<Vec3> weave_path(const Seam & s, double speed, int points_per_period)
{
  const double len = (s.end - s.start).norm();
  if (s.weave_amplitude <= 0.0 || s.weave_frequency <= 0.0 || speed <= 0.0 || len <= 0.0) {
    return {s.start, s.end};
  }
  const Vec3 dir = (s.end - s.start) / len;
  Vec3 lateral = kUp.cross(dir);
  if (lateral.norm() < 1e-9) lateral = Vec3::UnitY();
  lateral.normalize();
  const double period_len = speed / s.weave_frequency;  // metres travelled per weave period
  const double ds = period_len / std::max(4, points_per_period);
  const int n = std::max(2, static_cast<int>(std::ceil(len / ds)));
  std::vector<Vec3> out;
  out.reserve(n + 1);
  for (int i = 0; i <= n; ++i) {
    const double d = len * double(i) / n;
    const double phase = 2.0 * kPi * d / period_len;
    out.push_back(s.start + dir * d + lateral * (s.weave_amplitude * std::sin(phase)));
  }
  out.back() = s.end;  // finish on the seam
  return out;
}

Eigen::Quaterniond torch_orientation(const Vec3 & travel_dir, double work_angle_deg,
                                     double travel_angle_deg)
{
  Vec3 d(travel_dir.x(), travel_dir.y(), 0.0);  // tilt in the horizontal travel direction
  if (d.norm() < 1e-9) return kDown;
  d.normalize();
  const Vec3 lateral = kUp.cross(d).normalized();
  // Rotating the down-pointing axis about `lateral` by +a moves the tip backwards (drag),
  // so push (positive travel angle) is a negative rotation.
  const Eigen::AngleAxisd push(-travel_angle_deg * kPi / 180.0, lateral);
  const Eigen::AngleAxisd work(work_angle_deg * kPi / 180.0, d);
  return (work * push * kDown).normalized();
}

double distance_to_polyline(const Vec3 & p, const std::vector<Vec3> & poly)
{
  if (poly.empty()) return std::numeric_limits<double>::infinity();
  if (poly.size() == 1) return (p - poly[0]).norm();
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    const Vec3 & a = poly[i];
    const Vec3 ab = poly[i + 1] - a;
    const double l2 = ab.squaredNorm();
    const double t = l2 > 0 ? std::clamp((p - a).dot(ab) / l2, 0.0, 1.0) : 0.0;
    best = std::min(best, (p - (a + t * ab)).norm());
  }
  return best;
}

PathStats path_stats(const std::vector<double> & dev)
{
  PathStats s;
  s.n = dev.size();
  if (dev.empty()) return s;
  std::vector<double> mm(dev.size());
  std::transform(dev.begin(), dev.end(), mm.begin(), [](double d) {return d * 1000.0;});
  s.max_mm = *std::max_element(mm.begin(), mm.end());
  s.mean_mm = std::accumulate(mm.begin(), mm.end(), 0.0) / mm.size();
  double sq = 0.0;
  for (double v : mm) sq += v * v;
  s.rms_mm = std::sqrt(sq / mm.size());
  std::vector<double> sorted = mm;
  std::sort(sorted.begin(), sorted.end());
  const size_t idx = static_cast<size_t>(std::ceil(0.95 * sorted.size())) - 1;
  s.p95_mm = sorted[std::min(idx, sorted.size() - 1)];
  return s;
}

double polyline_length(const std::vector<Vec3> & poly)
{
  double l = 0.0;
  for (size_t i = 0; i + 1 < poly.size(); ++i) l += (poly[i + 1] - poly[i]).norm();
  return l;
}

}  // namespace kr3_apps
