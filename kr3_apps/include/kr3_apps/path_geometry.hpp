// Process-path geometry for welding and dispensing: straight and circular seams, weave
// patterns, torch orientation and path-deviation statistics. Pure Eigen, unit tested.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace kr3_apps
{

using Vec3 = Eigen::Vector3d;

struct Seam
{
  enum class Type { Line, Arc };
  std::string id;
  Type type{Type::Line};
  Vec3 start{Vec3::Zero()};
  Vec3 mid{Vec3::Zero()};   // Arc only: any point on the arc between start and end
  Vec3 end{Vec3::Zero()};
  double weave_amplitude{0.0};  // [m] lateral, 0 = no weave
  double weave_frequency{0.0};  // [Hz]
};

struct Circle
{
  Vec3 center;
  Vec3 normal;       // right-handed: start -> mid -> end is a positive rotation about normal
  double radius;
  double sweep;      // [rad] signed angle start -> end (passing through mid), > 0
};

// Circle through three non-collinear points; nullopt if (nearly) collinear.
std::optional<Circle> circle_from_points(const Vec3 & a, const Vec3 & b, const Vec3 & c);

// Seam length [m].
double seam_length(const Seam & s);

// Points along the nominal seam every `step` metres (first and last point included).
std::vector<Vec3> sample_seam(const Seam & s, double step = 0.0005);

// Unit travel direction at the start of the seam (tangent).
Vec3 seam_direction(const Seam & s);

// Weave path for a straight seam: sinusoidal lateral offset (in the horizontal plane,
// perpendicular to travel) of `amplitude` at `frequency` while travelling at `speed`.
// Returns waypoints with `points_per_period` points per weave period.
std::vector<Vec3> weave_path(const Seam & s, double speed, int points_per_period = 12);

// Torch orientation (tool z axis = torch axis, pointing at the work):
//   travel_angle_deg > 0 = push (tip leans toward the travel direction), < 0 = drag;
//   work_angle_deg rotates the torch about the travel direction.
// Starts from "tool pointing straight down" (same convention as kr3_pick_place::kToolDown).
Eigen::Quaterniond torch_orientation(const Vec3 & travel_dir, double work_angle_deg,
                                     double travel_angle_deg);

// Shortest distance from p to a polyline [m].
double distance_to_polyline(const Vec3 & p, const std::vector<Vec3> & poly);

struct PathStats
{
  size_t n{0};
  double max_mm{0.0};
  double rms_mm{0.0};
  double mean_mm{0.0};
  double p95_mm{0.0};
};
PathStats path_stats(const std::vector<double> & deviations_m);

// Length of a polyline [m].
double polyline_length(const std::vector<Vec3> & poly);

}  // namespace kr3_apps
