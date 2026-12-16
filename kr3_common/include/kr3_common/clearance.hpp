// Clearance between the arm and fixed obstacles (real-cell check before applications run on the
// arm, envelope stage 3). The arm is a chain of capsules between URDF link frames; obstacles are
// boxes in the robot base frame (the cell YAML 'fixtures' format, optional yaw about z).
// Signed distances in metres: > 0 free, < 0 penetration.
#pragma once

#include <string>
#include <vector>

#include "kr3_common/kuka_frames.hpp"
#include "kr3_common/urdf_kinematics.hpp"

namespace kr3_common
{

struct Box
{
  std::string id;
  Vec3 center = Vec3::Zero();
  Vec3 size = Vec3::Zero();   // full edge lengths
  double yaw = 0.0;           // rotation about the base z axis [rad]
};

struct Capsule
{
  std::string name;
  Vec3 a = Vec3::Zero(), b = Vec3::Zero();
  double radius = 0.0;
};

struct Segment
{
  std::string name, from_link, to_link;
  double radius;
  Vec3 to_offset = Vec3::Zero();   // point in the to_link frame (a tool without a URDF link)
};

/// Signed distance from a point to a box (negative inside).
double point_box_distance(const Vec3 & p, const Box & box);

/// Smallest signed distance between a capsule's surface and a box, sampling the axis every
/// `step` metres (exact at the samples; at most step/2 optimistic in between).
double capsule_box_clearance(const Capsule & c, const Box & box, double step = 0.002);

/// Capsule chain of the KR 3 R540 (radii from the datasheet outline, rounded up):
/// upper arm A2-A3 r 55 mm, forearm A3-wrist r 45 mm, wrist-flange r 40 mm, flange-`tool_link`
/// r `tool_radius`, ending at `tool_offset` in the tool link frame (e.g. a TOOL_DATA TCP in the
/// flange frame). The base and the A1 column (base_link-link_2) are left out: they stand on the
/// table and cannot move towards anything.
std::vector<Segment> kr3_segments(const std::string & tool_link = "tool0", double tool_radius = 0.04,
                                  const Vec3 & tool_offset = Vec3::Zero());

/// The capsules at joint values q, in the frame of `base` (the cell frame, base_link).
std::vector<Capsule> arm_capsules(const UrdfKinematics & kin, const JointValues & q,
                                  const std::vector<Segment> & segments,
                                  const std::string & base = "base_link");

struct ClearanceHit
{
  double clearance = 1e9;   // metres
  std::string segment;      // capsule closest to the obstacle
};

/// Closest capsule to `box` at q.
ClearanceHit min_clearance(const std::vector<Capsule> & capsules, const Box & box);

}  // namespace kr3_common
