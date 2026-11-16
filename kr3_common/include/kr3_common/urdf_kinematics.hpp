// Dependency-light forward kinematics straight from a URDF string (tinyxml2 + Eigen).
// Reads the same URDF robot_state_publisher and MoveIt use: one geometric truth.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "kr3_common/kuka_frames.hpp"

namespace kr3_common
{

struct Joint
{
  std::string name;
  std::string type;     // revolute | continuous | prismatic | fixed | ...
  std::string parent;
  std::string child;
  Mat4 origin = Mat4::Identity();   // parent -> joint frame at q = 0
  Vec3 axis = Vec3::UnitX();
  std::optional<double> lower, upper, velocity;
  std::optional<std::string> mimic;
  double multiplier = 1.0;
  double offset = 0.0;
};

using JointValues = std::map<std::string, double>;

class UrdfKinematics
{
public:
  /// Parses a URDF XML string. Throws std::runtime_error on malformed input.
  explicit UrdfKinematics(const std::string & urdf_xml);
  static UrdfKinematics from_file(const std::string & path);

  const std::string & robot_name() const { return robot_name_; }
  const std::vector<std::string> & links() const { return links_; }
  const std::map<std::string, Joint> & joints() const { return joints_; }
  bool has_link(const std::string & name) const;

  /// Movable, non-mimic joints in file order.
  std::vector<std::string> movable_joints() const;

  /// Joints from base to tip; base must be an ancestor of tip (throws std::out_of_range).
  std::vector<const Joint *> chain(const std::string & base, const std::string & tip) const;

  Mat4 joint_transform(const Joint & j, const JointValues & q) const;

  /// Transform of `tip` expressed in `base` for joint values q [rad / m].
  /// Works for any two links of the tree (e.g. KUKA 'base' -> 'flange').
  Mat4 fk(const JointValues & q, const std::string & base = "base_link",
          const std::string & tip = "flange") const;

  bool within_limits(const JointValues & q, double margin = 0.0) const;

private:
  Mat4 to_root(const std::string & link, const JointValues & q) const;
  double value(const Joint & j, const JointValues & q) const;

  std::string robot_name_;
  std::vector<std::string> links_;
  std::vector<std::string> joint_order_;
  std::map<std::string, Joint> joints_;
  std::map<std::string, std::string> parent_joint_;   // child link -> joint name
};

}  // namespace kr3_common
