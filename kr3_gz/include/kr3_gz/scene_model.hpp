// Mapping of MoveIt collision objects to Gazebo models (L1 physical cell, ADR-0006).
// Pure functions, no Gazebo dependency, so they are unit-tested everywhere (also in CI).
#pragma once

#include <array>
#include <optional>
#include <string>

#include <moveit_msgs/msg/collision_object.hpp>

namespace kr3_gz
{

struct ModelParams
{
  double dynamic_max_width{0.06};  // footprint that fits the gripper -> dynamic (graspable), else static
  double density{700.0};           // kg/m^3 for dynamic parts (wood/plastic class)
  double mu{0.8};                  // Coulomb friction for every surface
};

struct Pose
{
  std::array<double, 3> p{0, 0, 0};
  std::array<double, 4> q{0, 0, 0, 1};  // x y z w
};

/// The object's world pose: CollisionObject.pose composed with its first primitive pose.
std::optional<Pose> world_pose(const moveit_msgs::msg::CollisionObject & co);

/// Dynamic (free, graspable) if the horizontal footprint fits the gripper; fixtures are static.
bool is_dynamic(const moveit_msgs::msg::CollisionObject & co, const ModelParams & mp);

/// Mass [kg] of a dynamic object (density x volume); 0 for unsupported shapes.
double mass_of(const moveit_msgs::msg::CollisionObject & co, const ModelParams & mp);

/// SDF 1.8 model (one link, collision + visual, inertia for dynamic objects); no <pose>, the
/// pose goes into the EntityFactory request. Empty string if the shape is not supported.
/// collide = false: visual only (a carried part must not block the arm it follows with lag).
std::string sdf_for(const moveit_msgs::msg::CollisionObject & co, bool dynamic, const ModelParams & mp,
                    bool collide = true);

/// Distance between two poses' positions [m].
double distance(const Pose & a, const Pose & b);

}  // namespace kr3_gz
