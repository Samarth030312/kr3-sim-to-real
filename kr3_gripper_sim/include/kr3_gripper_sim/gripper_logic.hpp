// Grip-force sizing, payload budget and grasp-candidate selection (roadmap Ch. 10).
//
//   F_grip >= m * (g + a) * S / (mu * n)
//
// m part mass [kg], a max TCP acceleration [m/s^2], S safety factor (2 normal, 3 for e-stop
// decelerations), mu friction coefficient, n friction surfaces (2 for a parallel gripper).
#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

namespace kr3_gripper_sim
{

constexpr double G = 9.81;
constexpr double KR3_RATED_PAYLOAD_KG = 2.0;
constexpr double KR3_MAX_PAYLOAD_KG = 3.0;

// Throws std::invalid_argument on invalid input.
double required_grip_force(double m, double a = 5.0, double mu = 0.2, int n = 2, double safety = 2.0);

struct PayloadBudget
{
  std::map<std::string, double> items;
  double rated_kg{KR3_RATED_PAYLOAD_KG};

  double total_kg() const;
  double margin_kg() const {return rated_kg - total_kg();}
  bool ok() const {return margin_kg() >= 0.0;}
};

// Smallest width the fingers close on [m]; nullopt for unsupported primitive types.
std::optional<double> primitive_width(const shape_msgs::msg::SolidPrimitive & prim);

// Object centre in the object's header frame (pose composed with the first primitive pose).
std::array<double, 3> object_centre(const moveit_msgs::msg::CollisionObject & co);

struct Candidate
{
  const moveit_msgs::msg::CollisionObject * object{nullptr};
  double width{0.0};
};

// Nearest single-primitive object whose centre is within `tolerance` of the TCP and whose
// width is smaller than `max_gap`. object == nullptr when nothing qualifies.
Candidate select_object(const std::vector<moveit_msgs::msg::CollisionObject> & objects,
                        const std::array<double, 3> & tcp_xyz, double max_gap, double tolerance);

// CLI used by the grip_force executable. Returns the process exit code.
int grip_force_main(int argc, char ** argv, std::string & out);

}  // namespace kr3_gripper_sim
