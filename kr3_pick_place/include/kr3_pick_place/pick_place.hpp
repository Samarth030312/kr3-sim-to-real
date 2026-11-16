// P5/P6 pick-and-place application (state machine) and randomized trial runner.
//
//   HOME -> approach (PTP) -> grasp (LIN) -> close -> lift (LIN) -> transfer (PTP, OMPL fallback)
//   -> place (LIN) -> open -> retreat (LIN)
//
// The application never knows whether it talks to mock hardware, Gazebo, the RSI simulator or
// the real KR C4, nor whether the gripper is virtual or real.
// Exit gate P5: >= 95 % success over 200 randomized trials at L1.
#pragma once

#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <std_msgs/msg/string.hpp>

#include "kr3_pick_place/motion.hpp"

namespace kr3_pick_place
{

extern const std::map<std::string, double> kHome;

struct PickPlaceConfig
{
  double approach_height{0.08};   // above grasp/place TCP [m]
  double grasp_z_offset{0.005};   // TCP above object centre at grasp
  double place_clearance{0.003};  // release this far above the support surface
  double place_tolerance{0.01};   // success if the object lands within this (xy) [m]
  double settle_s{-1.0};          // wait before verifying; < 0 = auto: 1.5 s with physics (hw_mode gz), else 0
};

struct TrialResult
{
  int trial{0};
  std::string object_id;
  Vec3 pick_xyz{Vec3::Zero()};
  Eigen::Vector2d place_xy{Eigen::Vector2d::Zero()};
  bool success{false};
  std::string failed_step;
  std::string detail;
  double cycle_time_s{0.0};
  std::optional<Vec3> final_xyz;
};

struct Report
{
  std::vector<TrialResult> trials;
  double success_rate() const;
  bool p5_gate() const { return trials.size() >= 200 && success_rate() >= 0.95; }
  std::string summary() const;
  std::string to_json() const;
};

class PickPlace
{
public:
  explicit PickPlace(rclcpp::Node::SharedPtr node, const PickPlaceConfig & cfg = {});

  Motion & motion() { return motion_; }

  std::map<std::string, moveit_msgs::msg::CollisionObject> world_objects();
  std::optional<Vec3> object_xyz(const std::string & id);
  double object_height(const std::string & id);
  bool move_object(const std::string & id, const Vec3 & xyz);
  bool home();

  TrialResult run(const std::string & object_id, const Eigen::Vector2d & place_xy,
                  double surface_z = 0.0, int trial = 0);

  // Virtual objects only: after a failure put the object back where it was picked from, so a
  // half-finished cycle never leaves a ghost object around the gripper. Real objects (L4):
  // recovery is an operator task -> set false.
  bool restore_virtual_objects{true};

private:
  void abort(const std::string & id, const Vec3 & restore_xyz);
  template <typename SrvT>
  typename SrvT::Response::SharedPtr call(typename rclcpp::Client<SrvT>::SharedPtr cli,
                                          typename SrvT::Request::SharedPtr req, double timeout_s = 10.0);

  rclcpp::Node::SharedPtr node_;
  PickPlaceConfig cfg_;

public:
  /// True when the hardware layer simulates physics (released parts fall and settle).
  bool physical();
  /// Settle time before verifying a placement (see PickPlaceConfig::settle_s).
  double settle_time();
  /// L1: wait until the Gazebo scene bridge's latest report for `id` is "at rest" (its measured
  /// pose is in the planning scene), so a pick uses where the part lies, not where it was put.
  /// True at once on the kinematic levels; false on timeout.
  bool wait_measured_rest(const std::string & id, double timeout_s = 5.0);
  /// Wait `seconds` of the node's clock: simulated time at L1, so a physical wait (a part settling)
  /// lasts the same in the simulated world whatever the real-time factor.
  void wait_sim(double seconds);
  /// Last scene-bridge report for `id`: "at rest", "moving" or "never reported" (diagnostics).
  std::string rest_report(const std::string & id);

private:
  Motion motion_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_scene_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_scene_;
  // scene bridge state per object (L1): true after "<id> at rest", false after "<id> moving"
  std::mutex rest_mtx_;
  std::map<std::string, bool> at_rest_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rest_sub_;
};

struct TrialRegion
{
  double x_min, x_max, y_min, y_max;
};

// Randomized trials: teleport the object to a random pick pose, pick, place at a random target
// away from other objects, verify. Same seed -> same sequence.
Report run_trials(PickPlace & app, int n, unsigned seed, const std::string & object_id = "block_2",
                  TrialRegion pick = {0.28, 0.36, -0.05, 0.05},
                  TrialRegion place = {0.20, 0.34, 0.25, 0.30}, double rest_z = 0.031,
                  const std::function<void(const std::string &)> & log = nullptr);

}  // namespace kr3_pick_place
