// Thin, synchronous motion API over the MoveIt MoveGroup action and the GripperCommand action.
//
// KRL-like semantics through the Pilz planner: ptp(...), lin(...) - the same words as on the
// smartPAD. Every motion honours the supervisor's max_speed_scaling and is refused unless the
// supervisor reports motion_allowed. The node must be spun by an executor in another thread.
#pragma once

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "kr3_interfaces/msg/cell_status.hpp"
#include "kr3_pick_place/lifetime_guard.hpp"

namespace kr3_pick_place
{

extern const std::array<std::string, 6> kArmJoints;
extern const char * const kPilz;
// tool z axis pointing at the floor (A5 = 90 deg home attitude); (x, y, z, w)
extern const Eigen::Quaterniond kToolDown;

class MotionError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct MotionResult
{
  bool ok{false};
  int error_code{0};
};

struct GripResult
{
  bool stalled{false};       // fingers stopped on an object (grasped)
  bool reached_goal{false};  // fingers reached the commanded gap
  double position{0.0};      // gap [m]
};

using Vec3 = Eigen::Vector3d;

Eigen::Isometry3d make_iso(const Vec3 & xyz, const Eigen::Quaterniond & q);
geometry_msgs::msg::Pose iso_to_pose(const Eigen::Isometry3d & t);

class Motion
{
public:
  explicit Motion(rclcpp::Node::SharedPtr node, std::string group = "manipulator",
                  std::string frame = "world", std::string ik_link = "tool0",
                  std::string tcp_link = "gripper_tcp");
  ~Motion();
  Motion(const Motion &) = delete;
  Motion & operator=(const Motion &) = delete;

  // Wait for move_group and for the supervisor to allow motion.
  void wait_ready(double timeout_s = 60.0);

  MotionResult ptp_joints(const std::map<std::string, double> & joints);
  MotionResult ptp(const Vec3 & tcp_xyz, const Eigen::Quaterniond & q = kToolDown);
  MotionResult lin(const Vec3 & tcp_xyz, const Eigen::Quaterniond & q = kToolDown);
  MotionResult free(const Vec3 & tcp_xyz, const Eigen::Quaterniond & q = kToolDown);  // OMPL
  // Pilz CIRC through `interim` (a point on the arc) to `tcp_xyz`, constant orientation q.
  MotionResult circ(const Vec3 & tcp_xyz, const Vec3 & interim, const Eigen::Quaterniond & q = kToolDown);

  // Velocity scaling override for process moves (weld travel speed). Effective scaling is
  // min(supervisor max_speed_scaling, override). Pilz Cartesian moves scale max_trans_vel.
  void set_speed_override(std::optional<double> scaling);

  GripResult grip(double gap, double timeout_s = 10.0);
  GripResult open() { return grip(0.05); }
  GripResult close() { return grip(0.0); }

  std::optional<kr3_interfaces::msg::CellStatus> status() const;
  double speed() const;
  Eigen::Isometry3d tcp_offset();  // tool0 -> gripper_tcp from TF
  std::optional<Vec3> lookup_xyz(const std::string & frame, const std::string & child) const;

  const std::string & tcp_link() const { return tcp_link_; }
  const std::string & frame() const { return frame_; }
  rclcpp::Node::SharedPtr node() const { return node_; }

private:
  moveit_msgs::msg::MotionPlanRequest request(const std::string & pipeline, const std::string & planner) const;
  moveit_msgs::msg::MotionPlanRequest & pose_goal(moveit_msgs::msg::MotionPlanRequest & req,
                                                  const Vec3 & xyz, const Eigen::Quaterniond & q);
  MotionResult execute(const moveit_msgs::msg::MotionPlanRequest & req, double timeout_s = 60.0);

  rclcpp::Node::SharedPtr node_;
  std::string group_, frame_, ik_link_, tcp_link_;
  rclcpp_action::Client<moveit_msgs::action::MoveGroup>::SharedPtr move_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<kr3_interfaces::msg::CellStatus>::SharedPtr status_sub_;
  mutable std::mutex mtx_;
  std::optional<kr3_interfaces::msg::CellStatus> status_;
  std::optional<Eigen::Isometry3d> tcp_offset_;
  LifetimeGuard guard_;
  std::optional<double> speed_override_;
};

}  // namespace kr3_pick_place
