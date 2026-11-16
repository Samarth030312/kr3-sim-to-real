#include "kr3_pick_place/motion.hpp"

#include <algorithm>
#include <chrono>
#include <thread>

#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using namespace std::chrono_literals;

namespace kr3_pick_place
{

const std::array<std::string, 6> kArmJoints = {"joint_a1", "joint_a2", "joint_a3",
                                               "joint_a4", "joint_a5", "joint_a6"};
const char * const kPilz = "pilz_industrial_motion_planner";
const Eigen::Quaterniond kToolDown(0.0, 0.0, 1.0, 0.0);  // (w, x, y, z): 180 deg about y

namespace
{
template <typename FutureT>
bool wait_future(FutureT & f, double timeout_s)
{
  return f.wait_for(std::chrono::duration<double>(timeout_s)) == std::future_status::ready;
}
}  // namespace

Eigen::Isometry3d make_iso(const Vec3 & xyz, const Eigen::Quaterniond & q)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = q.normalized().toRotationMatrix();
  t.translation() = xyz;
  return t;
}

geometry_msgs::msg::Pose iso_to_pose(const Eigen::Isometry3d & t)
{
  geometry_msgs::msg::Pose p;
  p.position.x = t.translation().x();
  p.position.y = t.translation().y();
  p.position.z = t.translation().z();
  Eigen::Quaterniond q(t.rotation());
  q.normalize();
  if (q.w() < 0) q.coeffs() *= -1.0;
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

Motion::Motion(rclcpp::Node::SharedPtr node, std::string group, std::string frame,
               std::string ik_link, std::string tcp_link)
: node_(std::move(node)), group_(std::move(group)), frame_(std::move(frame)),
  ik_link_(std::move(ik_link)), tcp_link_(std::move(tcp_link))
{
  move_ = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node_, "/move_action");
  gripper_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
    node_, "/gripper_controller/gripper_cmd");
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  // dedicated TF thread: joined in the listener destructor, so TF callbacks never outlive Motion
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_, node_, true);
  rclcpp::QoS qos(5);
  qos.transient_local();
  status_sub_ = node_->create_subscription<kr3_interfaces::msg::CellStatus>(
    "/cell/status", qos, [this, g = guard_.handle()](kr3_interfaces::msg::CellStatus::SharedPtr m) {
      g.run([&] {
        std::lock_guard<std::mutex> lk(mtx_);
        status_ = *m;
      });
    });
}

Motion::~Motion() { guard_.shutdown(); }

std::optional<kr3_interfaces::msg::CellStatus> Motion::status() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return status_;
}

double Motion::speed() const
{
  auto s = status();
  const double cap = s ? s->max_speed_scaling : 0.1;
  std::lock_guard<std::mutex> lk(mtx_);
  return speed_override_ ? std::min(cap, *speed_override_) : cap;
}

void Motion::set_speed_override(std::optional<double> scaling)
{
  std::lock_guard<std::mutex> lk(mtx_);
  speed_override_ = scaling;
}

void Motion::wait_ready(double timeout_s)
{
  if (!move_->wait_for_action_server(std::chrono::duration<double>(timeout_s))) {
    throw MotionError("move_group action /move_action not available");
  }
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < end) {
    auto s = status();
    if (s && s->motion_allowed && s->gated_controller_active) {
      // Two start-up races, both seen at L1 (Gazebo load), never at L0:
      //  - DDS discovery: /move_action is visible before its goal-response writer matched our
      //    reader; a goal sent then is executed but its response is lost. Resending would
      //    command the motion twice.
      //  - the supervisor has just activated the gated controller and move_group's action
      //    client is not yet connected to it ("Action client not connected", ABORTED).
      // Let both settle once before the first goal.
      std::this_thread::sleep_for(1500ms);
      return;
    }
    std::this_thread::sleep_for(50ms);
  }
  throw MotionError("supervisor does not allow motion");
}

std::optional<Vec3> Motion::lookup_xyz(const std::string & frame, const std::string & child) const
{
  try {
    auto t = tf_->lookupTransform(frame, child, tf2::TimePointZero);
    return Vec3(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

Eigen::Isometry3d Motion::tcp_offset()
{
  if (tcp_offset_) return *tcp_offset_;
  const auto end = std::chrono::steady_clock::now() + 10s;
  while (true) {
    try {
      auto t = tf_->lookupTransform(ik_link_, tcp_link_, tf2::TimePointZero);
      const auto & tr = t.transform.translation;
      const auto & r = t.transform.rotation;
      tcp_offset_ = make_iso(Vec3(tr.x, tr.y, tr.z), Eigen::Quaterniond(r.w, r.x, r.y, r.z));
      return *tcp_offset_;
    } catch (const std::exception &) {
      if (std::chrono::steady_clock::now() > end) {
        throw MotionError("no TF " + ik_link_ + " -> " + tcp_link_);
      }
      std::this_thread::sleep_for(100ms);
    }
  }
}

moveit_msgs::msg::MotionPlanRequest Motion::request(const std::string & pipeline,
                                                    const std::string & planner) const
{
  moveit_msgs::msg::MotionPlanRequest r;
  r.group_name = group_;
  r.pipeline_id = pipeline;
  r.planner_id = planner;
  r.num_planning_attempts = pipeline == kPilz ? 1 : 5;
  r.allowed_planning_time = 5.0;
  r.max_velocity_scaling_factor = speed();
  r.max_acceleration_scaling_factor = speed();
  r.start_state.is_diff = true;
  r.workspace_parameters.header.frame_id = frame_;
  r.workspace_parameters.min_corner.x = r.workspace_parameters.min_corner.y = -1.0;
  r.workspace_parameters.min_corner.z = -0.2;
  r.workspace_parameters.max_corner.x = r.workspace_parameters.max_corner.y = 1.0;
  r.workspace_parameters.max_corner.z = 1.2;
  return r;
}

MotionResult Motion::execute(const moveit_msgs::msg::MotionPlanRequest & req, double timeout_s)
{
  auto s = status();
  if (!s || !s->motion_allowed) {
    throw MotionError("motion refused: supervisor mode is " + (s ? s->mode : std::string("unknown")));
  }
  moveit_msgs::action::MoveGroup::Goal goal;
  goal.request = req;
  goal.planning_options.plan_only = false;
  goal.planning_options.planning_scene_diff.is_diff = true;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
  auto gh_future = move_->async_send_goal(goal);
  if (!wait_future(gh_future, 10.0) || !gh_future.get()) {
    throw MotionError("MoveGroup goal not accepted");
  }
  auto res_future = move_->async_get_result(gh_future.get());
  if (!wait_future(res_future, timeout_s)) throw MotionError("MoveGroup result timed out");
  const auto wrapped = res_future.get();
  const int code = wrapped.result ? wrapped.result->error_code.val : 0;
  return {code == moveit_msgs::msg::MoveItErrorCodes::SUCCESS, code};
}

MotionResult Motion::ptp_joints(const std::map<std::string, double> & joints)
{
  auto req = request(kPilz, "PTP");
  moveit_msgs::msg::Constraints c;
  for (const auto & [name, value] : joints) {
    moveit_msgs::msg::JointConstraint jc;
    jc.joint_name = name;
    jc.position = value;
    jc.tolerance_above = jc.tolerance_below = 1e-3;
    jc.weight = 1.0;
    c.joint_constraints.push_back(jc);
  }
  req.goal_constraints = {c};
  return execute(req);
}

moveit_msgs::msg::MotionPlanRequest & Motion::pose_goal(moveit_msgs::msg::MotionPlanRequest & req,
                                                        const Vec3 & xyz, const Eigen::Quaterniond & q)
{
  // Plan for tool0 (the IK tip) so that gripper_tcp lands on the requested pose.
  const Eigen::Isometry3d t_tool0 = make_iso(xyz, q) * tcp_offset().inverse();
  const auto pose = iso_to_pose(t_tool0);
  moveit_msgs::msg::PositionConstraint pc;
  pc.header.frame_id = frame_;
  pc.link_name = ik_link_;
  shape_msgs::msg::SolidPrimitive sphere;
  sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
  sphere.dimensions = {1e-4};
  pc.constraint_region.primitives = {sphere};
  pc.constraint_region.primitive_poses = {pose};
  pc.weight = 1.0;
  moveit_msgs::msg::OrientationConstraint oc;
  oc.header.frame_id = frame_;
  oc.link_name = ik_link_;
  oc.orientation = pose.orientation;
  oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 1e-3;
  oc.weight = 1.0;
  moveit_msgs::msg::Constraints c;
  c.position_constraints = {pc};
  c.orientation_constraints = {oc};
  req.goal_constraints = {c};
  return req;
}

MotionResult Motion::ptp(const Vec3 & xyz, const Eigen::Quaterniond & q)
{
  auto req = request(kPilz, "PTP");
  return execute(pose_goal(req, xyz, q));
}

MotionResult Motion::lin(const Vec3 & xyz, const Eigen::Quaterniond & q)
{
  auto req = request(kPilz, "LIN");
  return execute(pose_goal(req, xyz, q));
}

MotionResult Motion::free(const Vec3 & xyz, const Eigen::Quaterniond & q)
{
  auto req = request("ompl", "RRTConnectkConfigDefault");
  return execute(pose_goal(req, xyz, q));
}

GripResult Motion::grip(double gap, double timeout_s)
{
  if (!gripper_->wait_for_action_server(10s)) throw MotionError("gripper action not available");
  control_msgs::action::GripperCommand::Goal goal;
  goal.command.position = gap;
  goal.command.max_effort = 40.0;
  auto gh_future = gripper_->async_send_goal(goal);
  if (!wait_future(gh_future, 5.0) || !gh_future.get()) throw MotionError("gripper goal not accepted");
  auto res_future = gripper_->async_get_result(gh_future.get());
  if (!wait_future(res_future, timeout_s)) throw MotionError("gripper timed out");
  const auto wrapped = res_future.get();
  GripResult out;
  if (wrapped.result) {
    out.stalled = wrapped.result->stalled;
    out.reached_goal = wrapped.result->reached_goal;
    out.position = wrapped.result->position;
  }
  return out;
}

}  // namespace kr3_pick_place

namespace kr3_pick_place
{

MotionResult Motion::circ(const Vec3 & xyz, const Vec3 & interim, const Eigen::Quaterniond & q)
{
  auto req = request(kPilz, "CIRC");
  pose_goal(req, xyz, q);
  // Pilz reads the auxiliary point from path_constraints named "interim" (for the IK link).
  const Eigen::Isometry3d t_interim = make_iso(interim, q) * tcp_offset().inverse();
  moveit_msgs::msg::PositionConstraint pc;
  pc.header.frame_id = frame_;
  pc.link_name = ik_link_;
  geometry_msgs::msg::Pose p = iso_to_pose(t_interim);
  pc.constraint_region.primitive_poses = {p};
  pc.weight = 1.0;
  req.path_constraints.name = "interim";
  req.path_constraints.position_constraints = {pc};
  return execute(req);
}

}  // namespace kr3_pick_place
