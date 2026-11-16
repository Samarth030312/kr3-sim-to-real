// Virtual gripper backend (roadmap blueprint 5, P5/P6 "ghost" grasp).
//
// Serves control_msgs/GripperCommand on /gripper_controller/gripper_cmd.
//   goal.command.position = desired gap between the fingers [m] (0 = closed, stroke = open)
//
// Closing: the nearest world object whose centre is within `grasp_tolerance` of gripper_tcp and
// whose width fits between the open fingers is attached to gripper_tcp in the MoveIt planning
// scene; the fingers stop 0.5 mm short of the object (result.stalled = true).
// Opening: the held object is detached and returned to the world where it is.
//
// The application only ever talks to the action. In P8 this backend is swapped for the real
// gripper driver (KR C4 digital output -> valve) with the same action interface.
//
// contact:=true (L1 with grasp:=contact): the fingers are physical. The node commands them
// through `finger_command_topic` (a position controller whose force is capped by the URDF
// finger effort, i.e. a force-limited squeeze), reads them back from /joint_states (it does not
// publish finger states itself, the hardware does) and decides the grasp from where they stall:
// stopped within `stall_margin` of the part width = grasped (the part is then attached in MoveIt
// for planning only; Gazebo carries it by friction); closed further = missed.
#include <exception>
#include <cstdio>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "kr3_gripper_sim/gripper_logic.hpp"
#include "moveit_msgs/msg/attached_collision_object.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "urdf/model.h"

using namespace std::chrono_literals;

class VirtualGripper : public rclcpp::Node
{
public:
  using GripperCommand = control_msgs::action::GripperCommand;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GripperCommand>;
  using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
  using ApplyPlanningScene = moveit_msgs::srv::ApplyPlanningScene;

  VirtualGripper()
  : Node("virtual_gripper")
  {
    const auto urdf_xml = declare_parameter<std::string>("robot_description", "");
    tcp_link_ = declare_parameter<std::string>("tcp_link", "gripper_tcp");
    world_ = declare_parameter<std::string>("world_frame", "world");
    tolerance_ = declare_parameter<double>("grasp_tolerance", 0.02);
    speed_ = declare_parameter<double>("finger_speed", 0.05);  // m/s per finger
    joint_ = declare_parameter<std::string>("finger_joint", "finger_left_joint");
    mimic_ = declare_parameter<std::string>("mimic_joint", "finger_right_joint");
    contact_ = declare_parameter<bool>("contact", false);
    // L1: Gazebo publishes the finger joints (joint_state_broadcaster); a second publisher made
    // them alternate between two values during every grasp, so the node stays silent there
    hw_fingers_ = declare_parameter<bool>("hardware_fingers", false) || contact_;
    stall_margin_ = declare_parameter<double>("stall_margin", 0.003);  // [m] of the gap
    const auto cmd_topic = declare_parameter<std::string>("finger_command_topic", "/finger_controller/commands");

    max_finger_ = 0.025;
    urdf::Model model;
    if (!urdf_xml.empty() && model.initString(urdf_xml)) {
      auto j = model.getJoint(joint_);
      if (j && j->limits) {max_finger_ = j->limits->upper;}
    }
    finger_ = max_finger_;  // start open

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    if (contact_) {
      // physical fingers: commanded through the controller, measured from the hardware
      cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(cmd_topic, 10);
      js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 50, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
          // Gazebo (Fortress) ignores the URDF mimic: the fingers move independently and an
          // off-centre part stops them at different openings. The gap is left + right, so the
          // node's finger_ (half the gap) is their mean.
          std::lock_guard<std::mutex> lk(mtx_);
          for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
            if (m->name[i] == joint_) left_ = m->position[i];
            if (m->name[i] == mimic_) right_ = m->position[i];
          }
          if (left_ && right_) {
            finger_ = 0.5 * (*left_ + *right_);
            measured_ = true;
          }
        }, rclcpp::SubscriptionOptions());
    } else if (!hw_fingers_) {
      js_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    }
    held_pub_ = create_publisher<std_msgs::msg::String>("/gripper/held_object", 10);
    get_scene_ = create_client<GetPlanningScene>("/get_planning_scene",
        rmw_qos_profile_services_default, cb_);
    apply_scene_ = create_client<ApplyPlanningScene>("/apply_planning_scene",
        rmw_qos_profile_services_default, cb_);
    timer_ = create_wall_timer(20ms, [this] {publish_state();}, cb_);
    server_ = rclcpp_action::create_server<GripperCommand>(
      this, "/gripper_controller/gripper_cmd",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperCommand::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        std::thread([this, gh] {execute(gh);}).detach();
      },
      rcl_action_server_get_default_options(), cb_);
    RCLCPP_INFO(get_logger(), "virtual gripper ready: stroke %.0f mm, TCP '%s'",
      2 * max_finger_ * 1000, tcp_link_.c_str());
  }

private:
  // --- state ---------------------------------------------------------------------------
  void publish_state()
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    std_msgs::msg::String held;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      js.name = {joint_, mimic_};
      js.position = {finger_, finger_};
      held.data = held_.value_or("");
    }
    if (js_pub_) js_pub_->publish(js);  // contact mode: the hardware publishes the fingers
    held_pub_->publish(held);
  }

  // contact mode: command both fingers and wait until they reach `target` or stall (on a part).
  // Returns the measured finger position, or nullopt on cancel / no feedback.
  std::optional<double> move_fingers_physical(double target, const std::shared_ptr<GoalHandle> & gh)
  {
    target = std::clamp(target, 0.0, max_finger_);
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data = {target, target};
    double last = -1.0;
    int still = 0;
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      if (gh->is_canceling()) return std::nullopt;
      cmd_pub_->publish(cmd);  // republished: a controller restart must not lose the command
      double pos;
      bool have;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        pos = finger_;
        have = measured_;
      }
      if (have) {
        if (std::abs(pos - target) < 2e-4) return pos;          // reached
        still = std::abs(pos - last) < 2e-5 ? still + 1 : 0;   // stalled for 10 cycles (0.2 s)
        if (still >= 10) return pos;
        last = pos;
        auto fb = std::make_shared<GripperCommand::Feedback>();
        fb->position = 2 * pos;
        gh->publish_feedback(fb);
      }
      std::this_thread::sleep_for(20ms);
    }
    std::lock_guard<std::mutex> lk(mtx_);
    return measured_ ? std::optional<double>(finger_) : std::nullopt;
  }

  bool move_fingers(double target, const std::shared_ptr<GoalHandle> & gh)
  {
    target = std::clamp(target, 0.0, max_finger_);
    const double dt = 0.02;
    while (rclcpp::ok()) {
      if (gh->is_canceling()) {return false;}
      double pos;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        const double err = target - finger_;
        if (std::abs(err) < 1e-5) {
          finger_ = target;
          return true;
        }
        finger_ += std::copysign(std::min(std::abs(err), speed_ * dt), err);
        pos = finger_;
      }
      auto fb = std::make_shared<GripperCommand::Feedback>();
      fb->position = 2 * pos;
      gh->publish_feedback(fb);
      std::this_thread::sleep_for(std::chrono::duration<double>(dt));
    }
    return false;
  }

  // --- planning scene ------------------------------------------------------------------
  std::optional<std::array<double, 3>> tcp_xyz()
  {
    try {
      auto t = tf_buffer_->lookupTransform(world_, tcp_link_, tf2::TimePointZero);
      return std::array<double, 3>{t.transform.translation.x, t.transform.translation.y,
        t.transform.translation.z};
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "no TF %s->%s: %s", world_.c_str(), tcp_link_.c_str(), e.what());
      return std::nullopt;
    }
  }

  std::vector<moveit_msgs::msg::CollisionObject> world_objects()
  {
    if (!get_scene_->wait_for_service(2s)) {return {};}
    auto req = std::make_shared<GetPlanningScene::Request>();
    req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
      moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY;
    auto fut = get_scene_->async_send_request(req);
    if (fut.wait_for(5s) != std::future_status::ready) {return {};}
    return fut.get()->scene.world.collision_objects;
  }

  bool apply(const moveit_msgs::msg::AttachedCollisionObject & aco)
  {
    if (!apply_scene_->wait_for_service(2s)) {return false;}
    auto req = std::make_shared<ApplyPlanningScene::Request>();
    req->scene.is_diff = true;
    req->scene.robot_state.is_diff = true;
    req->scene.robot_state.attached_collision_objects = {aco};
    auto fut = apply_scene_->async_send_request(req);
    if (fut.wait_for(5s) != std::future_status::ready) {return false;}
    return fut.get()->success;
  }

  bool attach(const std::string & id)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = tcp_link_;
    aco.object.id = id;  // no geometry: MoveIt moves the world object onto the link
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = {"gripper_base", "finger_left", "finger_right", tcp_link_};
    return apply(aco);
  }

  bool detach(const std::string & id)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = tcp_link_;
    aco.object.id = id;  // REMOVE from the link -> MoveIt returns it to the world
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    return apply(aco);
  }

  // --- action --------------------------------------------------------------------------
  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const double target = gh->get_goal()->command.position / 2.0;
    auto result = std::make_shared<GripperCommand::Result>();
    double current;
    std::optional<std::string> held;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      current = finger_;
      held = held_;
    }
    std::optional<std::string> grasp_id;
    double grasp_w = 0.0;
    if (target < current && !held) {
      if (auto tcp = tcp_xyz()) {
        auto objs = world_objects();
        auto c = kr3_gripper_sim::select_object(objs, *tcp, 2 * current, tolerance_);
        if (c.object && c.width / 2.0 > target) {
          grasp_id = c.object->id;
          grasp_w = c.width;
        }
      }
    }
    if (contact_) {
      execute_physical(gh, target, current, held, grasp_id, grasp_w, result);
      return;
    }
    // stop 0.5 mm short of contact: a ghost grasp must not leave the released object touching
    // the fingers (MoveIt would then report every next start state in collision)
    const double stop_at = grasp_id ? grasp_w / 2.0 + 0.0005 : target;
    if (!move_fingers(stop_at, gh)) {
      std::lock_guard<std::mutex> lk(mtx_);
      result->position = 2 * finger_;
      gh->canceled(result);
      return;
    }
    if (grasp_id) {
      if (attach(*grasp_id)) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          held_ = grasp_id;
        }
        RCLCPP_INFO(get_logger(), "grasped '%s' (width %.1f mm)", grasp_id->c_str(), grasp_w * 1000);
        result->stalled = true;
        result->reached_goal = false;
      } else {
        RCLCPP_ERROR(get_logger(), "attach of '%s' failed", grasp_id->c_str());
        result->stalled = false;
        result->reached_goal = false;
      }
    } else {
      if (held && target > current) {
        detach(*held);
        {
          std::lock_guard<std::mutex> lk(mtx_);
          held_.reset();
        }
        RCLCPP_INFO(get_logger(), "released '%s'", held->c_str());
      }
      result->stalled = false;
      result->reached_goal = true;
    }
    {
      std::lock_guard<std::mutex> lk(mtx_);
      result->position = 2 * finger_;
    }
    result->effort = 0.0;
    gh->succeed(result);
  }

  // contact mode: close on the part (squeeze to fully closed, the effort limit caps the force) and
  // judge the grasp by where the fingers stall; open first, then release in MoveIt.
  void execute_physical(const std::shared_ptr<GoalHandle> & gh, double target, double current,
                        const std::optional<std::string> & held, const std::optional<std::string> & grasp_id,
                        double grasp_w, const std::shared_ptr<GripperCommand::Result> & result)
  {
    const bool closing = target < current;
    const auto pos = move_fingers_physical(grasp_id ? 0.0 : target, gh);
    if (!pos) {
      result->position = 2 * current;
      gh->canceled(result);
      return;
    }
    result->position = 2 * *pos;
    result->effort = 0.0;
    if (grasp_id) {
      const double gap = 2 * *pos;
      if (gap >= grasp_w - stall_margin_) {  // stalled on the part
        if (attach(*grasp_id)) {
          std::lock_guard<std::mutex> lk(mtx_);
          held_ = grasp_id;
        }
        RCLCPP_INFO(get_logger(), "grasped '%s' by contact: gap %.1f mm on a %.1f mm part", grasp_id->c_str(),
                    gap * 1000, grasp_w * 1000);
        result->stalled = true;
        result->reached_goal = false;
      } else {
        RCLCPP_WARN(get_logger(), "missed '%s': fingers closed to %.1f mm (part %.1f mm)", grasp_id->c_str(),
                    gap * 1000, grasp_w * 1000);
        result->stalled = false;
        result->reached_goal = true;
      }
    } else {
      if (held && !closing) {
        detach(*held);  // fingers are open: the part is already free in the physics
        {
          std::lock_guard<std::mutex> lk(mtx_);
          held_.reset();
        }
        RCLCPP_INFO(get_logger(), "released '%s'", held->c_str());
      }
      result->stalled = false;
      result->reached_goal = true;
    }
    gh->succeed(result);
  }

  std::string tcp_link_, world_, joint_, mimic_;
  double tolerance_{0.02}, speed_{0.05}, max_finger_{0.025}, stall_margin_{0.003};
  bool contact_{false}, hw_fingers_{false}, measured_{false};
  std::mutex mtx_;
  double finger_{0.025};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  std::optional<double> left_, right_;  // measured finger openings (contact mode)
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  std::optional<std::string> held_;

  rclcpp::CallbackGroup::SharedPtr cb_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr held_pub_;
  rclcpp::Client<GetPlanningScene>::SharedPtr get_scene_;
  rclcpp::Client<ApplyPlanningScene>::SharedPtr apply_scene_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_action::Server<GripperCommand>::SharedPtr server_;
};

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VirtualGripper>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}

// An exception must not escape main: std::terminate would skip the destructors (bags and DB
// entries are closed there). Catching unwinds the stack, logs the reason and exits non-zero.
int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "virtual_gripper: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "virtual_gripper: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
