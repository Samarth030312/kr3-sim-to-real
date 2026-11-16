// gz_scene_bridge - L1 physical cell (ADR-0006): mirrors the MoveIt planning scene into Gazebo.
//
// MoveIt decides WHAT exists (scene loader, apps, conveyor), Gazebo decides WHERE a free part
// physically is:
//   - every world collision object becomes a Gazebo model: static if it does not fit the
//     gripper (table, tray, pallet, belt), dynamic otherwise (mass, inertia, friction);
//   - an object attached to the robot in MoveIt (virtual gripper closed on it) is carried
//     rigidly with its attach link (pose set every follow period);
//   - after release, physics takes over; once the part is at rest, its measured pose is
//     written back into MoveIt, so placement errors at L1 are physical;
//   - if MoveIt moves a free object by more than move_tol (conveyor transport), Gazebo follows.
// Objects removed from MoveIt are removed from Gazebo.
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>

#include <shape_msgs/msg/solid_primitive.hpp>
#include <string>

#include <Eigen/Geometry>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/entity.pb.h>
#include <ignition/msgs/entity_factory.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/transport/Node.hh>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "kr3_gz/scene_model.hpp"

using namespace std::chrono_literals;
using moveit_msgs::msg::CollisionObject;

namespace
{
Eigen::Isometry3d to_iso(const geometry_msgs::msg::Pose & p)
{
  Eigen::Isometry3d t;
  tf2::fromMsg(p, t);
  return t;
}

kr3_gz::Pose to_pose(const Eigen::Isometry3d & t)
{
  kr3_gz::Pose out;
  out.p = {t.translation().x(), t.translation().y(), t.translation().z()};
  const Eigen::Quaterniond q(t.rotation());
  out.q = {q.x(), q.y(), q.z(), q.w()};
  return out;
}

void fill(ignition::msgs::Pose & m, const kr3_gz::Pose & p)
{
  m.mutable_position()->set_x(p.p[0]);
  m.mutable_position()->set_y(p.p[1]);
  m.mutable_position()->set_z(p.p[2]);
  m.mutable_orientation()->set_x(p.q[0]);
  m.mutable_orientation()->set_y(p.q[1]);
  m.mutable_orientation()->set_z(p.q[2]);
  m.mutable_orientation()->set_w(p.q[3]);
}
}  // namespace

class GzSceneBridge : public rclcpp::Node
{
public:
  GzSceneBridge() : Node("gz_scene_bridge")
  {
    world_ = declare_parameter<std::string>("world", "kr3_cell");
    frame_ = declare_parameter<std::string>("frame", "world");
    mp_.dynamic_max_width = declare_parameter<double>("dynamic_max_width", mp_.dynamic_max_width);
    mp_.density = declare_parameter<double>("density", mp_.density);
    mp_.mu = declare_parameter<double>("mu", mp_.mu);
    move_tol_ = declare_parameter<double>("move_tol", 0.002);
    rest_tol_ = declare_parameter<double>("rest_tol", 0.0003);
    rest_time_ = declare_parameter<double>("rest_time", 0.5);
    // grasp:=contact: the fingers carry the part by friction, so a held part stays a physics body
    // (no parking platform, no ghost); rigid (default) keeps the ADR-0006 carry
    contact_ = declare_parameter<bool>("contact_grasp", false);
    const double sync_period = declare_parameter<double>("sync_period", 0.2);
    const double follow_period = declare_parameter<double>("follow_period", 0.01);

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    get_ = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    apply_ = create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    status_ = create_publisher<std_msgs::msg::String>("/gz/scene_bridge/status", 10);
    gz_.Subscribe("/world/" + world_ + "/pose/info", &GzSceneBridge::on_poses, this);
    sync_timer_ = create_wall_timer(std::chrono::duration<double>(sync_period), [this] { request_scene(); });
    follow_timer_ = create_wall_timer(std::chrono::duration<double>(follow_period), [this] { follow(); });
    RCLCPP_INFO(get_logger(), "mirroring the MoveIt scene into Gazebo world '%s' (dynamic if footprint <= %.3f m)",
                world_.c_str(), mp_.dynamic_max_width);
  }

private:
  struct Obj
  {
    CollisionObject co;            // last world version from MoveIt
    bool dynamic{false};
    bool spawned{false};
    bool held{false};
    std::string attach_link;
    Eigen::Isometry3d in_link{Eigen::Isometry3d::Identity()};
    kr3_gz::Pose moveit;           // pose MoveIt last reported for the free object
    kr3_gz::Pose written;          // pose this bridge last wrote into MoveIt (or spawned at)
    std::optional<kr3_gz::Pose> gz;  // latest physical pose
    kr3_gz::Pose rest_ref;
    rclcpp::Time rest_since{0, 0, RCL_ROS_TIME};
    bool settled{true};
    int slot{-1};                // parking slot of a dynamic part (while it is carried)
    double half_h{0.025};        // half height (rest offset on the parking platform)
  };

  // ---------------------------------------------------------------- MoveIt -> Gazebo
  void request_scene()
  {
    if (pending_ || !get_->service_is_ready()) return;
    auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using C = moveit_msgs::msg::PlanningSceneComponents;
    req->components.components = C::WORLD_OBJECT_GEOMETRY | C::WORLD_OBJECT_NAMES | C::ROBOT_STATE_ATTACHED_OBJECTS;
    pending_ = true;
    const rclcpp::Time asked = now();  // the snapshot shows MoveIt as of (at least) this time
    get_->async_send_request(req, [this, asked](rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedFuture f) {
      pending_ = false;
      on_scene(f.get()->scene);
      std::lock_guard<std::mutex> lk(mtx_);
      scene_seen_ = asked;
    });
  }

  void on_scene(const moveit_msgs::msg::PlanningScene & scene)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    std::set<std::string> present;
    for (const auto & co : scene.world.collision_objects) {
      present.insert(co.id);
      auto it = objs_.find(co.id);
      const auto mp = kr3_gz::world_pose(co);
      if (!mp) continue;
      if (it == objs_.end()) {
        Obj o;
        o.co = co;
        o.dynamic = kr3_gz::is_dynamic(co, mp_);
        o.moveit = o.written = o.rest_ref = *mp;
        o.settled = !o.dynamic;  // a new dynamic part first settles (drops onto its support)
        o.rest_since = now();
        it = objs_.emplace(co.id, o).first;
        spawn(it->second);
        if (it->second.dynamic) prepare_carry(it->second);
        continue;
      }
      Obj & o = it->second;
      // External move = MoveIt itself changed the pose since the last poll AND it is not the
      // pose this bridge wrote (the write-back is asynchronous: until MoveIt has applied it, a
      // poll still shows the old pose, which must not be mistaken for a move).
      const bool moved_in_moveit =
        kr3_gz::distance(*mp, o.moveit) > move_tol_ && kr3_gz::distance(*mp, o.written) > move_tol_;
      o.co = co;
      o.moveit = *mp;
      if (o.held) {  // released: physics takes over from here, starting at rest
        o.held = false;
        if (!contact_) {
          set_pose(co.id, *mp);             // the parked part (at rest) reappears at the release pose
          set_pose(ghost(co.id), ghost_park(o));
        }  // contact: the part is where the fingers left it; measured below like any settling part
        unsettle(o);
        o.written = o.rest_ref = *mp;
        o.rest_since = now();
        RCLCPP_INFO(get_logger(), "%s released at (%.3f %.3f %.3f)", co.id.c_str(), mp->p[0], mp->p[1], mp->p[2]);
        continue;
      }
      if (moved_in_moveit) {  // e.g. conveyor transport or a trial reset: Gazebo follows
        set_pose(co.id, *mp);
        o.written = o.rest_ref = *mp;
        unsettle(o);
        o.rest_since = now();
      }
    }
    for (const auto & aco : scene.robot_state.attached_collision_objects) {
      present.insert(aco.object.id);
      auto it = objs_.find(aco.object.id);
      if (it == objs_.end()) continue;  // attached before we ever saw it in the world
      Obj & o = it->second;
      if (!o.held) {
        RCLCPP_INFO(get_logger(), "%s grasped (attached to %s)", aco.object.id.c_str(), aco.link_name.c_str());
        // A dynamic body moved only by set_pose keeps the velocity gravity gives it between
        // updates; after seconds of carrying it shot into the block below. Removing and
        // re-creating models at runtime proved unreliable (removal not effective). So: the
        // dynamic part rests on a parking platform outside the cell while a visual-only static
        // ghost follows the gripper; on release the part (still at rest) returns to the release pose.
        if (!contact_) set_pose(aco.object.id, park(o));
      }
      o.held = true;
      o.attach_link = aco.link_name;
      o.in_link = to_iso(aco.object.pose);
      if (!aco.object.primitive_poses.empty()) o.in_link = o.in_link * to_iso(aco.object.primitive_poses.front());
    }
    for (auto it = objs_.begin(); it != objs_.end();) {
      if (present.count(it->first)) { ++it; continue; }
      remove(it->first);
      if (it->second.dynamic) remove(ghost(it->first));
      it = objs_.erase(it);
    }
  }

  void spawn(Obj & o)
  {
    const std::string sdf = kr3_gz::sdf_for(o.co, o.dynamic, mp_);
    if (sdf.empty()) {
      RCLCPP_WARN(get_logger(), "%s: unsupported shape, not mirrored", o.co.id.c_str());
      return;
    }
    ignition::msgs::EntityFactory req;
    req.set_sdf(sdf);
    req.set_name(o.co.id);
    req.set_allow_renaming(false);
    fill(*req.mutable_pose(), o.moveit);
    ignition::msgs::Boolean rep;
    bool ok = false;
    const bool done = gz_.Request("/world/" + world_ + "/create", req, 3000, rep, ok);
    o.spawned = done && ok && rep.data();
    RCLCPP_INFO(get_logger(), "%s %s %s", o.spawned ? "spawned" : "FAILED to spawn",
                o.dynamic ? "dynamic" : "static", o.co.id.c_str());
  }

  static std::string ghost(const std::string & id) { return id + "__carried"; }

  kr3_gz::Pose park(const Obj & o) const  // resting place of the part while it is carried
  {
    kr3_gz::Pose p;
    p.p = {kParkX + 0.25 * park_col(o), -5.0 + 0.25 * park_row(o), o.half_h + 0.0005};
    return p;
  }

  kr3_gz::Pose ghost_park(const Obj & o) const
  {
    kr3_gz::Pose p;
    p.p = {kParkX + 0.25 * park_col(o), 5.0 + 0.25 * park_row(o), o.half_h};
    return p;
  }

  // parking grid, 40 slots per row (integer row/column of the slot index)
  static double park_col(const Obj & o) { const int col = o.slot % 40; return col; }
  static double park_row(const Obj & o) { const int row = o.slot / 40; return row; }

  bool create(const std::string & name, const std::string & sdf, const kr3_gz::Pose & at)
  {
    ignition::msgs::EntityFactory req;
    req.set_sdf(sdf);
    req.set_name(name);
    req.set_allow_renaming(false);
    fill(*req.mutable_pose(), at);
    ignition::msgs::Boolean rep;
    bool ok = false;
    return gz_.Request("/world/" + world_ + "/create", req, 3000, rep, ok) && ok && rep.data();
  }

  /// Once per dynamic part: a parking slot and its visual-only ghost (no runtime create/remove).
  void prepare_carry(Obj & o)
  {
    if (!parking_) {
      moveit_msgs::msg::CollisionObject pad;
      pad.id = "kr3_parking";
      shape_msgs::msg::SolidPrimitive b;
      b.type = shape_msgs::msg::SolidPrimitive::BOX;
      b.dimensions = {20.0, 20.0, 1.0};
      pad.primitives.push_back(b);
      kr3_gz::Pose at;
      at.p = {kParkX + 5.0, 0.0, -0.5};
      parking_ = create(pad.id, kr3_gz::sdf_for(pad, false, mp_), at);
    }
    o.slot = next_slot_++;
    const auto & d = o.co.primitives.front().dimensions;
    using P = shape_msgs::msg::SolidPrimitive;
    const auto type = o.co.primitives.front().type;
    o.half_h = type == P::BOX ? d[2] / 2 : type == P::CYLINDER ? d[0] / 2 : d[0];
    auto g = o.co;
    g.id = ghost(o.co.id);
    if (!create(g.id, kr3_gz::sdf_for(g, false, mp_, false), ghost_park(o))) {
      RCLCPP_WARN(get_logger(), "%s: ghost not created, carry will not be visible", o.co.id.c_str());
    }
  }

  void remove(const std::string & id)
  {
    ignition::msgs::Entity req;
    req.set_name(id);
    req.set_type(ignition::msgs::Entity::MODEL);
    ignition::msgs::Boolean rep;
    bool ok = false;
    gz_.Request("/world/" + world_ + "/remove", req, 3000, rep, ok);
    RCLCPP_INFO(get_logger(), "removed %s", id.c_str());
  }

  void set_pose(const std::string & id, const kr3_gz::Pose & p)
  {
    ignition::msgs::Pose req;
    req.set_name(id);
    fill(req, p);
    std::function<void(const ignition::msgs::Boolean &, const bool)> cb = [](const ignition::msgs::Boolean &, const bool) {};
    gz_.Request("/world/" + world_ + "/set_pose", req, cb);
  }

  // ---------------------------------------------------------------- held objects follow the gripper
  void follow()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    for (auto & [id, o] : objs_) {
      if (!o.held || !o.spawned || contact_) continue;  // contact: no ghost, physics carries
      try {
        const auto tf = tf_->lookupTransform(frame_, o.attach_link, tf2::TimePointZero);
        set_pose(ghost(id), to_pose(tf2::transformToEigen(tf) * o.in_link));
      } catch (const tf2::TransformException &) {
      }
    }
  }

  // ---------------------------------------------------------------- Gazebo -> MoveIt (resting parts)
  void on_poses(const ignition::msgs::Pose_V & msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    const rclcpp::Time t = now();
    for (int i = 0; i < msg.pose_size(); ++i) {
      const auto & m = msg.pose(i);
      auto it = objs_.find(m.name());
      if (it == objs_.end() || !it->second.dynamic) continue;
      Obj & o = it->second;
      kr3_gz::Pose p;
      p.p = {m.position().x(), m.position().y(), m.position().z()};
      p.q = {m.orientation().x(), m.orientation().y(), m.orientation().z(), m.orientation().w()};
      o.gz = p;
      if (o.held) continue;
      if (o.settled) {
        // a resting part that something else moved (pushed, knocked off): measure it again
        if (kr3_gz::distance(p, o.written) <= move_tol_) continue;
        RCLCPP_WARN(get_logger(), "%s disturbed: %.1f mm from its rest pose", m.name().c_str(),
                    1000.0 * kr3_gz::distance(p, o.written));
        unsettle(o);
        o.rest_ref = p;
        o.rest_since = t;
        continue;
      }
      if (kr3_gz::distance(p, o.rest_ref) > rest_tol_) {  // still moving
        o.rest_ref = p;
        o.rest_since = t;
        continue;
      }
      // Write the rest pose only once a scene snapshot requested after the rest began has been
      // applied (on_scene follows any MoveIt move first). Otherwise a stale rest pose could
      // overwrite a newer move by another node: C04 E521 L1, part_5 measured at its spawn spot
      // while the bridge was blocked creating a ghost, written over the conveyor's transport,
      // and the belt then dropped the part as "taken off". Settled only once the pose is sent.
      if ((t - o.rest_since).seconds() >= rest_time_ && scene_seen_ > o.rest_since && write_back(o, p)) {
        o.settled = true;
      }
    }
  }

  // A settled part starts moving again (released, transported, pushed). Reported as
  // "<id> moving" so a client knows its scene pose is no longer the measured one until the next
  // "<id> at rest" (PickPlace::wait_measured_rest).
  void unsettle(Obj & o)
  {
    if (o.settled) {
      std_msgs::msg::String s;
      s.data = o.co.id + " moving";
      status_->publish(s);
      RCLCPP_INFO(get_logger(), "%s", s.data.c_str());
    }
    o.settled = false;
  }

  // Sends the measured rest pose to MoveIt; "<id> at rest" follows once MoveIt has applied it.
  // Returns false (nothing sent) while move_group's apply service is unavailable. Before, the
  // part was marked settled anyway and its "at rest" never came (#17: the client waited 5 s).
  bool write_back(Obj & o, const kr3_gz::Pose & p)
  {
    if (!apply_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s at rest, apply_planning_scene not ready: retrying",
                           o.co.id.c_str());
      return false;
    }
    const double err = kr3_gz::distance(p, o.written);
    o.written = p;
    auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    req->scene.is_diff = true;
    req->scene.robot_state.is_diff = true;
    CollisionObject co;
    co.id = o.co.id;
    co.header.frame_id = frame_;
    co.operation = CollisionObject::MOVE;
    co.pose.position.x = p.p[0];
    co.pose.position.y = p.p[1];
    co.pose.position.z = p.p[2];
    co.pose.orientation.x = p.q[0];
    co.pose.orientation.y = p.q[1];
    co.pose.orientation.z = p.q[2];
    co.pose.orientation.w = p.q[3];
    req->scene.world.collision_objects.push_back(co);
    std_msgs::msg::String s;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "%s at rest (%.4f %.4f %.4f), %.2f mm from release pose", co.id.c_str(), p.p[0],
                  p.p[1], p.p[2], 1000.0 * err);
    s.data = buf;
    // "<id> at rest" is published once MoveIt has applied the pose: a client that waits for it
    // (PickPlace::wait_measured_rest) then reads the measured pose from the planning scene
    apply_->async_send_request(
      req, [this, s, id = co.id](rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedFuture f) {
        bool ok = false;
        try {
          ok = f.get()->success;
          if (!ok) RCLCPP_WARN(get_logger(), "MoveIt refused the rest pose: %s", s.data.c_str());
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "apply_planning_scene failed: %s", e.what());
        }
        if (ok) {
          status_->publish(s);
          return;
        }
        // not applied: measure again (after rest_time) and resend, instead of announcing a rest
        // pose MoveIt does not hold
        std::lock_guard<std::mutex> lk(mtx_);
        auto it = objs_.find(id);
        if (it != objs_.end() && !it->second.held) {
          it->second.settled = false;
          it->second.rest_since = now();
        }
      });
    RCLCPP_INFO(get_logger(), "%s", buf);
    return true;
  }

  std::string world_, frame_;
  kr3_gz::ModelParams mp_;
  rclcpp::Time scene_seen_{0, 0, RCL_ROS_TIME};  // request time of the newest applied scene snapshot
  bool contact_{false};
  double move_tol_, rest_tol_, rest_time_;
  ignition::transport::Node gz_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr sync_timer_, follow_timer_;
  std::mutex mtx_;
  std::map<std::string, Obj> objs_;
  bool pending_{false};
  bool parking_{false};
  int next_slot_{0};
  static constexpr double kParkX = 40.0;  // parking platform far outside the cell
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GzSceneBridge>());
  rclcpp::shutdown();
  return 0;
}
