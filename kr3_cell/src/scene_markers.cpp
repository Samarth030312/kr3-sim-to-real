// scene_markers - the MoveIt planning scene as visualization markers (/cell/scene_markers).
//
// Polls move_group's /get_planning_scene and publishes every collision object (world and
// attached to the gripper) as markers, so a session bag shows the cell in Foxglove or RViz:
// tables, pallets, fixtures, the parts and where each part is at every moment. At L1 the
// scene holds the rest poses measured in Gazebo (gz_scene_bridge writes them back), so the
// markers show the physics result, not the planned target.
//
// Colours: fixtures grey, parts (largest dimension <= part_max_m) blue, a held part orange.
// A text label above the cell shows the supervisor mode from /cell/status (green ARMED, blue
// MOVING, amber SHADOW, red FAULT, grey otherwise), so a recording shows why the arm moves or stops.
//
// Parameters
//   rate_hz     poll rate                         (default: 5)
//   part_max_m  largest dimension of a part [m]   (default: 0.06)
#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <kr3_interfaces/msg/cell_status.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

using moveit_msgs::msg::CollisionObject;
using shape_msgs::msg::SolidPrimitive;
using visualization_msgs::msg::Marker;

namespace
{

// a * b for poses (rotation as quaternion)
geometry_msgs::msg::Pose compose(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  const auto & q = a.orientation;
  const auto & r = b.orientation;
  // rotate b.position by q
  const double vx = b.position.x, vy = b.position.y, vz = b.position.z;
  const double tx = 2.0 * (q.y * vz - q.z * vy), ty = 2.0 * (q.z * vx - q.x * vz), tz = 2.0 * (q.x * vy - q.y * vx);
  geometry_msgs::msg::Pose out;
  out.position.x = a.position.x + vx + q.w * tx + (q.y * tz - q.z * ty);
  out.position.y = a.position.y + vy + q.w * ty + (q.z * tx - q.x * tz);
  out.position.z = a.position.z + vz + q.w * tz + (q.x * ty - q.y * tx);
  out.orientation.w = q.w * r.w - q.x * r.x - q.y * r.y - q.z * r.z;
  out.orientation.x = q.w * r.x + q.x * r.w + q.y * r.z - q.z * r.y;
  out.orientation.y = q.w * r.y - q.x * r.z + q.y * r.w + q.z * r.x;
  out.orientation.z = q.w * r.z + q.x * r.y - q.y * r.x + q.z * r.w;
  return out;
}

bool unset(const geometry_msgs::msg::Quaternion & q) { return q.x == 0 && q.y == 0 && q.z == 0 && q.w == 0; }

}  // namespace

class SceneMarkers : public rclcpp::Node
{
public:
  SceneMarkers() : Node("scene_markers")
  {
    part_max_ = declare_parameter<double>("part_max_m", 0.06);
    const double rate = std::max(0.5, declare_parameter<double>("rate_hz", 5.0));
    pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/cell/scene_markers", 10);
    client_ = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    status_sub_ = create_subscription<kr3_interfaces::msg::CellStatus>(
      "/cell/status", rclcpp::QoS(20).transient_local(), [this](kr3_interfaces::msg::CellStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        mode_ = m->mode;
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { poll(); });
  }

private:
  void poll()
  {
    if (pending_ || !client_->service_is_ready()) return;
    auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
                                 moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS;
    pending_ = true;
    client_->async_send_request(req, [this](rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedFuture f) {
      pending_ = false;
      publish(f.get()->scene);
    });
  }

  void add_object(visualization_msgs::msg::MarkerArray & out, const CollisionObject & co, bool held, int & id)
  {
    geometry_msgs::msg::Pose base = co.pose;
    if (unset(base.orientation)) base.orientation.w = 1.0;
    for (size_t i = 0; i < co.primitives.size(); ++i) {
      const auto & p = co.primitives[i];
      Marker m;
      m.header.frame_id = co.header.frame_id.empty() ? "world" : co.header.frame_id;
      m.header.stamp = now();
      m.ns = co.id;
      m.id = id++;
      m.action = Marker::ADD;
      m.frame_locked = true;  // a held part follows the gripper between two polls
      auto local = i < co.primitive_poses.size() ? co.primitive_poses[i] : geometry_msgs::msg::Pose();
      if (unset(local.orientation)) local.orientation.w = 1.0;
      m.pose = compose(base, local);
      double largest = 0.0;
      const auto & d = p.dimensions;
      if (p.type == SolidPrimitive::BOX && d.size() >= 3) {
        m.type = Marker::CUBE;
        m.scale.x = d[0]; m.scale.y = d[1]; m.scale.z = d[2];
        largest = std::max({d[0], d[1], d[2]});
      } else if (p.type == SolidPrimitive::CYLINDER && d.size() >= 2) {
        m.type = Marker::CYLINDER;  // dimensions: height, radius
        m.scale.x = m.scale.y = 2.0 * d[1]; m.scale.z = d[0];
        largest = std::max(d[0], 2.0 * d[1]);
      } else if (p.type == SolidPrimitive::SPHERE && !d.empty()) {
        m.type = Marker::SPHERE;
        m.scale.x = m.scale.y = m.scale.z = 2.0 * d[0];
        largest = 2.0 * d[0];
      } else {
        continue;  // cones and meshes are not used in the cell scenes
      }
      if (held) {
        m.color.r = 1.0f; m.color.g = 0.55f; m.color.b = 0.0f; m.color.a = 1.0f;
      } else if (largest <= part_max_) {
        m.color.r = 0.15f; m.color.g = 0.45f; m.color.b = 0.95f; m.color.a = 1.0f;
      } else {
        m.color.r = 0.55f; m.color.g = 0.55f; m.color.b = 0.58f; m.color.a = 0.6f;
      }
      out.markers.push_back(m);
    }
  }

  void publish(const moveit_msgs::msg::PlanningScene & scene)
  {
    visualization_msgs::msg::MarkerArray out;
    Marker clear;
    clear.action = Marker::DELETEALL;
    out.markers.push_back(clear);
    int id = 0;
    for (const auto & co : scene.world.collision_objects) add_object(out, co, false, id);
    for (const auto & aco : scene.robot_state.attached_collision_objects) {
      auto co = aco.object;
      if (co.header.frame_id.empty()) co.header.frame_id = aco.link_name;
      add_object(out, co, true, id);
    }
    out.markers.push_back(mode_label(id));
    pub_->publish(out);
  }

  Marker mode_label(int id)
  {
    std::string mode;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      mode = mode_.empty() ? "NO SUPERVISOR" : mode_;
    }
    Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now();
    m.ns = "supervisor_mode";
    m.id = id;
    m.type = Marker::TEXT_VIEW_FACING;
    m.action = Marker::ADD;
    m.pose.position.x = 0.0;
    m.pose.position.y = 0.0;
    m.pose.position.z = 0.85;  // above the arm at full height
    m.pose.orientation.w = 1.0;
    m.scale.z = 0.06;          // text height [m]
    m.text = mode;
    float r = 0.6f, g = 0.6f, b = 0.6f;
    if (mode == "ARMED") { r = 0.1f; g = 0.8f; b = 0.2f; }
    else if (mode == "MOVING") { r = 0.2f; g = 0.5f; b = 1.0f; }
    else if (mode == "SHADOW") { r = 1.0f; g = 0.7f; b = 0.0f; }
    else if (mode == "FAULT") { r = 1.0f; g = 0.1f; b = 0.1f; }
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0f;
    return m;
  }

  double part_max_{0.06};
  std::mutex mtx_;
  std::string mode_;
  rclcpp::Subscription<kr3_interfaces::msg::CellStatus>::SharedPtr status_sub_;
  bool pending_{false};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SceneMarkers>());
  rclcpp::shutdown();
  return 0;
}
