// conveyor_sim: belt conveyor for the KR3 cell, simulated in the MoveIt planning scene.
//
// Parts (boxes) are spawned at the belt start at `spawn_period` and carried along +y at
// `speed` by MOVEing their collision objects. A photo-eye at `stop_y` stops the belt when the
// leading part arrives and reports it:
//   /conveyor/part_present  std_msgs/Bool   (latched)
//   /conveyor/part_id       std_msgs/String (latched)
//   /conveyor/belt          visualization_msgs/MarkerArray (moving belt slats, photo-eye beam)
//   /conveyor/start, /conveyor/stop  std_srvs/Trigger
// On start, parts that are no longer where the belt left them (picked) are forgotten, so a
// part placed elsewhere is never dragged back onto the belt. At L4 the same interface is
// served by the real conveyor's PLC / KR C4 I/O.
#include <exception>
#include <cstdio>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

using namespace std::chrono_literals;

class ConveyorSim : public rclcpp::Node
{
public:
  using Apply = moveit_msgs::srv::ApplyPlanningScene;
  using Get = moveit_msgs::srv::GetPlanningScene;
  using Trigger = std_srvs::srv::Trigger;

  ConveyorSim()
  : Node("conveyor_sim")
  {
    belt_x_ = declare_parameter("belt_x", 0.34);
    start_y_ = declare_parameter("belt_start_y", -0.52);
    end_y_ = declare_parameter("belt_end_y", 0.04);
    stop_y_ = declare_parameter("stop_y", -0.08);
    belt_top_z_ = declare_parameter("belt_top_z", 0.04);
    belt_width_ = declare_parameter("belt_width", 0.08);
    speed_ = declare_parameter("speed", 0.06);
    spawn_period_ = declare_parameter("spawn_period", 3.0);
    max_parts_ = declare_parameter("max_parts", 0);  // 0 = unlimited
    min_gap_ = declare_parameter("min_gap", 0.08);
    auto sz = declare_parameter<std::vector<double>>("part_size", {0.03, 0.03, 0.05});
    part_size_ = {sz.at(0), sz.at(1), sz.at(2)};
    rate_ = declare_parameter("rate", 20.0);
    running_ = declare_parameter("auto_start", true);

    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    timer_cb_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    apply_ = create_client<Apply>("/apply_planning_scene", rmw_qos_profile_services_default, cb_);
    get_ = create_client<Get>("/get_planning_scene", rmw_qos_profile_services_default, cb_);
    rclcpp::QoS latched(1);
    latched.reliable().transient_local();
    present_pub_ = create_publisher<std_msgs::msg::Bool>("/conveyor/part_present", latched);
    id_pub_ = create_publisher<std_msgs::msg::String>("/conveyor/part_id", latched);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/conveyor/belt", 10);
    start_srv_ = create_service<Trigger>("/conveyor/start",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {on_start(*res);},
      rmw_qos_profile_services_default, cb_);
    stop_srv_ = create_service<Trigger>("/conveyor/stop",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        std::lock_guard<std::mutex> lk(mtx_);
        running_ = false;
        res->success = true;
        res->message = "belt stopped";
      }, rmw_qos_profile_services_default, cb_);
    publish_present(false, "");
    const auto period = std::chrono::duration<double>(1.0 / rate_);
    // node clock, not wall time: at L1 (use_sim_time) the belt advances speed * dt of simulated
    // time, so it runs at `speed` in the physics even when Gazebo is slower than real time
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(period)),
      [this] {tick();}, timer_cb_);
    RCLCPP_INFO(get_logger(), "conveyor: belt x=%.3f y %.2f..%.2f, photo-eye y=%.3f, %.3f m/s",
                belt_x_, start_y_, end_y_, stop_y_, speed_);
  }

private:
  struct Part
  {
    std::string id;
    double y;
  };

  double part_z() const { return belt_top_z_ + part_size_[2] / 2.0 + 0.001; }

  moveit_msgs::msg::CollisionObject object(const Part & p, int8_t op) const
  {
    moveit_msgs::msg::CollisionObject co;
    co.id = p.id;
    co.header.frame_id = "world";
    co.operation = op;
    if (op == moveit_msgs::msg::CollisionObject::ADD) {
      shape_msgs::msg::SolidPrimitive prim;
      prim.type = shape_msgs::msg::SolidPrimitive::BOX;
      prim.dimensions = {part_size_[0], part_size_[1], part_size_[2]};
      co.primitives = {prim};
      geometry_msgs::msg::Pose ident;
      ident.orientation.w = 1.0;
      co.primitive_poses = {ident};
    }
    co.pose.position.x = belt_x_;
    co.pose.position.y = p.y;
    co.pose.position.z = part_z();
    co.pose.orientation.w = 1.0;
    return co;
  }

  void publish_present(bool present, const std::string & id)
  {
    std_msgs::msg::Bool b;
    b.data = present;
    present_pub_->publish(b);
    std_msgs::msg::String s;
    s.data = id;
    id_pub_->publish(s);
  }

  bool ready_for_scene()
  {
    if (scene_ready_) return true;
    scene_ready_ = apply_->service_is_ready();  // move_group is up
    return scene_ready_;
  }

  // State advances every tick; the planning scene is updated through the (ordered, synchronous)
  // apply service with at most one request in flight, so the pose MoveIt holds for a part is
  // never older than what was last sent, and the photo-eye is reported only after the part's
  // final pose is in the scene.
  void tick()
  {
    if (!ready_for_scene()) return;
    const double dt = 1.0 / rate_;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (running_) {
        since_spawn_ += dt;
        std::sort(parts_.begin(), parts_.end(), [](const Part & a, const Part & b) {return a.y > b.y;});
        double step = speed_ * dt;
        for (const auto & p : parts_) {
          if (p.y < stop_y_ - 1e-9 && p.y + step >= stop_y_) step = std::min(step, stop_y_ - p.y);
        }
        for (auto & p : parts_) {
          const bool at_eye = std::abs(p.y - stop_y_) < 1e-9;
          if (at_eye && !released_.count(p.id)) continue;
          p.y += step;
        }
        for (const auto & p : parts_) {
          if (std::abs(p.y - stop_y_) < 1e-9 && !released_.count(p.id)) {
            running_ = false;
            tripped_ = p.id;
          }
        }
        parts_.erase(std::remove_if(parts_.begin(), parts_.end(), [&](const Part & p) {
            if (p.y > end_y_) {
              removes_.push_back(p.id);
              return true;
            }
            return false;
          }), parts_.end());
        const bool room = std::none_of(parts_.begin(), parts_.end(), [&](const Part & p) {
            return p.y < start_y_ + min_gap_;
          });
        if (running_ && since_spawn_ >= spawn_period_ && room && (max_parts_ <= 0 || spawned_ < max_parts_)) {
          Part p{"part_" + std::to_string(spawned_++), start_y_};
          parts_.push_back(p);
          adds_.push_back(p.id);
          since_spawn_ = 0.0;
        }
        dirty_ = true;
        phase_ += speed_ * dt;
      }
      if ((dirty_ || !tripped_.empty()) && !pending_) send_locked();
    }
    publish_markers();
  }

  void send_locked()
  {
    moveit_msgs::msg::PlanningScene ps;
    ps.is_diff = true;
    ps.robot_state.is_diff = true;
    for (const auto & id : removes_) {
      moveit_msgs::msg::CollisionObject co;
      co.id = id;
      co.header.frame_id = "world";
      co.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      ps.world.collision_objects.push_back(co);
    }
    for (const auto & p : parts_) {
      const bool is_new = std::find(adds_.begin(), adds_.end(), p.id) != adds_.end();
      ps.world.collision_objects.push_back(object(p, is_new ? moveit_msgs::msg::CollisionObject::ADD
                                                             : moveit_msgs::msg::CollisionObject::MOVE));
    }
    removes_.clear();
    adds_.clear();
    dirty_ = false;
    const std::string report = tripped_;
    tripped_.clear();
    pending_ = true;
    auto req = std::make_shared<Apply::Request>();
    req->scene = ps;
    apply_->async_send_request(req, [this, report](rclcpp::Client<Apply>::SharedFuture) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          pending_ = false;
        }
        if (!report.empty()) {
          publish_present(true, report);
          RCLCPP_INFO(get_logger(), "photo-eye: %s at the pick station, belt stopped", report.c_str());
        }
      });
  }

  void on_start(Trigger::Response & res)
  {
    // forget parts that were taken off the belt (not in the world any more, or moved away)
    std::map<std::string, std::pair<double, double>> world;
    if (get_->service_is_ready()) {
      auto req = std::make_shared<Get::Request>();
      req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY;
      auto f = get_->async_send_request(req);
      if (f.wait_for(5s) == std::future_status::ready) {
        for (const auto & co : f.get()->scene.world.collision_objects) {
          world[co.id] = {co.pose.position.x, co.pose.position.y};
        }
      }
    }
    std::lock_guard<std::mutex> lk(mtx_);
    const size_t before = parts_.size();
    parts_.erase(std::remove_if(parts_.begin(), parts_.end(), [&](const Part & p) {
        auto it = world.find(p.id);
        return it == world.end() || std::hypot(it->second.first - belt_x_, it->second.second - p.y) > 0.02;
      }), parts_.end());
    for (const auto & p : parts_) {
      if (std::abs(p.y - stop_y_) < 1e-9) released_[p.id] = true;  // unpicked part passes through
    }
    running_ = true;
    publish_present(false, "");
    res.success = true;
    res.message = "belt running (" + std::to_string(before - parts_.size()) + " part(s) taken off)";
  }

  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray arr;
    const double len = end_y_ - start_y_;
    // moving slats on the belt surface
    visualization_msgs::msg::Marker slats;
    slats.header.frame_id = "world";
    slats.header.stamp = now();
    slats.ns = "conveyor_slats";
    slats.id = 0;
    slats.type = visualization_msgs::msg::Marker::CUBE_LIST;
    slats.pose.orientation.w = 1.0;
    slats.scale.x = belt_width_ * 0.95;
    slats.scale.y = 0.004;
    slats.scale.z = 0.001;
    slats.color.r = slats.color.g = slats.color.b = 0.08f;
    slats.color.a = 1.0f;
    const double pitch = 0.025;
    double y0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      y0 = std::fmod(phase_, pitch);
    }
    // integer slat index: y = y0 + k * pitch exactly (no accumulated rounding along the belt)
    for (int k = 0;; ++k) {
      const double y = start_y_ + y0 + k * pitch;
      if (y >= end_y_) break;
      geometry_msgs::msg::Point p;
      p.x = belt_x_;
      p.y = y;
      p.z = belt_top_z_ + 0.0006;
      slats.points.push_back(p);
    }
    arr.markers.push_back(slats);
    // photo-eye beam across the belt
    visualization_msgs::msg::Marker beam;
    beam.header = slats.header;
    beam.ns = "conveyor_photo_eye";
    beam.id = 1;
    beam.type = visualization_msgs::msg::Marker::CYLINDER;
    beam.pose.position.x = belt_x_;
    beam.pose.position.y = stop_y_ + part_size_[1] / 2.0 + 0.002;
    beam.pose.position.z = belt_top_z_ + 0.02;
    beam.pose.orientation.x = std::sqrt(0.5);  // cylinder axis along world x
    beam.pose.orientation.w = 0.0;
    beam.pose.orientation.y = std::sqrt(0.5);
    beam.scale.x = beam.scale.y = 0.002;
    beam.scale.z = belt_width_ + 0.04;
    bool present;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      present = !running_;
    }
    beam.color.r = present ? 1.0f : 0.1f;
    beam.color.g = present ? 0.1f : 1.0f;
    beam.color.b = 0.1f;
    beam.color.a = 0.9f;
    arr.markers.push_back(beam);
    (void)len;
    marker_pub_->publish(arr);
  }

  double belt_x_, start_y_, end_y_, stop_y_, belt_top_z_, belt_width_, speed_, spawn_period_, min_gap_, rate_;
  int max_parts_;
  std::array<double, 3> part_size_;
  std::mutex mtx_;
  bool running_{true};
  bool scene_ready_{false};
  int spawned_{0};
  double since_spawn_{1e9};
  double phase_{0.0};
  std::vector<Part> parts_;
  std::map<std::string, bool> released_;
  std::vector<std::string> adds_, removes_;
  std::string tripped_;
  bool dirty_{false};
  bool pending_{false};
  rclcpp::CallbackGroup::SharedPtr cb_, timer_cb_;
  rclcpp::Client<Apply>::SharedPtr apply_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr present_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr id_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ConveyorSim>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 3);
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
    std::fprintf(stderr, "conveyor_sim: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "conveyor_sim: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
