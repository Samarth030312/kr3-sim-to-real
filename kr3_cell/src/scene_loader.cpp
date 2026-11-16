// Loads the cell scene into MoveIt (/apply_planning_scene) and offers ~/reset (std_srvs/Trigger),
// which removes attached and world objects and re-adds the scene from the file.
#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include "kr3_cell/scene.hpp"
#include "moveit_msgs/msg/attached_collision_object.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

class SceneLoader : public rclcpp::Node
{
public:
  using Apply = moveit_msgs::srv::ApplyPlanningScene;
  using Get = moveit_msgs::srv::GetPlanningScene;
  using Trigger = std_srvs::srv::Trigger;

  SceneLoader()
  : Node("scene_loader")
  {
    scene_ = kr3_cell::load_scene(declare_parameter<std::string>("scene_file", ""));
    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    apply_ = create_client<Apply>("/apply_planning_scene", rmw_qos_profile_services_default, cb_);
    get_ = create_client<Get>("/get_planning_scene", rmw_qos_profile_services_default, cb_);
    reset_srv_ = create_service<Trigger>(
      "~/reset",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        on_reset(*res);
      },
      rmw_qos_profile_services_default, cb_);
    timer_ = create_wall_timer(500ms, [this] {try_load();}, cb_);
  }

private:
  template<typename SrvT>
  typename SrvT::Response::SharedPtr call(typename rclcpp::Client<SrvT>::SharedPtr cli,
    typename SrvT::Request::SharedPtr req)
  {
    auto fut = cli->async_send_request(req);
    if (fut.wait_for(10s) != std::future_status::ready) {return nullptr;}
    return fut.get();
  }

  moveit_msgs::msg::PlanningScene diff(bool remove_existing)
  {
    moveit_msgs::msg::PlanningScene ps;
    ps.is_diff = true;
    ps.robot_state.is_diff = true;
    if (remove_existing) {
      // detach anything the gripper is holding and clear previous world objects
      auto req = std::make_shared<Get::Request>();
      req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
        moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS;
      if (auto res = call<Get>(get_, req)) {
        for (const auto & aco : res->scene.robot_state.attached_collision_objects) {
          moveit_msgs::msg::AttachedCollisionObject rm;
          rm.link_name = aco.link_name;
          rm.object.id = aco.object.id;
          rm.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
          ps.robot_state.attached_collision_objects.push_back(rm);
          moveit_msgs::msg::CollisionObject w;
          w.id = aco.object.id;
          w.operation = moveit_msgs::msg::CollisionObject::REMOVE;
          ps.world.collision_objects.push_back(w);
        }
        for (const auto & co : res->scene.world.collision_objects) {
          moveit_msgs::msg::CollisionObject w;
          w.id = co.id;
          w.operation = moveit_msgs::msg::CollisionObject::REMOVE;
          ps.world.collision_objects.push_back(w);
        }
      }
    }
    for (auto & co : kr3_cell::scene_objects(scene_)) {ps.world.collision_objects.push_back(co);}
    return ps;
  }

  void try_load()
  {
    if (loaded_ || !apply_->service_is_ready()) {return;}
    loaded_ = true;
    auto req = std::make_shared<Apply::Request>();
    req->scene = diff(false);
    auto res = call<Apply>(apply_, req);
    RCLCPP_INFO(get_logger(), "cell scene loaded (%zu objects): %s",
      scene_.fixtures.size() + scene_.objects.size(), res && res->success ? "true" : "false");
    timer_->cancel();
  }

  void on_reset(Trigger::Response & res)
  {
    if (!(apply_->service_is_ready() && get_->service_is_ready())) {
      res.success = false;
      res.message = "move_group not ready";
      return;
    }
    auto req = std::make_shared<Apply::Request>();
    req->scene = diff(true);
    auto r = call<Apply>(apply_, req);
    res.success = r && r->success;
    res.message = "scene reset";
  }

  kr3_cell::Scene scene_;
  std::atomic<bool> loaded_{false};
  rclcpp::CallbackGroup::SharedPtr cb_;
  rclcpp::Client<Apply>::SharedPtr apply_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Service<Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<SceneLoader> node;
  try {
    node = std::make_shared<SceneLoader>();
  } catch (const kr3_cell::SceneError & e) {
    RCLCPP_FATAL(rclcpp::get_logger("scene_loader"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
