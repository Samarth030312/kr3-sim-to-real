// Material-handling applications on top of kr3_pick_place: palletizing and conveyor picking.
#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "kr3_apps/task_recorder.hpp"
#include "kr3_pick_place/pick_place.hpp"

namespace kr3_apps
{

// ---------------------------------------------------------------- scene helpers
class SceneClient
{
public:
  explicit SceneClient(rclcpp::Node::SharedPtr node);
  // ADD (or replace) a box collision object centred at xyz.
  bool add_box(const std::string & id, const Vec3 & size, const Vec3 & xyz);
  bool remove(const std::string & id);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_;
};

// ---------------------------------------------------------------- palletizing
struct PalletPattern
{
  int rows{2}, cols{2}, layers{2};
  double pitch_x{0.05}, pitch_y{0.06};   // centre-to-centre [m]
  double origin_x{0.22}, origin_y{0.21}; // first block centre
  double pallet_top_z{0.01};
  double layer_height{0.05};             // block height (the release clearance is added by PickPlace)
  // Brick bond (odd layers shifted half a pitch) is physically unstable with 30 mm blocks at
  // 50 mm pitch: a shifted block rests on ~5 mm of each block below with its centre of mass
  // over the 20 mm gap (L1, 2026-11-07: blocks slid 14 mm / fell). A stable bond needs a pitch
  // close to the block size, which the open fingers (~33 mm from the centre) do not allow.
  bool interlock{false};                 // odd layers shifted half a pitch (brick bond)
};

struct PlaceTarget
{
  int index, layer, row, col;
  double x, y;
  double surface_z;  // support surface under this block
};

std::vector<PlaceTarget> make_pattern(const PalletPattern & p);

struct HandlingResult
{
  int index{0};
  std::string object_id;
  bool success{false};
  std::string failed_step;
  std::string detail;
  double cycle_time_s{0.0};
  double xy_error_mm{NAN};
  double z_error_mm{NAN};
};

struct HandlingReport
{
  std::string app;
  std::vector<HandlingResult> results;
  int rest_timeouts{0};  // L1 picks made without a measured rest pose (scene bridge did not report)
  double success_rate() const;
  std::string json() const;
};

struct PalletizingConfig
{
  PalletPattern pattern;
  Vec3 infeed{0.32, -0.08, 0.031};   // where the next block appears (infeed station)
  Vec3 block_size{0.03, 0.03, 0.05};
  double z_tolerance{0.003};
};

HandlingReport run_palletizing(kr3_pick_place::PickPlace & app, SceneClient & scene,
                               TaskRecorder & rec, const PalletizingConfig & cfg,
                               const std::function<void(const std::string &)> & log = nullptr);

// ---------------------------------------------------------------- conveyor picking
struct ConveyorPickConfig
{
  int parts{5};
  PalletPattern out_pattern;          // where the parts go (one layer used row-major)
  double part_timeout_s{60.0};        // max wait for the next part at the photo-eye
  double settle_s{0.3};               // after the photo-eye trips, before reading the pose
};

class ConveyorClient
{
public:
  explicit ConveyorClient(rclcpp::Node::SharedPtr node);
  ~ConveyorClient();
  ConveyorClient(const ConveyorClient &) = delete;
  ConveyorClient & operator=(const ConveyorClient &) = delete;
  // Wait until the photo-eye reports a part (returns its id) or timeout.
  std::optional<std::string> wait_part(double timeout_s);
  bool start();
  bool stop();

private:
  bool call(rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli);
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr present_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr id_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_, stop_;
  std::mutex mtx_;
  bool present_{false};
  std::string part_id_;
  kr3_pick_place::LifetimeGuard guard_;
};

HandlingReport run_conveyor_pick(kr3_pick_place::PickPlace & app, ConveyorClient & conveyor,
                                 TaskRecorder & rec, const ConveyorPickConfig & cfg,
                                 const std::function<void(const std::string &)> & log = nullptr);

}  // namespace kr3_apps
