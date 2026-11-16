#include "kr3_apps/cell_apps.hpp"

#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using namespace std::chrono_literals;

namespace kr3_apps
{

using kr3_pick_place::MotionError;

// ---------------------------------------------------------------- SceneClient
SceneClient::SceneClient(rclcpp::Node::SharedPtr node)
: node_(std::move(node))
{
  apply_ = node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
}

namespace
{
bool apply_object(rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr cli,
           const moveit_msgs::msg::CollisionObject & co)
{
  if (!cli->wait_for_service(10s)) return false;
  auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  req->scene.is_diff = true;
  req->scene.robot_state.is_diff = true;
  req->scene.world.collision_objects = {co};
  auto f = cli->async_send_request(req);
  if (f.wait_for(10s) != std::future_status::ready) return false;
  return f.get()->success;
}
}  // namespace

bool SceneClient::add_box(const std::string & id, const Vec3 & size, const Vec3 & xyz)
{
  moveit_msgs::msg::CollisionObject co;
  co.id = id;
  co.header.frame_id = "world";
  co.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::BOX;
  prim.dimensions = {size.x(), size.y(), size.z()};
  co.primitives = {prim};
  geometry_msgs::msg::Pose ident;
  ident.orientation.w = 1.0;
  co.primitive_poses = {ident};
  co.pose.position.x = xyz.x();
  co.pose.position.y = xyz.y();
  co.pose.position.z = xyz.z();
  co.pose.orientation.w = 1.0;
  return apply_object(apply_, co);
}

bool SceneClient::remove(const std::string & id)
{
  moveit_msgs::msg::CollisionObject co;
  co.id = id;
  co.header.frame_id = "world";
  co.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  return apply_object(apply_, co);
}

// ---------------------------------------------------------------- pattern
std::vector<PlaceTarget> make_pattern(const PalletPattern & p)
{
  std::vector<PlaceTarget> out;
  int idx = 0;
  for (int l = 0; l < p.layers; ++l) {
    const double shift = (p.interlock && (l % 2 == 1)) ? 0.5 * p.pitch_x : 0.0;
    for (int r = 0; r < p.rows; ++r) {
      for (int c = 0; c < p.cols; ++c) {
        out.push_back({idx++, l, r, c, p.origin_x + c * p.pitch_x + shift, p.origin_y + r * p.pitch_y,
                       p.pallet_top_z + l * p.layer_height});
      }
    }
  }
  return out;
}

double HandlingReport::success_rate() const
{
  if (results.empty()) return 0.0;
  int ok = 0;
  for (const auto & r : results) ok += r.success ? 1 : 0;
  return double(ok) / double(results.size());
}

std::string HandlingReport::json() const
{
  std::ostringstream o;
  o << "{\"app\": " << json_str(app) << ", \"success_rate\": " << json_num(success_rate())
    << ", \"rest_timeouts\": " << rest_timeouts
    << ", \"cycles\": [";
  for (size_t i = 0; i < results.size(); ++i) {
    const auto & r = results[i];
    o << (i ? "," : "") << "\n    {\"index\": " << r.index << ", \"object\": " << json_str(r.object_id)
      << ", \"success\": " << (r.success ? "true" : "false") << ", \"failed_step\": "
      << json_str(r.failed_step) << ", \"cycle_time_s\": " << json_num(r.cycle_time_s)
      << ", \"xy_error_mm\": " << json_num(r.xy_error_mm) << ", \"z_error_mm\": "
      << json_num(r.z_error_mm) << "}";
  }
  o << "\n  ]}";
  return o.str();
}

namespace
{
HandlingResult handle_one(kr3_pick_place::PickPlace & app, TaskRecorder & rec, int index,
                          const std::string & id, double x, double y, double surface_z,
                          double object_h, double z_tol)
{
  HandlingResult hr;
  hr.index = index;
  hr.object_id = id;
  // Kinematic levels keep the part at its release pose (clearance above the support); with
  // physics (L1) it falls the clearance and rests on the support.
  const double clearance = app.physical() ? 0.0 : 0.003;  // PickPlaceConfig::place_clearance
  const double expected_z = surface_z + object_h / 2.0 + clearance;
  rec.set_step("cycle_" + std::to_string(index), Vec3(x, y, expected_z), kr3_pick_place::kToolDown);
  const auto r = app.run(id, Eigen::Vector2d(x, y), surface_z, index);
  rec.idle();
  hr.cycle_time_s = r.cycle_time_s;
  hr.failed_step = r.failed_step;
  hr.detail = r.detail;
  if (r.final_xyz) {
    hr.xy_error_mm = (r.final_xyz->head<2>() - Eigen::Vector2d(x, y)).norm() * 1000.0;
    hr.z_error_mm = std::abs(r.final_xyz->z() - expected_z) * 1000.0;
  }
  hr.success = r.success && std::isfinite(hr.z_error_mm) && hr.z_error_mm <= z_tol * 1000.0;
  if (r.success && !hr.success) {
    hr.failed_step = "verify";
    hr.detail = "z off by " + std::to_string(hr.z_error_mm) + " mm";
  }
  return hr;
}

// Support surface under target t: the measured top of the part placed directly below it
// (kinematic levels keep parts at their release clearance, with physics they settle), else
// the nominal pattern height. Without this a column stack at L0 released the upper part
// exactly onto the lower one and MoveIt rejected the place motion as a collision.
double support_surface(kr3_pick_place::PickPlace & app, const std::vector<PlaceTarget> & targets,
                       const PlaceTarget & t, const std::vector<std::string> & placed)
{
  for (size_t j = 0; j < targets.size() && j < placed.size(); ++j) {
    const auto & b = targets[j];
    if (b.layer != t.layer - 1 || placed[j].empty()) continue;
    if (std::abs(b.x - t.x) > 1e-6 || std::abs(b.y - t.y) > 1e-6) continue;
    if (const auto p = app.object_xyz(placed[j])) return p->z() + app.object_height(placed[j]) / 2.0;
  }
  return t.surface_z;
}

void say(const std::function<void(const std::string &)> & log, const HandlingResult & r, int n)
{
  if (!log) return;
  std::ostringstream s;
  s << "cycle " << r.index + 1 << "/" << n << ": " << (r.success ? "OK " : "FAIL") << " " << r.object_id
    << " " << r.failed_step << " " << r.detail << " xy=" << r.xy_error_mm << "mm z=" << r.z_error_mm
    << "mm (" << r.cycle_time_s << " s)";
  log(s.str());
}
}  // namespace

// ---------------------------------------------------------------- palletizing
HandlingReport run_palletizing(kr3_pick_place::PickPlace & app, SceneClient & scene,
                               TaskRecorder & rec, const PalletizingConfig & cfg,
                               const std::function<void(const std::string &)> & log)
{
  HandlingReport rep;
  rep.app = "palletizing";
  const auto targets = make_pattern(cfg.pattern);
  if (!app.home()) throw MotionError("could not reach HOME");
  std::vector<std::string> placed(targets.size());
  for (const auto & t : targets) {
    const std::string id = "pal_" + std::to_string(t.index);
    // infeed: a new block arrives at the infeed station
    if (!scene.add_box(id, cfg.block_size, cfg.infeed)) throw MotionError("infeed: could not add " + id);
    std::this_thread::sleep_for(100ms);
    const double surface = support_surface(app, targets, t, placed);
    auto r = handle_one(app, rec, t.index, id, t.x, t.y, surface, cfg.block_size.z(), cfg.z_tolerance);
    say(log, r, static_cast<int>(targets.size()));
    rep.results.push_back(r);
    if (r.success) {
      placed[static_cast<size_t>(t.index)] = id;
    } else {
      scene.remove(id);  // a failed block is taken out by the operator
    }
  }
  app.home();
  return rep;
}

// ---------------------------------------------------------------- conveyor
ConveyorClient::ConveyorClient(rclcpp::Node::SharedPtr node)
: node_(std::move(node))
{
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();
  present_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/conveyor/part_present", qos, [this, g = guard_.handle()](std_msgs::msg::Bool::SharedPtr m) {
      g.run([&] {
        std::lock_guard<std::mutex> lk(mtx_);
        present_ = m->data;
      });
    });
  id_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/conveyor/part_id", qos, [this, g = guard_.handle()](std_msgs::msg::String::SharedPtr m) {
      g.run([&] {
        std::lock_guard<std::mutex> lk(mtx_);
        part_id_ = m->data;
      });
    });
  start_ = node_->create_client<std_srvs::srv::Trigger>("/conveyor/start");
  stop_ = node_->create_client<std_srvs::srv::Trigger>("/conveyor/stop");
}

ConveyorClient::~ConveyorClient() { guard_.shutdown(); }

std::optional<std::string> ConveyorClient::wait_part(double timeout_s)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < end) {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (present_ && !part_id_.empty()) return part_id_;
    }
    std::this_thread::sleep_for(50ms);
  }
  return std::nullopt;
}

bool ConveyorClient::call(rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli)
{
  if (!cli->wait_for_service(10s)) return false;
  auto f = cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  if (f.wait_for(10s) != std::future_status::ready) return false;
  return f.get()->success;
}

bool ConveyorClient::start()
{
  {
    std::lock_guard<std::mutex> lk(mtx_);
    present_ = false;
    part_id_.clear();
  }
  return call(start_);
}

bool ConveyorClient::stop() { return call(stop_); }

HandlingReport run_conveyor_pick(kr3_pick_place::PickPlace & app, ConveyorClient & conveyor,
                                 TaskRecorder & rec, const ConveyorPickConfig & cfg,
                                 const std::function<void(const std::string &)> & log)
{
  HandlingReport rep;
  rep.app = "conveyor_pick";
  auto targets = make_pattern(cfg.out_pattern);
  if (static_cast<int>(targets.size()) < cfg.parts) throw MotionError("output pattern too small");
  if (!app.home()) throw MotionError("could not reach HOME");
  std::vector<std::string> placed(targets.size());
  for (int i = 0; i < cfg.parts; ++i) {
    auto id = conveyor.wait_part(cfg.part_timeout_s);
    if (!id) {
      HandlingResult hr;
      hr.index = i;
      hr.failed_step = "wait_part";
      hr.detail = "no part at the photo-eye";
      rep.results.push_back(hr);
      say(log, hr, cfg.parts);
      break;
    }
    // the belt has stopped at the photo-eye. Kinematic levels: the part is where the belt model
    // put it. L1: the part slides on after the stop (C02/E321 r3: 2 mm); pick it where it came to
    // rest, i.e. after the scene bridge has measured it and written the pose back.
    app.wait_sim(cfg.settle_s);  // physical wait: simulated time at L1
    if (!app.wait_measured_rest(*id)) {
      ++rep.rest_timeouts;
      if (log) {
        log(*id + ": no measured rest pose within 5 s (last report: " + app.rest_report(*id) +
            "), picking at the last scene pose");
      }
    }
    const auto & t = targets[i];
    const double h = app.object_height(*id);
    auto r = handle_one(app, rec, i, *id, t.x, t.y, support_surface(app, targets, t, placed), h, 0.003);
    say(log, r, cfg.parts);
    rep.results.push_back(r);
    if (r.success && static_cast<size_t>(i) < placed.size()) placed[static_cast<size_t>(i)] = *id;
    if (!conveyor.start()) throw MotionError("conveyor did not restart");
  }
  app.home();
  return rep;
}

}  // namespace kr3_apps
