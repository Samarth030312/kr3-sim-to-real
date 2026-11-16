#include "kr3_pick_place/pick_place.hpp"

#include <utility>
#include <chrono>
#include <thread>
#include <cmath>
#include <iomanip>
#include <random>
#include <set>
#include <sstream>

#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using namespace std::chrono_literals;

namespace kr3_pick_place
{

const std::map<std::string, double> kHome = {{"joint_a1", 0.0}, {"joint_a2", -1.5708},
                                             {"joint_a3", 1.5708}, {"joint_a4", 0.0},
                                             {"joint_a5", 1.5708}, {"joint_a6", 0.0}};

// ---------------------------------------------------------------------------- Report
double Report::success_rate() const
{
  if (trials.empty()) return 0.0;
  int ok = 0;
  for (const auto & t : trials) ok += t.success ? 1 : 0;
  return static_cast<double>(ok) / static_cast<double>(trials.size());
}

std::string Report::summary() const
{
  int ok = 0;
  double sum_t = 0.0;
  for (const auto & t : trials) {
    if (t.success) {
      ++ok;
      sum_t += t.cycle_time_s;
    }
  }
  std::ostringstream s;
  s << ok << "/" << trials.size() << " successful (" << std::fixed << std::setprecision(1)
    << 100.0 * success_rate() << "%), mean cycle ";
  if (ok) s << sum_t / ok << " s"; else s << "nan s";
  s << "; P5 gate (>=95 % over 200 at L1): " << (p5_gate() ? "PASS" : "not met");
  return s.str();
}

std::string Report::to_json() const
{
  std::ostringstream s;
  s << std::setprecision(6) << "{\n  \"success_rate\": " << success_rate() << ",\n  \"trials\": [";
  for (size_t i = 0; i < trials.size(); ++i) {
    const auto & t = trials[i];
    s << (i ? "," : "") << "\n    {\"trial\": " << t.trial << ", \"object_id\": \"" << t.object_id
      << "\", \"pick_xyz\": [" << t.pick_xyz.x() << ", " << t.pick_xyz.y() << ", " << t.pick_xyz.z()
      << "], \"place_xy\": [" << t.place_xy.x() << ", " << t.place_xy.y() << "], \"success\": "
      << (t.success ? "true" : "false") << ", \"failed_step\": \"" << t.failed_step
      << "\", \"cycle_time_s\": " << t.cycle_time_s << "}";
  }
  s << "\n  ]\n}\n";
  return s.str();
}

// ---------------------------------------------------------------------------- PickPlace
PickPlace::PickPlace(rclcpp::Node::SharedPtr node, const PickPlaceConfig & cfg)
: node_(node), cfg_(cfg), motion_(node)
{
  get_scene_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  apply_scene_ = node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
  rest_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/gz/scene_bridge/status", 50, [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto rest = m->data.find(" at rest");
      const auto moving = m->data.find(" moving");
      std::lock_guard<std::mutex> lk(rest_mtx_);
      if (rest != std::string::npos && rest > 0) at_rest_[m->data.substr(0, rest)] = true;
      else if (moving != std::string::npos && moving > 0) at_rest_[m->data.substr(0, moving)] = false;
    });
}

bool PickPlace::wait_measured_rest(const std::string & id, double timeout_s)
{
  if (!physical()) return true;  // kinematic levels: the scene pose is the part pose
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
    {
      std::lock_guard<std::mutex> lk(rest_mtx_);
      auto it = at_rest_.find(id);
      if (it != at_rest_.end() && it->second) return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

void PickPlace::wait_sim(double seconds)
{
  if (seconds > 0.0) node_->get_clock()->sleep_for(rclcpp::Duration::from_seconds(seconds));
}

std::string PickPlace::rest_report(const std::string & id)
{
  std::lock_guard<std::mutex> lk(rest_mtx_);
  const auto it = at_rest_.find(id);
  if (it == at_rest_.end()) return "never reported";
  return it->second ? "at rest" : "moving";
}

template <typename SrvT>
typename SrvT::Response::SharedPtr PickPlace::call(typename rclcpp::Client<SrvT>::SharedPtr cli,
                                                   typename SrvT::Request::SharedPtr req, double timeout_s)
{
  if (!cli->wait_for_service(std::chrono::duration<double>(timeout_s))) {
    throw MotionError(std::string(cli->get_service_name()) + " unavailable");
  }
  auto f = cli->async_send_request(req);
  if (f.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) {
    throw MotionError(std::string(cli->get_service_name()) + " timed out");
  }
  return f.get();
}

bool PickPlace::physical()
{
  const auto s = motion_.status();
  return s && s->hw_mode == "gz";
}

double PickPlace::settle_time()
{
  return cfg_.settle_s >= 0.0 ? cfg_.settle_s : (physical() ? 1.5 : 0.0);
}

std::map<std::string, moveit_msgs::msg::CollisionObject> PickPlace::world_objects()
{
  auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
                               moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY;
  auto res = call<moveit_msgs::srv::GetPlanningScene>(get_scene_, req);
  std::map<std::string, moveit_msgs::msg::CollisionObject> out;
  for (const auto & co : res->scene.world.collision_objects) out[co.id] = co;
  return out;
}

std::optional<Vec3> PickPlace::object_xyz(const std::string & id)
{
  auto objs = world_objects();
  auto it = objs.find(id);
  if (it == objs.end()) return std::nullopt;
  const auto & p = it->second.pose.position;
  return Vec3(p.x, p.y, p.z);
}

double PickPlace::object_height(const std::string & id)
{
  // copy: world_objects() returns a temporary - a reference into it would dangle
  const auto objs = world_objects();
  const shape_msgs::msg::SolidPrimitive prim = objs.at(id).primitives.at(0);
  using SP = shape_msgs::msg::SolidPrimitive;
  if (prim.type == SP::BOX) return prim.dimensions[2];
  if (prim.type == SP::CYLINDER) return prim.dimensions[0];
  return 2.0 * prim.dimensions[0];
}

bool PickPlace::move_object(const std::string & id, const Vec3 & xyz)
{
  moveit_msgs::msg::CollisionObject co;
  co.id = id;
  co.operation = moveit_msgs::msg::CollisionObject::MOVE;
  co.header.frame_id = motion_.frame();
  co.pose.position.x = xyz.x();
  co.pose.position.y = xyz.y();
  co.pose.position.z = xyz.z();
  co.pose.orientation.w = 1.0;
  auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  req->scene.is_diff = true;
  req->scene.robot_state.is_diff = true;
  req->scene.world.collision_objects = {co};
  return call<moveit_msgs::srv::ApplyPlanningScene>(apply_scene_, req)->success;
}

bool PickPlace::home() { return motion_.ptp_joints(kHome).ok; }

void PickPlace::abort(const std::string & id, const Vec3 & restore_xyz)
{
  try {
    motion_.open();                 // detach whatever is held
    move_object(id, restore_xyz);   // ghost object back to its start pose
    if (!home()) {
      motion_.free(Vec3(0.30, 0.0, 0.25));  // collision-aware escape to a safe pose
      home();
    }
  } catch (const MotionError & e) {
    RCLCPP_ERROR(node_->get_logger(), "abort/recovery failed: %s", e.what());
  }
}

TrialResult PickPlace::run(const std::string & object_id, const Eigen::Vector2d & place_xy,
                           double surface_z, int trial)
{
  // node clock: simulated time at L1 (use_sim_time), so the cycle is the robot's cycle in the
  // simulated world and not stretched while Gazebo runs slower than real time (#21)
  const rclcpp::Time t0 = node_->now();
  TrialResult res;
  res.trial = trial;
  res.object_id = object_id;
  res.place_xy = place_xy;
  const auto obj = object_xyz(object_id);
  if (!obj) {
    res.failed_step = "approach";
    res.detail = "object '" + object_id + "' not in scene";
    return res;
  }
  res.pick_xyz = *obj;
  const double h = object_height(object_id);
  const Vec3 up(0.0, 0.0, cfg_.approach_height);
  const Vec3 grasp = *obj + Vec3(0.0, 0.0, cfg_.grasp_z_offset);
  const Vec3 pre = grasp + up;
  const double place_centre_z = surface_z + h / 2.0 + cfg_.place_clearance;
  const Vec3 place(place_xy.x(), place_xy.y(), place_centre_z + cfg_.grasp_z_offset);
  const Vec3 pre_place = place + up;
  RCLCPP_INFO(node_->get_logger(),
              "trial %d %s: h=%.3f pick=(%.3f %.3f %.3f) grasp_z=%.3f place=(%.3f %.3f %.3f)", trial,
              object_id.c_str(), h, obj->x(), obj->y(), obj->z(), grasp.z(), place.x(), place.y(), place.z());

  using Step = std::pair<const char *, std::function<bool()>>;
  const std::vector<Step> steps = {
    // every cycle starts at HOME: a deterministic IK branch for the following pose goals
    {"approach", [&] { return motion_.open().reached_goal && home() && motion_.ptp(pre).ok; }},
    {"grasp", [&] { return motion_.lin(grasp).ok; }},
    {"close", [&] { return motion_.close().stalled; }},  // stalled = object between the fingers
    {"lift", [&] { return motion_.lin(pre).ok; }},
    // PTP is not collision-aware along the path; fall back to OMPL when Pilz refuses
    {"transfer", [&] { return motion_.ptp(pre_place).ok || motion_.free(pre_place).ok; }},
    {"place", [&] { return motion_.lin(place).ok; }},
    {"open", [&] { return motion_.open().reached_goal; }},
    {"retreat", [&] { return motion_.lin(pre_place).ok; }},
  };
  for (const auto & [name, action] : steps) {
    bool ok = false;
    try {
      ok = action();
    } catch (const MotionError & e) {
      res.detail = e.what();
    }
    if (!ok) {
      res.failed_step = name;
      RCLCPP_WARN(node_->get_logger(), "trial %d: failed at %s %s", trial, name, res.detail.c_str());
      if (restore_virtual_objects) abort(object_id, *obj);
      return res;
    }
  }
  res.cycle_time_s = (node_->now() - t0).seconds();
  if (const double settle = settle_time(); settle > 0.0) {
    wait_sim(settle);  // physical wait: simulated time (a wall-clock sleep gave 1.1 s at RTF 0.75)
  }
  // L1: verify against the pose Gazebo measured, not the pose MoveIt assumed at release (they
  // differ when the part moved in the hand, e.g. the contact grasp of ADR-0008)
  if (physical() && !wait_measured_rest(object_id)) {
    RCLCPP_WARN(node_->get_logger(), "%s: no measured rest pose, verifying the last scene pose",
                object_id.c_str());
  }
  const auto final_xyz = object_xyz(object_id);
  if (!final_xyz) {
    res.failed_step = "verify";
    res.detail = "object still attached / missing";
    return res;
  }
  res.final_xyz = final_xyz;
  const double err = (final_xyz->head<2>() - place_xy).norm();
  res.success = err <= cfg_.place_tolerance;
  if (!res.success) {
    res.failed_step = "verify";
    std::ostringstream d;
    d << std::fixed << std::setprecision(1) << "placed " << err * 1000.0 << " mm off target";
    res.detail = d.str();
  }
  return res;
}

// ---------------------------------------------------------------------------- trials
Report run_trials(PickPlace & app, int n, unsigned seed, const std::string & object_id,
                  TrialRegion pick, TrialRegion place, double rest_z,
                  const std::function<void(const std::string &)> & log)
{
  static const std::set<std::string> kFixtures = {"table", "back_wall", "tray"};
  constexpr double kMinClearance = 0.07;
  std::mt19937 rng(seed);
  auto uni = [&rng](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  Report report;
  if (!app.home()) throw MotionError("could not reach HOME");
  for (int i = 0; i < n; ++i) {
    const Vec3 p(uni(pick.x_min, pick.x_max), uni(pick.y_min, pick.y_max), rest_z);
    std::vector<Eigen::Vector2d> others;
    for (const auto & [id, co] : app.world_objects()) {
      if (!kFixtures.count(id) && id != object_id) {
        others.emplace_back(co.pose.position.x, co.pose.position.y);
      }
    }
    Eigen::Vector2d target;
    for (int k = 0; k < 100; ++k) {  // never ask for a place target on top of another object
      target = {uni(place.x_min, place.x_max), uni(place.y_min, place.y_max)};
      bool clear = true;
      for (const auto & o : others) clear = clear && (target - o).norm() >= kMinClearance;
      if (clear) break;
    }
    if (!app.move_object(object_id, p)) throw MotionError("could not move object in the planning scene");
    auto r = app.run(object_id, target, 0.0, i);
    if (log) {
      std::ostringstream s;
      s << "trial " << i + 1 << "/" << n << ": " << (r.success ? "OK " : "FAIL") << " "
        << r.failed_step << " " << r.detail << " (" << std::fixed << std::setprecision(1)
        << r.cycle_time_s << " s)";
      log(s.str());
    }
    report.trials.push_back(std::move(r));
  }
  app.home();
  return report;
}

}  // namespace kr3_pick_place
