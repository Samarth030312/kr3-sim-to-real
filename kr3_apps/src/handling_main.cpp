// Palletizing / conveyor picking application node.
//   ros2 run kr3_apps palletizing --ros-args -p rows:=2 -p cols:=2 -p layers:=2
//   ros2 run kr3_apps conveyor_pick --ros-args -p parts:=5
#include <exception>
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <map>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "kr3_apps/cell_apps.hpp"
#include "kr3_pick_place/spin_thread.hpp"

#ifndef KR3_HANDLING_APP
#define KR3_HANDLING_APP "palletizing"
#endif

namespace
{
kr3_apps::PalletPattern pattern_from(rclcpp::Node & n)
{
  kr3_apps::PalletPattern p;
  p.rows = n.declare_parameter<int>("rows", p.rows);
  p.cols = n.declare_parameter<int>("cols", p.cols);
  p.layers = n.declare_parameter<int>("layers", p.layers);
  p.pitch_x = n.declare_parameter<double>("pitch_x", p.pitch_x);
  p.pitch_y = n.declare_parameter<double>("pitch_y", p.pitch_y);
  p.origin_x = n.declare_parameter<double>("origin_x", p.origin_x);
  p.origin_y = n.declare_parameter<double>("origin_y", p.origin_y);
  p.pallet_top_z = n.declare_parameter<double>("pallet_top_z", p.pallet_top_z);
  p.layer_height = n.declare_parameter<double>("layer_height", p.layer_height);
  p.interlock = n.declare_parameter<bool>("interlock", p.interlock);
  return p;
}
}  // namespace

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::string app_name = KR3_HANDLING_APP;
  auto node = std::make_shared<rclcpp::Node>(app_name);
  const auto run_dir = node->declare_parameter<std::string>("run_dir", "");
  const bool record_bag = node->declare_parameter<bool>("record_bag", false);
  const int parts = node->declare_parameter<int>("parts", 5);
  auto pattern = pattern_from(*node);
  // configuration errors are reported before the cell is waited for, not after a minute
  if (app_name != "palletizing" && parts > pattern.rows * pattern.cols * pattern.layers) {
    RCLCPP_FATAL(node->get_logger(),
                 "configuration: parts=%d does not fit the output pallet %dx%dx%d (%d slots); "
                 "set rows/cols/layers or fewer parts", parts, pattern.rows, pattern.cols,
                 pattern.layers, pattern.rows * pattern.cols * pattern.layers);
    rclcpp::shutdown();
    return 2;
  }
  kr3_pick_place::SpinThread spin(node);
  // ROS objects live here and are destroyed only after the executor is stopped (see SpinThread)
  std::unique_ptr<kr3_pick_place::PickPlace> app;
  std::unique_ptr<kr3_apps::TaskRecorder> rec;
  std::unique_ptr<kr3_apps::SceneClient> scene;
  std::unique_ptr<kr3_apps::ConveyorClient> conveyor;
  int rc = 1;
  try {
    app = std::make_unique<kr3_pick_place::PickPlace>(node);
    kr3_apps::RecorderOptions ro;
    ro.app = app_name;
    ro.run_dir = run_dir;
    ro.tcp_link = "gripper_tcp";
    ro.record_bag = record_bag;
    rec = std::make_unique<kr3_apps::TaskRecorder>(node, ro);
    auto log = [&node](const std::string & s) {RCLCPP_INFO(node->get_logger(), "%s", s.c_str());};
    // how long to wait for the supervisor to allow motion (L3: the operator starts RSI, then arms)
    app->motion().wait_ready(node->declare_parameter<double>("ready_timeout_s", 60.0));
    kr3_apps::HandlingReport rep;
    if (app_name == "palletizing") {
      kr3_apps::PalletizingConfig cfg;
      cfg.pattern = pattern;
      scene = std::make_unique<kr3_apps::SceneClient>(node);
      rep = kr3_apps::run_palletizing(*app, *scene, *rec, cfg, log);
    } else {
      kr3_apps::ConveyorPickConfig cfg;
      cfg.parts = parts;
      cfg.out_pattern = pattern;
      conveyor = std::make_unique<kr3_apps::ConveyorClient>(node);
      rep = kr3_apps::run_conveyor_pick(*app, *conveyor, *rec, cfg, log);
    }
    rec->write_summary({{"report", rep.json()}});
    rec->close();
    {
      std::map<std::string, double> m;
      double cycle_sum = 0.0, cycle_max = 0.0, xy_max = 0.0, z_max = 0.0;
      int ok = 0;
      for (const auto & r : rep.results) {
        if (!r.success) continue;
        ++ok;
        cycle_sum += r.cycle_time_s;
        cycle_max = std::max(cycle_max, r.cycle_time_s);
        if (std::isfinite(r.xy_error_mm)) xy_max = std::max(xy_max, r.xy_error_mm);
        if (std::isfinite(r.z_error_mm)) z_max = std::max(z_max, std::abs(r.z_error_mm));
      }
      m["items"] = static_cast<double>(rep.results.size());
      m["successes"] = ok;
      m["success_rate"] = rep.success_rate();
      m["rest_timeouts"] = static_cast<double>(rep.rest_timeouts);
      if (ok > 0) {
        m["cycle_mean_s"] = cycle_sum / ok;
        m["cycle_max_s"] = cycle_max;
        m["place_xy_error_max_mm"] = xy_max;
        m["place_z_error_max_mm"] = z_max;
      }
      rec->register_run(app_name == "palletizing" ? "every block lands in its pallet slot (xy + layer height)"
                                                  : "every part arriving on the belt is picked and placed",
                        app->motion().speed(), m,
                        {{"cycle_mean_s", "s"}, {"cycle_max_s", "s"},
                         {"place_xy_error_max_mm", "mm"}, {"place_z_error_max_mm", "mm"}});
    }
    RCLCPP_INFO(node->get_logger(), "%s: %.1f %% success, data: %s", app_name.c_str(),
                100.0 * rep.success_rate(), rec->run_dir().c_str());
    rc = rep.success_rate() >= 1.0 ? 0 : 2;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
  }
  spin.stop();  // 1. executor joined
  conveyor.reset();  // 2. then the entities
  scene.reset();
  rec.reset();
  app.reset();
  rclcpp::shutdown();
  return rc;
}

// An exception must not escape main: std::terminate would skip the destructors (bags and DB
// entries are closed there). Catching unwinds the stack, logs the reason and exits non-zero.
int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "handling_main: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "handling_main: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
