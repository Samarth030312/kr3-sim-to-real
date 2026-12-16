// Welding / dispensing application node (same process-path engine, different tool settings).
//   ros2 run kr3_apps welding --ros-args -p job_file:=<yaml> [-p run_dir:=runs/x] [-p record_bag:=true]
//   ros2 run kr3_apps dispensing --ros-args -p job_file:=<yaml>
#include <exception>
#include <cstdio>
#include <algorithm>
#include <map>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "kr3_apps/process_path.hpp"
#include "kr3_pick_place/pick_place.hpp"
#include "kr3_pick_place/spin_thread.hpp"

#ifndef KR3_PROCESS_NAME
#define KR3_PROCESS_NAME "weld"
#endif

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::string process = KR3_PROCESS_NAME;
  auto node = std::make_shared<rclcpp::Node>(process == "weld" ? "welding" : "dispensing");
  // how long to wait for the supervisor to allow motion (L3: the operator starts RSI, then arms)
  const double ready_timeout = node->declare_parameter<double>("ready_timeout_s", 60.0);
  const auto job_file = node->declare_parameter<std::string>("job_file", "");
  const auto run_dir = node->declare_parameter<std::string>("run_dir", "");
  const bool record_bag = node->declare_parameter<bool>("record_bag", false);
  const auto tcp_link = node->declare_parameter<std::string>("tcp_link", "torch_tcp");
  kr3_pick_place::SpinThread spin(node);
  // ROS objects live here and are destroyed only after the executor is stopped (see SpinThread)
  std::unique_ptr<kr3_pick_place::Motion> motion;
  std::unique_ptr<kr3_apps::TaskRecorder> rec;
  std::unique_ptr<kr3_apps::ProcessPath> engine;
  int rc = 1;
  try {
    kr3_apps::ProcessParams defaults;
    defaults.name = process;
    if (process == "dispense") {
      defaults.io_topic = "/io/dispense_on";
      defaults.marker_topic = "/dispense/bead";
      defaults.travel_speed = 0.02;
      defaults.standoff = 0.004;
      defaults.travel_angle_deg = 0.0;
      defaults.bead_width = 0.003;
      defaults.bead_rgba = {0.95f, 0.88f, 0.55f, 0.85f};
    }
    auto job = kr3_apps::load_job(job_file, defaults);
    motion = std::make_unique<kr3_pick_place::Motion>(node, "manipulator", "world", "tool0", tcp_link);
    kr3_apps::RecorderOptions ro;
    ro.app = process == "weld" ? "welding" : "dispensing";
    ro.run_dir = run_dir;
    ro.tcp_link = tcp_link;
    ro.record_bag = record_bag;
    ro.extra_bag_topics = {job.params.io_topic + "|std_msgs/msg/Bool"};
    rec = std::make_unique<kr3_apps::TaskRecorder>(node, ro);
    motion->wait_ready(ready_timeout);
    motion->ptp_joints(kr3_pick_place::kHome);
    engine = std::make_unique<kr3_apps::ProcessPath>(node, *motion, *rec, job.params);
    std::vector<kr3_apps::PathResult> results;
    bool all_ok = true;
    for (const auto & [id, segs] : job.paths) {
      auto r = engine->run(id, segs);
      RCLCPP_INFO(node->get_logger(), "%s %s: %s  deviation max %.3f mm rms %.3f mm  %.1f mm/s  %.1f s %s",
                  process.c_str(), id.c_str(), r.ok ? "OK" : "FAIL", r.deviation.max_mm, r.deviation.rms_mm,
                  r.mean_speed_mps * 1000.0, r.process_time_s, r.failed_step.c_str());
      all_ok = all_ok && r.ok;
      results.push_back(r);
    }
    motion->ptp_joints(kr3_pick_place::kHome);
    rec->write_summary({{"paths", engine->json(results)}, {"success", all_ok ? "true" : "false"}});
    rec->close();
    {
      std::map<std::string, double> m{{"paths", static_cast<double>(results.size())},
                                      {"success", all_ok ? 1.0 : 0.0}};
      std::map<std::string, std::string> u;
      int ok = 0;
      double dev_max = 0.0;
      for (const auto & r : results) {
        ok += r.ok ? 1 : 0;
        dev_max = std::max(dev_max, r.deviation.max_mm);
        m["deviation_max_mm/" + r.id] = r.deviation.max_mm;
        m["deviation_rms_mm/" + r.id] = r.deviation.rms_mm;
        m["speed_mm_s/" + r.id] = r.mean_speed_mps * 1000.0;
        u["deviation_max_mm/" + r.id] = u["deviation_rms_mm/" + r.id] = "mm";
        u["speed_mm_s/" + r.id] = "mm/s";
      }
      m["paths_ok"] = ok;
      m["deviation_max_mm"] = dev_max;
      u["deviation_max_mm"] = "mm";
      rec->register_run(process == "weld" ? "the torch follows every seam within tolerance"
                                          : "the nozzle follows every bead path within tolerance",
                        motion->speed(), m, u);
    }
    RCLCPP_INFO(node->get_logger(), "data: %s", rec->run_dir().c_str());
    rc = all_ok ? 0 : 2;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
  }
  spin.stop();  // 1. executor joined
  engine.reset();  // 2. then the entities
  rec.reset();
  motion.reset();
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
    std::fprintf(stderr, "process_main: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "process_main: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
