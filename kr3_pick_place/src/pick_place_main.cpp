// ros2 run kr3_pick_place pick_place --ros-args -p trials:=200 -p seed:=1 -p report_file:=runs/p5.json
// The result is also registered in the experiment DB (parameter `db`, else $KR3_EXPERIMENT_DB)
// as one run of experiment `experiment_id`, so every invocation is traceable (principle P6).
#include <exception>
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <numeric>
#include <sstream>

#include <rclcpp/rclcpp.hpp>

#include "kr3_metrics/experiment_db.hpp"
#include "kr3_metrics/session_link.hpp"
#include "kr3_pick_place/pick_place.hpp"
#include "kr3_pick_place/spin_thread.hpp"

namespace
{
kr3_metrics::AppRunRecord to_record(const kr3_pick_place::Report & report, double speed_scaling)
{
  kr3_metrics::AppRunRecord r;
  r.experiment_id = "pick_place";
  r.hypothesis = "randomized pick-and-place succeeds >= 95 % (P5 gate: 200 trials at L1)";
  r.max_speed_pct = 100.0 * speed_scaling;
  std::vector<double> cycles;
  int ok = 0;
  for (const auto & t : report.trials) {
    if (t.success) {
      ++ok;
      cycles.push_back(t.cycle_time_s);
    }
  }
  const double n = static_cast<double>(report.trials.size());
  r.metrics["trials"] = n;
  r.metrics["successes"] = ok;
  r.metrics["success_rate"] = report.success_rate();
  r.metrics["p5_gate"] = report.p5_gate() ? 1.0 : 0.0;
  if (!cycles.empty()) {
    r.metrics["cycle_mean_s"] = std::accumulate(cycles.begin(), cycles.end(), 0.0) / cycles.size();
    r.metrics["cycle_max_s"] = *std::max_element(cycles.begin(), cycles.end());
    r.metrics["cycle_min_s"] = *std::min_element(cycles.begin(), cycles.end());
    r.units = {{"cycle_mean_s", "s"}, {"cycle_max_s", "s"}, {"cycle_min_s", "s"}};
  }
  return r;
}
}  // namespace

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pick_place");
  // how long to wait for the supervisor to allow motion (L3: the operator starts RSI, then arms)
  const double ready_timeout = node->declare_parameter<double>("ready_timeout_s", 60.0);
  const int trials = node->declare_parameter<int>("trials", 5);
  const int seed = node->declare_parameter<int>("seed", 1);
  const auto object_id = node->declare_parameter<std::string>("object_id", "block_2");
  const auto out = node->declare_parameter<std::string>("report_file", "");
  const auto db_param = node->declare_parameter<std::string>("db", "");
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * env_exp = std::getenv("KR3_EXPERIMENT");  // set by scripts/experiment.sh
  const auto experiment = node->declare_parameter<std::string>(
    "experiment_id", (env_exp && *env_exp) ? env_exp : "pick_place");
  // "" = take hw_mode from the supervisor and the level from it
  const auto level_param = node->declare_parameter<std::string>("level", "");
  const auto hw_param = node->declare_parameter<std::string>("hw_mode", "");
  kr3_pick_place::PickPlaceConfig pcfg;
  pcfg.settle_s = node->declare_parameter<double>("settle_s", -1.0);  // auto from the hardware layer
  // session run of cell_recorder (same session -> same run_id); destroyed after the executor
  auto session = std::make_unique<kr3_metrics::SessionLink>(*node);
  kr3_pick_place::SpinThread spin(node);
  // destroyed only after the executor is stopped (see SpinThread)
  std::unique_ptr<kr3_pick_place::PickPlace> app;
  int rc = 1;
  try {
    app = std::make_unique<kr3_pick_place::PickPlace>(node, pcfg);
    app->motion().wait_ready(ready_timeout);
    auto report = kr3_pick_place::run_trials(
      *app, trials, static_cast<unsigned>(seed), object_id, {0.28, 0.36, -0.05, 0.05},
      {0.20, 0.34, 0.25, 0.30}, 0.031,
      [&node](const std::string & s) { RCLCPP_INFO(node->get_logger(), "%s", s.c_str()); });
    RCLCPP_INFO(node->get_logger(), "%s", report.summary().c_str());
    if (!out.empty()) std::ofstream(out) << report.to_json();
    if (const auto db = kr3_metrics::experiment_db_path(db_param); !db.empty()) {
      auto rec = to_record(report, app->motion().speed());
      rec.experiment_id = experiment;
      const auto st = app->motion().status();
      rec.hw_mode = !hw_param.empty() ? hw_param : (st && !st->hw_mode.empty() ? st->hw_mode : "mock");
      const auto lvl = kr3_metrics::level_for_hw_mode(rec.hw_mode);
      rec.level = !level_param.empty() ? level_param : (lvl.empty() ? "L0" : lvl);
      std::ostringstream notes;
      notes << "pick_place trials=" << trials << " seed=" << seed << " object=" << object_id;
      if (!out.empty()) notes << " report=" << out;
      rec.notes = notes.str();
      rec.session_run_id = session->run_id();
      try {
        const auto run_id = kr3_metrics::record_app_run(db, rec);
        RCLCPP_INFO(node->get_logger(), "experiment db: run %s (%s) -> %s", run_id.c_str(),
                    experiment.c_str(), db.c_str());
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "experiment db %s: %s", db.c_str(), e.what());
      }
    }
    rc = report.success_rate() >= 0.95 ? 0 : 2;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
  }
  spin.stop();  // 1. executor joined
  app.reset();  // 2. then the entities
  session.reset();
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
    std::fprintf(stderr, "pick_place_main: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "pick_place_main: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
