// fault_inject - injects a fault while one axis moves at a steady speed and measures how the
// cell stops (fault-injection campaigns; the same command on L0, L1, L2 and later the arm).
//
//   ros2 run kr3_tools fault_inject --ros-args -p fault:=disarm -p repeats:=3
//
// Faults
//   disarm    the operator disarms (request SHADOW) mid-motion: the supervisor deactivates the
//             trajectory controller. Measured: stop time and stop distance after the request.
//   watchdog  the driver goes silent (joint_state_broadcaster deactivated) mid-motion: the
//             supervisor must detect it and fault. Measured: detection time (request -> FAULT)
//             and the distance travelled meanwhile (positions before the fault and after the
//             broadcaster is back).
//   none      no fault: the move alone (first motions on the arm, AXISCORR envelope checks).
//             Measured: travel achieved, end error against the target (pass < 0.1 deg), drift.
// Every repeat moves `joint` by `travel` rad on a trapezoidal profile (`speed` rad/s,
// `accel` rad/s^2), injects the fault `fault_after` s into the constant-speed phase, waits for
// rest, recovers (acknowledge, re-arm) and alternates the direction.
//
// Parameters: fault, joint (joint_a1), speed (0.5), accel (2.0), travel (1.0), repeats (3),
// return_to_start (true: after every faulted repeat the axis returns, fault-free, to where the
// session started, so repeats never walk out of the RSI envelope), report_file (JSON),
// db / experiment_id (experiment DB, one run per session via /cell/session).
// Metrics per repeat and mean/max over repeats; units rad, s, deg.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "kr3_interfaces/msg/cell_status.hpp"
#include "kr3_interfaces/srv/request_mode.hpp"
#include "kr3_metrics/experiment_db.hpp"
#include "kr3_metrics/metrics.hpp"
#include "kr3_metrics/session_link.hpp"

using namespace std::chrono_literals;
using FJT = control_msgs::action::FollowJointTrajectory;
using kr3_interfaces::msg::CellStatus;
using kr3_interfaces::srv::RequestMode;
using controller_manager_msgs::srv::SwitchController;

namespace
{
const std::vector<std::string> kArm = {"joint_a1", "joint_a2", "joint_a3",
                                       "joint_a4", "joint_a5", "joint_a6"};
constexpr double kDeg = 180.0 / M_PI;

struct Repeat
{
  double v_at_fault{0}, stop_time_s{0}, stop_distance_rad{0}, drift_rad{0}, detect_s{-1};
  double end_error_rad{0};  // fault none: |final position - target|
  bool stopped{false}, faulted{false};
};
}  // namespace

class FaultInject
{
public:
  explicit FaultInject(rclcpp::Node::SharedPtr node) : n_(std::move(node))
  {
    js_sub_ = n_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (std::find(m->name.begin(), m->name.end(), "joint_a1") == m->name.end()) return;
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) pos_[m->name[i]] = m->position[i];
        if (recording_) {
          for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
            if (m->name[i] == joint_) {
              rec_t_.push_back(rclcpp::Time(m->header.stamp).seconds());
              rec_q_.push_back(m->position[i]);
            }
          }
        }
      });
    rclcpp::QoS latched(5);
    latched.transient_local();
    st_sub_ = n_->create_subscription<CellStatus>("/cell/status", latched, [this](CellStatus::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lk(mtx_);
      mode_ = m->mode;
      hw_mode_ = m->hw_mode;
      scaling_ = m->max_speed_scaling;
      if (m->mode == "FAULT" && !fault_seen_) fault_seen_ = n_->now();
    });
    mode_cli_ = n_->create_client<RequestMode>("/cell/request_mode");
    switch_cli_ = n_->create_client<SwitchController>("/controller_manager/switch_controller");
    fjt_ = rclcpp_action::create_client<FJT>(n_, "/joint_trajectory_controller/follow_joint_trajectory");
  }

  void set_joint(const std::string & j) { joint_ = j; }

  std::string mode()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return mode_;
  }

  std::pair<std::string, double> hw_and_scaling()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return {hw_mode_, scaling_};
  }

  bool wait_for(const std::function<bool()> & pred, double timeout_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
      if (pred()) return true;
      std::this_thread::sleep_for(10ms);
    }
    return pred();
  }

  bool request(const std::string & target, const std::string & reason)
  {
    if (!mode_cli_->wait_for_service(5s)) return false;
    auto req = std::make_shared<RequestMode::Request>();
    req->target = target;
    req->reason = reason;
    auto f = mode_cli_->async_send_request(req);
    if (f.wait_for(5s) != std::future_status::ready) return false;
    return f.get()->accepted;
  }

  bool switch_jsb(bool on)
  {
    if (!switch_cli_->wait_for_service(5s)) return false;
    auto req = std::make_shared<SwitchController::Request>();
    (on ? req->activate_controllers : req->deactivate_controllers) = {"joint_state_broadcaster"};
    req->strictness = SwitchController::Request::STRICT;
    auto f = switch_cli_->async_send_request(req);
    if (f.wait_for(5s) != std::future_status::ready) return false;
    return f.get()->ok;
  }

  std::map<std::string, double> positions()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return pos_;
  }

  // trapezoidal move of joint_ by `travel` (signed); returns the goal handle future
  std::shared_future<rclcpp_action::ClientGoalHandle<FJT>::SharedPtr> start_move(
    double travel, double speed, double accel, double * t_const_start)
  {
    const auto p = positions();
    FJT::Goal g;
    g.trajectory.joint_names = kArm;
    const double dist = std::abs(travel), dir = travel >= 0 ? 1.0 : -1.0;
    const double ta = speed / accel, da = 0.5 * accel * ta * ta;
    const double tc = std::max(0.0, (dist - 2 * da) / speed), total = 2 * ta + tc;
    *t_const_start = ta;
    const double q0 = p.at(joint_);
    // integer step index: sample times are exact multiples of 50 ms, the last one is `total`
    const int steps = static_cast<int>(std::ceil(total / 0.05 - 1e-9));
    for (int k = 1; k <= steps; ++k) {
      const double tt = std::min(k * 0.05, total);
      double s, v;
      if (tt < ta) { s = 0.5 * accel * tt * tt; v = accel * tt; }
      else if (tt < ta + tc) { s = da + speed * (tt - ta); v = speed; }
      else { const double d = total - tt; s = dist - 0.5 * accel * d * d; v = accel * d; }
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      for (const auto & j : kArm) {
        pt.positions.push_back(j == joint_ ? q0 + dir * s : p.at(j));
        pt.velocities.push_back(j == joint_ ? dir * v : 0.0);
      }
      pt.time_from_start = rclcpp::Duration::from_seconds(tt);
      g.trajectory.points.push_back(pt);
    }
    return fjt_->async_send_goal(g);
  }

  // fault-free trapezoidal move of joint_ back to `target` (rad); true when it ends within 0.1 deg
  bool return_to(double target, double speed, double accel)
  {
    const double travel = target - positions().at(joint_);
    if (std::abs(travel) < 1e-4) return true;
    double t_const = 0.0;
    auto gh = start_move(travel, speed, accel, &t_const);
    if (gh.wait_for(5s) != std::future_status::ready || !gh.get()) return false;
    auto res = fjt_->async_get_result(gh.get());
    const double t_profile = 2.0 * speed / accel + std::abs(travel) / speed;
    if (res.wait_for(std::chrono::duration<double>(t_profile + 10.0)) != std::future_status::ready) return false;
    std::this_thread::sleep_for(1000ms);
    return std::abs(positions().at(joint_) - target) * kDeg < 0.1;
  }

  Repeat run_once(const std::string & fault, double travel, double speed, double accel, double fault_after)
  {
    Repeat r;
    double t_const = 0.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      rec_t_.clear();
      rec_q_.clear();
      fault_seen_.reset();
      recording_ = true;
    }
    const double q_start = positions().at(joint_);
    auto gh = start_move(travel, speed, accel, &t_const);
    if (gh.wait_for(5s) != std::future_status::ready || !gh.get()) throw std::runtime_error("goal rejected");
    if (fault == "none") {  // the motion alone: first motions on the arm, envelope checks
      auto res = fjt_->async_get_result(gh.get());
      const double t_profile = 2.0 * speed / accel + std::max(0.0, std::abs(travel) - speed * speed / accel) / speed;
      if (res.wait_for(std::chrono::duration<double>(t_profile + 10.0)) != std::future_status::ready) {
        throw std::runtime_error("motion did not finish");
      }
      std::this_thread::sleep_for(1500ms);  // rest window and drift check
      {
        std::lock_guard<std::mutex> lk(mtx_);
        recording_ = false;
      }
      const double q_end = positions().at(joint_);
      r.v_at_fault = speed;
      r.stopped = true;
      r.end_error_rad = std::abs(q_end - (q_start + travel));
      r.stop_distance_rad = std::abs(q_end - q_start);  // travel achieved
      if (rec_q_.size() > 10) r.drift_rad = std::abs(rec_q_.back() - rec_q_[rec_q_.size() - 10]);
      return r;
    }
    const auto t_start = n_->now();
    while (rclcpp::ok() && (n_->now() - t_start).seconds() < t_const + fault_after) {
      std::this_thread::sleep_for(2ms);
    }
    const double t0 = n_->now().seconds();
    double q_before = 0.0;
    if (fault == "disarm") {
      if (!request("SHADOW", "fault_inject: operator disarms mid-motion")) throw std::runtime_error("disarm refused");
    } else {
      q_before = positions().at(joint_);
      if (!switch_jsb(false)) throw std::runtime_error("could not silence the driver");
      r.faulted = wait_for([this] { return mode() == "FAULT"; }, 5.0);
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (fault_seen_) r.detect_s = fault_seen_->seconds() - t0;
      }
      if (!switch_jsb(true)) throw std::runtime_error("could not restore the driver");
    }
    std::this_thread::sleep_for(2500ms);  // rest window and drift check
    {
      std::lock_guard<std::mutex> lk(mtx_);
      recording_ = false;
    }
    if (fault == "disarm") {
      const auto s = kr3_metrics::analyze_stop(rec_t_, rec_q_, t0);
      r.v_at_fault = s.v_at_request;
      r.stopped = s.stopped;
      r.stop_time_s = s.stop_time_s;
      r.stop_distance_rad = s.stop_distance;
      r.drift_rad = s.drift;
    } else {
      // no samples during the fault (that is the fault); travel = before vs. after
      r.v_at_fault = speed;
      r.stopped = true;
      r.stop_distance_rad = std::abs(positions().at(joint_) - q_before);
      r.stop_time_s = r.detect_s;
    }
    // recover: acknowledge a fault (refused until joint states are fresh again), then re-arm
    if (mode() == "FAULT") {
      wait_for([this] { return request("SHADOW", "fault_inject: fault acknowledged"); }, 10.0);
    }
    if (!request("ARMED", "fault_inject: re-arm after the test, zone clear")) throw std::runtime_error("re-arm refused");
    wait_for([this] { return mode() == "ARMED"; }, 10.0);
    std::this_thread::sleep_for(1500ms);  // controller active again
    return r;
  }

private:
  rclcpp::Node::SharedPtr n_;
  std::string joint_{"joint_a1"};
  std::mutex mtx_;
  std::map<std::string, double> pos_;
  std::string mode_, hw_mode_;
  double scaling_{0.0};
  std::optional<rclcpp::Time> fault_seen_;
  bool recording_{false};
  std::vector<double> rec_t_, rec_q_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<CellStatus>::SharedPtr st_sub_;
  rclcpp::Client<RequestMode>::SharedPtr mode_cli_;
  rclcpp::Client<SwitchController>::SharedPtr switch_cli_;
  rclcpp_action::Client<FJT>::SharedPtr fjt_;
};

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fault_inject");
  const auto fault = node->declare_parameter<std::string>("fault", "disarm");
  const auto joint = node->declare_parameter<std::string>("joint", "joint_a1");
  const double speed = node->declare_parameter<double>("speed", 0.5);
  const double accel = node->declare_parameter<double>("accel", 2.0);
  const double travel = node->declare_parameter<double>("travel", 1.0);
  const double fault_after = node->declare_parameter<double>("fault_after", 0.3);
  const int repeats = node->declare_parameter<int>("repeats", 3);
  // faults only: return to the start position after every repeat (keeps the RSI envelope)
  const bool return_to_start = node->declare_parameter<bool>("return_to_start", true);
  const auto report = node->declare_parameter<std::string>("report_file", "");
  const auto db_param = node->declare_parameter<std::string>("db", "");
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * env_exp = std::getenv("KR3_EXPERIMENT");
  const auto experiment = node->declare_parameter<std::string>(
    "experiment_id", (env_exp && *env_exp) ? env_exp : "fault_inject_" + fault);
  if (fault != "disarm" && fault != "watchdog" && fault != "none") {
    throw std::invalid_argument("fault must be disarm, watchdog or none");
  }
  if (std::find(kArm.begin(), kArm.end(), joint) == kArm.end()) throw std::invalid_argument("unknown joint " + joint);

  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  std::thread spin([&ex] { ex.spin(); });
  auto fi = std::make_unique<FaultInject>(node);
  auto session = std::make_unique<kr3_metrics::SessionLink>(*node);
  fi->set_joint(joint);
  int rc = 1;
  try {
    if (!fi->wait_for([&] { return fi->mode() == "ARMED" && fi->positions().count(joint); }, 120.0)) {
      throw std::runtime_error("cell not ARMED (mode " + fi->mode() + ")");
    }
    // every motion client respects the supervisor speed scaling (rated speeds, KR 3 R540 datasheet)
    const std::map<std::string, double> rated = {{"joint_a1", 9.25}, {"joint_a2", 9.23}, {"joint_a3", 9.39},
                                                 {"joint_a4", 10.47}, {"joint_a5", 10.47}, {"joint_a6", 13.96}};
    const double scaling = fi->hw_and_scaling().second;
    if (speed > scaling * rated.at(joint) * 0.3) {  // 0.3: MoveIt limits are 30 % of rated (joint_limits.yaml)
      throw std::runtime_error("speed " + std::to_string(speed) + " rad/s above the supervisor limit");
    }
    std::this_thread::sleep_for(1500ms);
    // Faults stop the arm part-way; without a return the next repeat started from there and the
    // alternating moves walked out of the RSI envelope on the real arm (2026-11-09). So every
    // faulted repeat starts at the session's start position: return there (fault-free) after it.
    const double q_home = fi->positions().at(joint);
    double excursion = 0.0;
    std::vector<Repeat> rs;
    for (int k = 0; k < repeats && rclcpp::ok(); ++k) {
      const double dir = (k % 2 == 0) ? 1.0 : -1.0;
      rs.push_back(fi->run_once(fault, dir * travel, speed, accel, fault_after));
      excursion = std::max(excursion, std::abs(fi->positions().at(joint) - q_home));
      if (fault != "none" && return_to_start && !fi->return_to(q_home, speed, accel)) {
        throw std::runtime_error("could not return to the start position");
      }
      const auto & r = rs.back();
      RCLCPP_INFO(node->get_logger(), "%s %d/%d: v %.3f rad/s, stopped %d after %.3f s over %.3f deg, drift %.4f deg%s",
                  fault.c_str(), k + 1, repeats, r.v_at_fault, r.stopped, r.stop_time_s,
                  r.stop_distance_rad * kDeg, r.drift_rad * kDeg,
                  fault == "watchdog" ? (r.faulted ? ", FAULT raised" : ", NO FAULT") : "");
      if (fault == "none") {
        RCLCPP_INFO(node->get_logger(), "none %d/%d: travelled %.3f deg, end error %.4f deg", k + 1, repeats,
                    r.stop_distance_rad * kDeg, r.end_error_rad * kDeg);
      }
    }
    std::map<std::string, double> m;
    std::map<std::string, std::string> u;
    double n_ok = 0, st = 0, st_max = 0, sd = 0, sd_max = 0, dr_max = 0;
    for (const auto & r : rs) {
      // none: the axis must end within 0.1 deg of its target. The trajectory controller accepts up
      // to 0.01 rad (0.57 deg) at the goal, so a larger end error means the arm did not follow the
      // command (e.g. a correction clamped by the controller's AXISCORR envelope)
      const bool ok = r.stopped && (fault != "watchdog" || r.faulted) &&
                      (fault != "none" || r.end_error_rad * kDeg < 0.1);
      n_ok += ok ? 1 : 0;
      st += r.stop_time_s; st_max = std::max(st_max, r.stop_time_s);
      sd += r.stop_distance_rad * kDeg; sd_max = std::max(sd_max, r.stop_distance_rad * kDeg);
      dr_max = std::max(dr_max, r.drift_rad * kDeg);
    }
    const double n = rs.empty() ? 1.0 : static_cast<double>(rs.size());
    m["repeats"] = static_cast<double>(rs.size());
    m["stops_ok"] = n_ok;
    m["success_rate"] = n_ok / n;
    m["speed_rad_s"] = speed;
    m[fault == "disarm" ? "stop_time_mean_s" : "detect_time_mean_s"] = st / n;
    m[fault == "disarm" ? "stop_time_max_s" : "detect_time_max_s"] = st_max;
    m["stop_distance_mean_deg"] = sd / n;
    m["stop_distance_max_deg"] = sd_max;
    m["drift_max_deg"] = dr_max;
    m["max_excursion_deg"] = excursion * kDeg;  // furthest from the start position: RSI envelope use
    if (fault == "none") {
      double ee = 0;
      for (const auto & r : rs) ee = std::max(ee, r.end_error_rad * kDeg);
      m["end_error_max_deg"] = ee;
    }
    for (const auto & kv : m) {
      if (kv.first.find("_deg") != std::string::npos) u[kv.first] = "deg";
      if (kv.first.find("_s") == kv.first.size() - 2) u[kv.first] = "s";
    }
    if (!report.empty()) {
      std::ofstream f(report);
      f << "{\"fault\": \"" << fault << "\", \"joint\": \"" << joint << "\", \"repeats\": [";
      for (size_t i = 0; i < rs.size(); ++i) {
        const auto & r = rs[i];
        f << (i ? ", " : "") << "{\"v_at_fault\": " << r.v_at_fault << ", \"stopped\": " << (r.stopped ? "true" : "false")
          << ", \"stop_time_s\": " << r.stop_time_s << ", \"stop_distance_deg\": " << r.stop_distance_rad * kDeg
          << ", \"drift_deg\": " << r.drift_rad * kDeg << ", \"end_error_deg\": " << r.end_error_rad * kDeg
          << ", \"faulted\": " << (r.faulted ? "true" : "false") << "}";
      }
      f << "], \"max_excursion_deg\": " << excursion * kDeg << ", \"return_to_start\": "
        << (return_to_start ? "true" : "false") << "}\n";
    }
    if (const auto db = kr3_metrics::experiment_db_path(db_param); !db.empty()) {
      kr3_metrics::AppRunRecord rec;
      rec.experiment_id = experiment;
      rec.hypothesis = fault == "none"
                         ? "the axis follows a trapezoidal move and ends within 0.1 deg of its target"
                         : "the cell stops within bounded time and distance after a " + fault + " fault mid-motion";
      rec.metrics = m;
      rec.units = u;
      rec.notes = "fault_inject fault=" + fault + " joint=" + joint;
      rec.session_run_id = session->run_id();
      const auto [hw, sc] = fi->hw_and_scaling();
      rec.hw_mode = hw.empty() ? "mock" : hw;
      const auto lvl = kr3_metrics::level_for_hw_mode(rec.hw_mode);
      rec.level = lvl.empty() ? "L0" : lvl;
      rec.max_speed_pct = 100.0 * sc;
      kr3_metrics::record_app_run(db, rec);
    }
    rc = (n_ok == static_cast<double>(rs.size())) ? 0 : 2;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
  }
  ex.cancel();
  spin.join();
  session.reset();
  fi.reset();
  rclcpp::shutdown();
  return rc;
}

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "fault_inject: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "fault_inject: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
