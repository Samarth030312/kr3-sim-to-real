// TaskRecorder: every application run leaves data behind (principle P6: an unlogged
// experiment didn't happen).
//
//   <run_dir>/<app>_samples.csv  50 Hz: time, step, commanded TCP pose, actual TCP pose (TF),
//                                error [mm], joint values, supervisor mode
//   <run_dir>/<app>_summary.json per-step statistics + application results
//   <run_dir>/bag/               optional rosbag2 (mcap, else sqlite3) of /joint_states, /cell/status,
//                                /tf, /tf_static and the process I/O topics
//
// error_mm: distance from the actual TCP to the reference path of the current step if one is
// set (process moves), otherwise to the commanded target.
#pragma once

#include <array>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>

#include "kr3_pick_place/lifetime_guard.hpp"
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "kr3_apps/path_geometry.hpp"
#include "kr3_interfaces/msg/cell_status.hpp"

namespace rosbag2_cpp
{
class Writer;
}

namespace kr3_apps
{

struct RecorderOptions
{
  std::string app{"app"};
  std::string run_dir;             // empty -> runs/<YYYY-MM-DD_HHMMSS>_<app>
  std::string frame{"world"};
  std::string tcp_link{"gripper_tcp"};
  double rate_hz{50.0};
  bool record_bag{false};
  std::vector<std::string> extra_bag_topics;  // "topic|type"
};

struct StepStats
{
  std::string step;
  PathStats stats;
  double duration_s{0.0};
  size_t samples{0};
};

class TaskRecorder
{
public:
  TaskRecorder(rclcpp::Node::SharedPtr node, RecorderOptions opts);
  ~TaskRecorder();

  // Label subsequent samples. `reference` (optional) is the nominal path for error_mm.
  void set_step(const std::string & step, const Vec3 & cmd_xyz, const Eigen::Quaterniond & cmd_q,
                std::optional<std::vector<Vec3>> reference = std::nullopt);
  void idle();  // label "idle", no reference

  // Actual TCP positions sampled during `step` (e.g. the achieved weld path).
  std::vector<Vec3> samples_of(const std::string & step) const;
  std::vector<double> deviations_of(const std::string & step) const;
  std::optional<Vec3> tcp_xyz() const;

  // Write <app>_summary.json: per-step stats plus caller-provided JSON fields (already encoded).
  void write_summary(const std::map<std::string, std::string> & extra_json = {});
  void close();

  // Register this finished run in the experiment DB (P6). Uses the node parameters
  // db (else $KR3_EXPERIMENT_DB; nothing is written if both are empty), experiment_id
  // (default: app name), level (L0) and hw_mode (mock). Notes link the run_dir; the bag is
  // attached if one was recorded. Returns the run_id, or "" if no DB is configured/it failed.
  std::string register_run(const std::string & hypothesis, double speed_scaling,
                           const std::map<std::string, double> & metrics,
                           const std::map<std::string, std::string> & units = {});

  const std::string & run_dir() const { return run_dir_; }
  std::string csv_path() const;
  std::string summary_path() const;
  std::string bag_path() const;

private:
  void sample();
  void open_bag();

  rclcpp::Node::SharedPtr node_;
  RecorderOptions opts_;
  std::string run_dir_;
  std::ofstream csv_;
  rclcpp::CallbackGroup::SharedPtr cb_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<kr3_interfaces::msg::CellStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr session_sub_;  // /cell/session
  std::unique_ptr<rosbag2_cpp::Writer> bag_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> bag_subs_;

  kr3_pick_place::LifetimeGuard guard_;
  mutable std::mutex mtx_;
  rclcpp::Time t0_;
  std::string step_{"idle"};
  Vec3 cmd_xyz_{Vec3::Zero()};
  Eigen::Quaterniond cmd_q_{Eigen::Quaterniond::Identity()};
  std::optional<std::vector<Vec3>> reference_;
  std::array<double, 6> joints_{};
  std::string mode_{"?"};
  std::string hw_mode_;  // from the supervisor: what the run really ran on
  std::string session_run_id_;  // cell_recorder run of this session (/cell/session)
  std::optional<Vec3> last_tcp_;
  std::map<std::string, std::vector<Vec3>> step_samples_;
  std::map<std::string, std::vector<double>> step_dev_;
  std::map<std::string, std::pair<double, double>> step_time_;  // first, last [s]
  std::vector<std::string> step_order_;
  bool closed_{false};
};

// Tiny JSON helpers (no dependency): escaping and number formatting.
std::string json_str(const std::string & s);
std::string json_num(double v);
std::string json_stats(const PathStats & s);

}  // namespace kr3_apps
