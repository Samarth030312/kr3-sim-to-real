// cell_recorder - records every cell session (principle P6: an unlogged experiment didn't happen).
//
// Writes one rosbag2 recording per session (mcap if the plugin is installed, else sqlite3) of
// all topics matching the `topics` prefixes, and registers the session in the experiment
// database with git SHA, URDF hash and controller-config hash. On shutdown it stores summary
// metrics (message counts, joint_states rate and cycle statistics) for the run.
//
// Parameters
//   run_dir            directory for the session bag              (default: runs)
//   db                 experiment DB (default: $KR3_EXPERIMENT_DB, else <run_dir>/experiments.db)
//   experiment_id      experiment the run belongs to                (default: E000_sessions)
//   level              L0..L4                                       (default: L0)
//   hw_mode            mock | gz | rsisim | real                    (default: mock)
//   max_speed_scaling  recorded with the run                        (default: 0.1)
//   controllers_file   ros2_controllers.yaml path (hashed)
//   robot_description  URDF (hashed)
//   topics             topic prefixes to record
//   exclude            regular expressions of topics never recorded (default: action
//                      internals, whose feedback types rosbag2_storage_mcap cannot describe and
//                      which make the bag unreadable in Foxglove; and the JTC's deprecated
//                      ~/state, a duplicate of ~/controller_state)
//
// Announces the run on the latched topic /cell/session (see kr3_metrics/session_link.hpp): an
// application in the same session adds its result to this run instead of opening another.
//
// joint_states timing is measured twice: from the header stamps (the driver's own cycle, what
// the watchdog sees) and from arrival at the recorder (includes host scheduling; a gap here
// with a clean stamp period is recorder or host load, not the robot). Only messages of the arm
// (joint_a1 present) count: the gripper publishes its finger joints on /joint_states too, and
// interleaving the two publishers would report a false ~300 Hz period with spurious gaps.
#include <exception>
#include <cstdio>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>

#include "kr3_metrics/experiment_db.hpp"
#include "kr3_metrics/metrics.hpp"
#include "kr3_metrics/session_link.hpp"

namespace fs = std::filesystem;

// Subscriptions whose every message counts (timing and tracking statistics): reliable with a
// 0.8 s queue at 250 Hz. Best effort with a depth-5 queue (SensorDataQoS) lost messages while
// the host was busy (C02 E310 L1 s301), and a lost message looks exactly like a driver gap.
static rclcpp::QoS analysis_qos() { return rclcpp::QoS(200).reliable(); }

class CellRecorder : public rclcpp::Node
{
public:
  CellRecorder() : Node("cell_recorder")
  {
    run_dir_ = declare_parameter<std::string>("run_dir", "runs");
    const auto experiment = declare_parameter<std::string>("experiment_id", "E000_sessions");
    const auto level = declare_parameter<std::string>("level", "L0");
    hw_mode_ = declare_parameter<std::string>("hw_mode", "mock");
    const double speed = declare_parameter<double>("max_speed_scaling", 0.1);
    const auto controllers = declare_parameter<std::string>("controllers_file", "");
    const auto urdf = declare_parameter<std::string>("robot_description", "");
    prefixes_ = declare_parameter<std::vector<std::string>>(
      "topics", {"/joint_states", "/cell/", "/tf", "/joint_trajectory_controller/", "/gripper/",
                 "/twin/", "/io/", "/weld/", "/dispense/", "/conveyor/", "/rsi/", "/diagnostics",
                 "/robot_description"});
    for (const auto & e : declare_parameter<std::vector<std::string>>(
           "exclude", {".*/_action/.*", "/joint_trajectory_controller/state"})) {
      exclude_.emplace_back(e);
    }

    fs::create_directories(run_dir_);
    auto db_path = kr3_metrics::experiment_db_path(declare_parameter<std::string>("db", ""));
    if (db_path.empty()) db_path = run_dir_ + "/experiments.db";
    db_ = std::make_unique<kr3_metrics::ExperimentDB>(db_path);
    // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
    const char * hyp = std::getenv("KR3_HYPOTHESIS");  // set by scripts/experiment.sh --hypothesis
    db_->add_experiment(experiment, (hyp && *hyp) ? hyp : "session log", level);
    kr3_metrics::RunOptions opt;
    opt.hw_mode = hw_mode_;
    opt.urdf_xml = urdf;
    opt.controllers_yaml = controllers;
    opt.notes = "cell_recorder";
    const std::string mode = hw_mode_ == "real" ? "hil" : "sim";
    run_id_ = db_->start_run(experiment, mode, 100.0 * speed, opt);

    storage_ = kr3_metrics::default_bag_storage();
    bag_path_ = run_dir_ + "/" + run_id_;
    rosbag2_storage::StorageOptions so;
    so.uri = bag_path_;
    so.storage_id = storage_;
    writer_ = std::make_unique<rosbag2_cpp::Writer>();
    writer_->open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
    RCLCPP_INFO(get_logger(), "recording run %s -> %s (%s)", run_id_.c_str(), bag_path_.c_str(),
                storage_.c_str());
    session_pub_ = create_publisher<std_msgs::msg::String>(kr3_metrics::kSessionTopic,
                                                           kr3_metrics::session_qos());
    std_msgs::msg::String sm;
    sm.data = run_id_;
    session_pub_->publish(sm);

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", analysis_qos(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (std::find(m->name.begin(), m->name.end(), "joint_a1") == m->name.end()) return;
        const auto arrival = this->now();
        std::lock_guard<std::mutex> lk(mtx_);
        if (!writer_) return;
        js_stamps_.push_back(arrival.nanoseconds());
        js_header_stamps_.push_back(rclcpp::Time(m->header.stamp).nanoseconds());
      });

    // level-to-level correlation metric: trajectory tracking error (reference - feedback)
    jtc_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      "/joint_trajectory_controller/controller_state", analysis_qos(),
      [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (writer_) tracking_.add(m->joint_names, m->error.positions, m->reference.velocities);
      });

    discover();
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { discover(); });
  }

  ~CellRecorder() override { finish(); }

  void finish()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!writer_) return;
    subs_.clear();
    writer_.reset();  // closes the bag
    std::map<std::string, double> m;
    for (const auto & [t, n] : counts_) m["msgs" + t] = static_cast<double>(n);
    if (js_stamps_.size() > 2) {
      const auto s = kr3_metrics::cycle_stats(js_stamps_);
      m["joint_states_period_mean_ms"] = s.mean_ms;
      m["joint_states_period_p99_ms"] = s.p99_ms;
      m["joint_states_period_max_ms"] = s.max_ms;
      m["joint_states_late_periods"] = static_cast<double>(s.late);
    }
    if (js_header_stamps_.size() > 2) {  // driver cycle from header stamps
      const auto s = kr3_metrics::cycle_stats(js_header_stamps_);
      m["joint_states_stamp_period_mean_ms"] = s.mean_ms;
      m["joint_states_stamp_period_p99_ms"] = s.p99_ms;
      m["joint_states_stamp_period_max_ms"] = s.max_ms;
      m["joint_states_stamp_late_periods"] = static_cast<double>(s.late);
    }
    std::map<std::string, std::string> units;
    for (const auto & kv : m) {  // every timing metric carries its unit into the experiment DB
      const auto & k = kv.first;
      if (k.size() > 3 && k.compare(k.size() - 3, 3, "_ms") == 0) units[k] = "ms";
    }
    for (const auto & [k, v] : tracking_.metrics()) {
      m[k] = v;
      if (k.find("_deg/") != std::string::npos) units[k] = "deg";
    }
    try {
      db_->add_bag(run_id_, bag_path_, storage_);
      db_->add_metrics(run_id_, m, units);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "experiment db: %s", e.what());
    }
    RCLCPP_INFO(get_logger(), "run %s closed: %zu topics recorded", run_id_.c_str(), counts_.size());
  }

private:
  bool wanted(const std::string & topic) const
  {
    for (const auto & re : exclude_) {
      if (std::regex_match(topic, re)) return false;
    }
    for (const auto & p : prefixes_) {
      if (topic.rfind(p, 0) == 0) return true;
    }
    return false;
  }

  void discover()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!writer_) return;
    for (const auto & entry : get_topic_names_and_types()) {
      // named copies, not structured bindings: C++17 does not allow capturing those in a lambda
      const std::string topic = entry.first;
      const auto & types = entry.second;
      if (types.empty() || subs_.count(topic) || !wanted(topic)) continue;
      const std::string type = types.front();
      rosbag2_storage::TopicMetadata meta;
      meta.name = topic;
      meta.type = type;
      meta.serialization_format = "cdr";
      writer_->create_topic(meta);
      // tf_static and latched status topics are transient-local; match them
      rclcpp::QoS qos(100);
      if (topic == "/tf_static" || topic == "/cell/status" || topic == "/robot_description") {
        qos = rclcpp::QoS(100).transient_local();
      }
      subs_[topic] = create_generic_subscription(
        topic, type, qos, [this, topic](std::shared_ptr<rclcpp::SerializedMessage> msg) {
          std::lock_guard<std::mutex> lk2(mtx_);
          if (!writer_) return;
          const auto now = this->now();
          writer_->write(msg, topic, types_[topic], now);
          ++counts_[topic];
        });
      types_[topic] = type;
      RCLCPP_INFO(get_logger(), "recording %s [%s]", topic.c_str(), type.c_str());
    }
  }

  std::string run_dir_, hw_mode_, run_id_, storage_, bag_path_;
  std::vector<std::string> prefixes_;
  std::vector<std::regex> exclude_;
  std::vector<int64_t> js_header_stamps_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr session_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  std::unique_ptr<kr3_metrics::ExperimentDB> db_;
  std::unique_ptr<rosbag2_cpp::Writer> writer_;
  std::map<std::string, rclcpp::GenericSubscription::SharedPtr> subs_;
  std::map<std::string, std::string> types_;
  std::map<std::string, uint64_t> counts_;
  std::vector<int64_t> js_stamps_;
  kr3_metrics::TrackingStats tracking_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr jtc_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mtx_;
};

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CellRecorder>();
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  ex.spin();
  node->finish();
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
    std::fprintf(stderr, "cell_recorder: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "cell_recorder: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
