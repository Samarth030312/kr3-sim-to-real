#include "kr3_apps/task_recorder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>

#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include "kr3_metrics/experiment_db.hpp"
#include "kr3_metrics/session_link.hpp"

namespace fs = std::filesystem;

namespace kr3_apps
{

namespace
{
const std::array<std::string, 6> kJoints = {"joint_a1", "joint_a2", "joint_a3",
                                            "joint_a4", "joint_a5", "joint_a6"};

std::string default_run_dir(const std::string & app)
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream s;
  s << "runs/" << std::put_time(&tm, "%Y-%m-%d_%H%M%S") << "_" << app;
  return s.str();
}
}  // namespace

std::string json_str(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out += c;
        }
    }
  }
  return out + "\"";
}

std::string json_num(double v)
{
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

std::string json_stats(const PathStats & s)
{
  std::ostringstream o;
  o << "{\"n\": " << s.n << ", \"max_mm\": " << json_num(s.max_mm) << ", \"rms_mm\": "
    << json_num(s.rms_mm) << ", \"mean_mm\": " << json_num(s.mean_mm) << ", \"p95_mm\": "
    << json_num(s.p95_mm) << "}";
  return o.str();
}

TaskRecorder::TaskRecorder(rclcpp::Node::SharedPtr node, RecorderOptions opts)
: node_(std::move(node)), opts_(std::move(opts))
{
  run_dir_ = opts_.run_dir.empty() ? default_run_dir(opts_.app) : opts_.run_dir;
  fs::create_directories(run_dir_);
  csv_.open(csv_path());
  csv_ << "t_s,app,step,cmd_x,cmd_y,cmd_z,cmd_qx,cmd_qy,cmd_qz,cmd_qw,"
          "act_x,act_y,act_z,act_qx,act_qy,act_qz,act_qw,err_mm,"
          "joint_a1,joint_a2,joint_a3,joint_a4,joint_a5,joint_a6,mode\n";
  t0_ = node_->now();
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_, node_, true);  // own thread, joined on destruction
  cb_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions so;
  so.callback_group = cb_;
  js_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 100, [this, g = guard_.handle()](sensor_msgs::msg::JointState::SharedPtr m) {
      g.run([&] {
      std::lock_guard<std::mutex> lk(mtx_);
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
        for (size_t j = 0; j < kJoints.size(); ++j) {
          if (m->name[i] == kJoints[j]) joints_[j] = m->position[i];
        }
      }
      });
    }, so);
  rclcpp::QoS qos(5);
  qos.transient_local();
  status_sub_ = node_->create_subscription<kr3_interfaces::msg::CellStatus>(
    "/cell/status", qos, [this, g = guard_.handle()](kr3_interfaces::msg::CellStatus::SharedPtr m) {
      g.run([&] {
        std::lock_guard<std::mutex> lk(mtx_);
        mode_ = m->mode;
        hw_mode_ = m->hw_mode;
      });
    }, so);
  session_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kr3_metrics::kSessionTopic, kr3_metrics::session_qos(),
    [this, g = guard_.handle()](std_msgs::msg::String::SharedPtr m) {
      g.run([&] {
        std::lock_guard<std::mutex> lk(mtx_);
        session_run_id_ = m->data;
      });
    }, so);
  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, opts_.rate_hz));
  timer_ = node_->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                                    [this, g = guard_.handle()] {g.run([this] {sample();});}, cb_);
  if (opts_.record_bag) open_bag();
}

TaskRecorder::~TaskRecorder()
{
  guard_.shutdown();  // waits for an in-flight callback; later ones become no-ops
  close();
}

std::string TaskRecorder::register_run(const std::string & hypothesis, double speed_scaling,
                                       const std::map<std::string, double> & metrics,
                                       const std::map<std::string, std::string> & units)
{
  auto param = [this](const std::string & name, const std::string & def) {
    return node_->has_parameter(name) ? node_->get_parameter(name).as_string()
                                      : node_->declare_parameter<std::string>(name, def);
  };
  const auto db = kr3_metrics::experiment_db_path(param("db", ""));
  if (db.empty()) return "";
  kr3_metrics::AppRunRecord r;
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * env_exp = std::getenv("KR3_EXPERIMENT");  // set by scripts/experiment.sh
  r.experiment_id = param("experiment_id", (env_exp && *env_exp) ? env_exp : opts_.app);
  r.hypothesis = hypothesis;
  // hw_mode/level default to what the supervisor reports (a parameter default of "mock" filed
  // Gazebo runs as mock); parameters still override.
  std::string hw;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    hw = hw_mode_.empty() ? "mock" : hw_mode_;
    r.session_run_id = session_run_id_;
  }
  r.hw_mode = param("hw_mode", hw);
  r.level = param("level", kr3_metrics::level_for_hw_mode(r.hw_mode).empty() ? "L0" : kr3_metrics::level_for_hw_mode(r.hw_mode));
  r.max_speed_pct = 100.0 * speed_scaling;
  r.notes = opts_.app + " run_dir=" + run_dir_;
  r.metrics = metrics;
  r.units = units;
  if (fs::exists(bag_path() + "/metadata.yaml")) r.bag_path = bag_path();
  try {
    auto run_id = kr3_metrics::record_app_run(db, r);  // not const: returned by move
    RCLCPP_INFO(node_->get_logger(), "experiment db: run %s (%s) -> %s", run_id.c_str(),
                r.experiment_id.c_str(), db.c_str());
    return run_id;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "experiment db %s: %s", db.c_str(), e.what());
    return "";
  }
}

std::string TaskRecorder::csv_path() const { return run_dir_ + "/" + opts_.app + "_samples.csv"; }
std::string TaskRecorder::summary_path() const { return run_dir_ + "/" + opts_.app + "_summary.json"; }
std::string TaskRecorder::bag_path() const { return run_dir_ + "/bag"; }

void TaskRecorder::open_bag()
{
  bag_ = std::make_unique<rosbag2_cpp::Writer>();
  rosbag2_storage::StorageOptions so;
  so.uri = bag_path();
  so.storage_id = kr3_metrics::default_bag_storage();  // mcap when the plugin is installed
  bag_->open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  std::vector<std::pair<std::string, std::string>> topics = {
    {"/joint_states", "sensor_msgs/msg/JointState"},
    {"/cell/status", "kr3_interfaces/msg/CellStatus"},
    {"/tf", "tf2_msgs/msg/TFMessage"},
    {"/tf_static", "tf2_msgs/msg/TFMessage"},
  };
  for (const auto & t : opts_.extra_bag_topics) {
    const auto bar = t.find('|');
    if (bar != std::string::npos) topics.emplace_back(t.substr(0, bar), t.substr(bar + 1));
  }
  rclcpp::SubscriptionOptions sopt;
  sopt.callback_group = cb_;
  for (const auto & [name, type] : topics) {
    rosbag2_storage::TopicMetadata md;
    md.name = name;
    md.type = type;
    md.serialization_format = "cdr";
    bag_->create_topic(md);
    rclcpp::QoS qos(100);
    if (name == "/tf_static" || name == "/cell/status") qos.transient_local();
    bag_subs_.push_back(node_->create_generic_subscription(
      name, type, qos,
      // init-captures: name/type are structured bindings, which a lambda cannot capture directly
      [this, g = guard_.handle(), topic = name, msg_type = type](
        std::shared_ptr<rclcpp::SerializedMessage> msg) {
        g.run([&] {
          std::lock_guard<std::mutex> lk(mtx_);
          if (bag_) bag_->write(msg, topic, msg_type, node_->now());
        });
      }, sopt));
  }
}

void TaskRecorder::set_step(const std::string & step, const Vec3 & cmd_xyz,
                            const Eigen::Quaterniond & cmd_q,
                            std::optional<std::vector<Vec3>> reference)
{
  std::lock_guard<std::mutex> lk(mtx_);
  step_ = step;
  cmd_xyz_ = cmd_xyz;
  cmd_q_ = cmd_q;
  reference_ = std::move(reference);
  if (std::find(step_order_.begin(), step_order_.end(), step) == step_order_.end()) {
    step_order_.push_back(step);
  }
}

void TaskRecorder::idle()
{
  std::lock_guard<std::mutex> lk(mtx_);
  step_ = "idle";
  reference_.reset();
}

void TaskRecorder::sample()
{
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_->lookupTransform(opts_.frame, opts_.tcp_link, tf2::TimePointZero);
  } catch (const std::exception &) {
    return;
  }
  const Vec3 act(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
  const auto & r = t.transform.rotation;
  std::lock_guard<std::mutex> lk(mtx_);
  if (closed_) return;
  last_tcp_ = act;
  const double ts = (node_->now() - t0_).seconds();
  // Path deviation exists only against a reference path (process steps). Free motions (pick,
  // place, transfers) have none: the distance to the motion target is not an error, and logging
  // it as one gave pick cycles a "max error" of 450 mm.
  const std::optional<double> err =
    reference_ ? std::optional<double>(distance_to_polyline(act, *reference_)) : std::nullopt;
  if (step_ != "idle") {
    step_samples_[step_].push_back(act);
    if (err) step_dev_[step_].push_back(*err);
    auto & tt = step_time_[step_];
    if (tt.first == 0.0 && tt.second == 0.0) tt.first = ts;
    tt.second = ts;
  }
  csv_ << std::fixed << std::setprecision(4) << ts << "," << opts_.app << "," << step_ << ","
       << std::setprecision(6) << cmd_xyz_.x() << "," << cmd_xyz_.y() << "," << cmd_xyz_.z() << ","
       << cmd_q_.x() << "," << cmd_q_.y() << "," << cmd_q_.z() << "," << cmd_q_.w() << ","
       << act.x() << "," << act.y() << "," << act.z() << ","
       << r.x << "," << r.y << "," << r.z << "," << r.w << ","
       << std::setprecision(4);
  if (err) csv_ << *err * 1000.0;  // empty field: no reference path for this step
  csv_ << std::setprecision(6);
  for (double j : joints_) csv_ << "," << j;
  csv_ << "," << mode_ << "\n";
}

std::vector<Vec3> TaskRecorder::samples_of(const std::string & step) const
{
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = step_samples_.find(step);
  return it == step_samples_.end() ? std::vector<Vec3>{} : it->second;
}

std::vector<double> TaskRecorder::deviations_of(const std::string & step) const
{
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = step_dev_.find(step);
  return it == step_dev_.end() ? std::vector<double>{} : it->second;
}

std::optional<Vec3> TaskRecorder::tcp_xyz() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return last_tcp_;
}

void TaskRecorder::write_summary(const std::map<std::string, std::string> & extra_json)
{
  std::lock_guard<std::mutex> lk(mtx_);
  std::ofstream f(summary_path());
  f << "{\n  \"app\": " << json_str(opts_.app) << ",\n  \"run_dir\": " << json_str(run_dir_)
    << ",\n  \"tcp_link\": " << json_str(opts_.tcp_link) << ",\n  \"steps\": [";
  bool first = true;
  for (const auto & step : step_order_) {
    auto dev = step_dev_.count(step) ? step_dev_.at(step) : std::vector<double>{};
    auto tt = step_time_.count(step) ? step_time_.at(step) : std::pair<double, double>{0, 0};
    const size_t n = step_samples_.count(step) ? step_samples_.at(step).size() : 0;
    f << (first ? "" : ",") << "\n    {\"step\": " << json_str(step) << ", \"samples\": " << n
      << ", \"duration_s\": " << json_num(tt.second - tt.first) << ", \"path_deviation\": "
      << (dev.empty() ? std::string("null") : json_stats(path_stats(dev))) << "}";
    first = false;
  }
  f << "\n  ]";
  for (const auto & [k, v] : extra_json) f << ",\n  " << json_str(k) << ": " << v;
  f << "\n}\n";
}

void TaskRecorder::close()
{
  if (timer_) timer_->cancel();
  std::lock_guard<std::mutex> lk(mtx_);
  if (closed_) return;
  closed_ = true;
  bag_subs_.clear();
  bag_.reset();
  if (csv_.is_open()) csv_.close();
}

}  // namespace kr3_apps
