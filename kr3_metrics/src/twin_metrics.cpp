// Twin-tracking RMSE node (roadmap blueprint 3, P4).
// Compares the twin (/joint_states) with the real arm's namespaced stream (/real/joint_states)
// and publishes per-joint RMSE [deg] over a sliding window on /twin/rmse_deg.
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "kr3_metrics/metrics.hpp"

class TwinMetrics : public rclcpp::Node
{
public:
  TwinMetrics() : Node("twin_metrics")
  {
    joints_ = declare_parameter<std::vector<std::string>>(
      "joints", {"joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"});
    window_ = static_cast<std::size_t>(declare_parameter<int>("window_samples", 2500));  // ~10 s at 250 Hz
    const auto sim_topic = declare_parameter<std::string>("sim_topic", "/joint_states");
    const auto real_topic = declare_parameter<std::string>("real_topic", "/real/joint_states");
    sim_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      sim_topic, 50, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (auto v = extract(*m)) { sim_ = *v; }
      });
    real_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      real_topic, 50, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        auto v = extract(*m);
        if (!v || !sim_) { return; }
        sim_win_.push_back(*sim_);
        real_win_.push_back(*v);
        while (sim_win_.size() > window_) { sim_win_.pop_front(); real_win_.pop_front(); }
      });
    pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/twin/rmse_deg", 10);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
  }

private:
  std::optional<std::vector<double>> extract(const sensor_msgs::msg::JointState & m) const
  {
    std::map<std::string, double> d;
    for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      d[m.name[i]] = m.position[i];
    }
    std::vector<double> out;
    for (const auto & j : joints_) {
      auto it = d.find(j);
      if (it == d.end()) { return std::nullopt; }
      out.push_back(it->second);
    }
    return out;
  }

  void report()
  {
    if (sim_win_.size() < 10) { return; }
    const std::vector<std::vector<double>> s(sim_win_.begin(), sim_win_.end());
    const std::vector<std::vector<double>> r(real_win_.begin(), real_win_.end());
    std_msgs::msg::Float64MultiArray msg;
    for (double v : kr3_metrics::rmse_per_joint(s, r)) {
      msg.data.push_back(v * 180.0 / M_PI);
    }
    pub_->publish(msg);
  }

  std::vector<std::string> joints_;
  std::size_t window_;
  std::optional<std::vector<double>> sim_;
  std::deque<std::vector<double>> sim_win_, real_win_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sim_sub_, real_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TwinMetrics>());
  rclcpp::shutdown();
  return 0;
}
