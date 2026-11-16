// One cell session = one run in the experiment DB.
//
// cell_recorder opens the session run (bag, tracking error, joint_states timing) and announces
// its run_id on the latched topic /cell/session. An application started in the same session
// (pick_place, palletizing, welding, ...) attaches its metrics to that run instead of opening
// a second one, so bag, tracking error and application result share one run_id.
#pragma once

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace kr3_metrics
{

inline constexpr const char * kSessionTopic = "/cell/session";

inline rclcpp::QoS session_qos() { return rclcpp::QoS(1).reliable().transient_local(); }

/// Subscribes to /cell/session; run_id() is "" until a recorder has announced its run.
class SessionLink
{
public:
  explicit SessionLink(rclcpp::Node & node)
  {
    sub_ = node.create_subscription<std_msgs::msg::String>(
      kSessionTopic, session_qos(), [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        run_id_ = m->data;
      });
  }

  std::string run_id() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return run_id_;
  }

private:
  mutable std::mutex mtx_;
  std::string run_id_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

}  // namespace kr3_metrics
