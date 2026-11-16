// tracking_from_bag - per-joint tracking error and velocity-lag fit from a session bag.
//
//   ros2 run kr3_metrics tracking_from_bag <bag> [v_min_rad_s=0.02] [topic]
//
// Reads /joint_trajectory_controller/controller_state (error = reference - feedback) and fits
// e = tau * v_ref per joint over the samples with |v_ref| >= v_min. Prints CSV:
//   joint,n,tau_ms,r2,rms_deg,max_deg,v_at_max_rad_s,near_max
// tau is the lag a proportional position servo with gain 1/tau would show; r2 near 1 means the
// error is that lag and nothing else. Used to tell simulator servo settings from dynamics (L1)
// and to identify the real arm's lag (P4).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include "kr3_metrics/bag_tools.hpp"
#include "kr3_metrics/metrics.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: tracking_from_bag <bag> [v_min_rad_s=0.02] [topic]\n");
    return 2;
  }
  const std::string uri = argv[1];
  const double v_min = argc > 2 ? std::atof(argv[2]) : 0.02;
  const std::string topic = argc > 3 ? argv[3] : "/joint_trajectory_controller/controller_state";

  rosbag2_storage::StorageOptions so;
  so.uri = uri;
  so.storage_id = kr3_metrics::detect_storage(uri);
  rosbag2_cpp::Reader reader;
  try {
    reader.open(so, {"", ""});
  } catch (const std::exception & ex) {
    std::fprintf(stderr, "cannot open %s: %s\n", uri.c_str(), ex.what());
    return 1;
  }
  rclcpp::Serialization<control_msgs::msg::JointTrajectoryControllerState> ser;
  std::vector<std::string> order;
  std::map<std::string, std::pair<std::vector<double>, std::vector<double>>> data;
  size_t msgs = 0;
  while (reader.has_next()) {
    auto bm = reader.read_next();
    if (bm->topic_name != topic) continue;
    rclcpp::SerializedMessage sm(*bm->serialized_data);
    control_msgs::msg::JointTrajectoryControllerState m;
    ser.deserialize_message(&sm, &m);
    ++msgs;
    for (size_t i = 0; i < m.joint_names.size(); ++i) {
      if (i >= m.error.positions.size() || i >= m.reference.velocities.size()) break;
      const auto & j = m.joint_names[i];
      if (!data.count(j)) order.push_back(j);
      data[j].first.push_back(m.error.positions[i]);
      data[j].second.push_back(m.reference.velocities[i]);
    }
  }
  if (msgs == 0) {
    std::fprintf(stderr, "no %s messages in %s\n", topic.c_str(), uri.c_str());
    return 1;
  }
  const double deg = 180.0 / M_PI;
  std::printf("joint,n,tau_ms,r2,rms_deg,max_deg,v_at_max_rad_s,near_max\n");
  for (const auto & j : order) {
    const auto f = kr3_metrics::fit_velocity_lag(data[j].first, data[j].second, v_min);
    std::printf("%s,%zu,%.3f,%.4f,%.4f,%.4f,%.4f,%zu\n", j.c_str(), f.n, 1000.0 * f.tau_s, f.r2,
                f.rms * deg, f.max_abs * deg, f.v_at_max, f.near_max);
  }
  return 0;
}
