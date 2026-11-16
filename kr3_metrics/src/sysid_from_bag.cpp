// sysid_from_bag - dead time and lag of every joint, from a session bag (P4).
//
//   ros2 run kr3_metrics sysid_from_bag <bag> [topic]
//
// Reads /joint_trajectory_controller/controller_state (header time, reference = commanded,
// feedback = measured), splits it into the armed motion blocks and fits y = Lag_T[r(t - D)] per
// joint (kr3_metrics/sysid.hpp). Prints CSV:
//   joint,samples,raw_rmse_deg,delay_only_ms,delay_only_rmse_deg,lag_only_ms,lag_only_rmse_deg,
//   best_delay_ms,best_lag_ms,best_rmse_deg
// A best RMSE far below both single-mechanism RMSEs means the plant has both; the twin (L2
// simulator) is set from best_delay/best_lag and checked by running this on the twin's own bag.
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include "kr3_metrics/bag_tools.hpp"
#include "kr3_metrics/sysid.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: sysid_from_bag <bag> [topic] | sysid_from_bag <bag> --eval <delay_ms> <lag_ms>\n");
    return 2;
  }
  const std::string uri = argv[1];
  // --eval D T: RMSE of one fixed model (a twin setting) instead of the fit; = twin vs real arm
  const bool eval = argc > 4 && std::string(argv[2]) == "--eval";
  const double eval_d = eval ? std::atof(argv[3]) / 1e3 : 0, eval_t = eval ? std::atof(argv[4]) / 1e3 : 0;
  const std::string topic = (!eval && argc > 2) ? argv[2] : "/joint_trajectory_controller/controller_state";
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
  struct Series { std::vector<double> t, r, y; };
  std::map<std::string, Series> data;
  while (reader.has_next()) {
    auto bm = reader.read_next();
    if (bm->topic_name != topic) continue;
    rclcpp::SerializedMessage sm(*bm->serialized_data);
    control_msgs::msg::JointTrajectoryControllerState m;
    ser.deserialize_message(&sm, &m);
    const double t = rclcpp::Time(m.header.stamp).seconds();
    for (size_t i = 0; i < m.joint_names.size(); ++i) {
      if (i >= m.reference.positions.size() || i >= m.feedback.positions.size()) break;
      const auto & j = m.joint_names[i];
      if (!data.count(j)) order.push_back(j);
      data[j].t.push_back(t);
      data[j].r.push_back(m.reference.positions[i]);
      data[j].y.push_back(m.feedback.positions[i]);
    }
  }
  if (order.empty()) {
    std::fprintf(stderr, "no %s messages in %s\n", topic.c_str(), uri.c_str());
    return 1;
  }
  const double deg = 180.0 / M_PI;
  if (eval) {
    std::printf("joint,samples,raw_rmse_deg,model_delay_ms,model_lag_ms,model_rmse_deg\n");
    for (const auto & j : order) {
      const auto segs = kr3_metrics::split_segments(data[j].t, data[j].r, data[j].y);
      size_t n = 0;
      for (const auto & s : segs) n += s.t.size();
      std::printf("%s,%zu,%.4f,%.1f,%.1f,%.4f\n", j.c_str(), n, kr3_metrics::delay_lag_rmse(segs, 0, 0) * deg,
                  eval_d * 1e3, eval_t * 1e3, kr3_metrics::delay_lag_rmse(segs, eval_d, eval_t) * deg);
    }
    return 0;
  }
  std::printf("joint,samples,raw_rmse_deg,delay_only_ms,delay_only_rmse_deg,lag_only_ms,lag_only_rmse_deg,"
              "best_delay_ms,best_lag_ms,best_rmse_deg\n");
  for (const auto & j : order) {
    const auto segs = kr3_metrics::split_segments(data[j].t, data[j].r, data[j].y);
    const auto s = kr3_metrics::identify_delay_lag(segs);
    std::printf("%s,%zu,%.4f,%.0f,%.4f,%.0f,%.4f,%.0f,%.0f,%.4f\n", j.c_str(), s.samples, s.rmse_raw * deg,
                s.best_delay_only.delay_s * 1e3, s.best_delay_only.rmse * deg, s.best_lag_only.lag_s * 1e3,
                s.best_lag_only.rmse * deg, s.best.delay_s * 1e3, s.best.lag_s * 1e3, s.best.rmse * deg);
    std::fflush(stdout);
  }
  return 0;
}
