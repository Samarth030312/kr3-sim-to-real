// envelope_from_bag - how far each joint moves in a recorded run (L3 stage-3 envelope).
//
//   ros2 run kr3_metrics envelope_from_bag <bag> [topic=/joint_states]
//
// Prints CSV, angles in degrees:
//   joint,start_deg,min_deg,max_deg,from_start_deg,half_span_deg,mid_deg
// from_start = largest |q - first sample|: the RSI envelope needed if the KRL program starts RSI
// at the run's first pose. half_span/mid = the envelope needed, and the start pose to use, if
// the KRL program moves to the middle of the range first.
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "kr3_metrics/bag_tools.hpp"
#include "kr3_metrics/envelope.hpp"

namespace
{
int run(const std::string & uri, const std::string & topic)
{
  rosbag2_storage::StorageOptions so;
  so.uri = uri;
  so.storage_id = kr3_metrics::detect_storage(uri);
  rosbag2_cpp::Reader reader;
  reader.open(so, {"", ""});
  rclcpp::Serialization<sensor_msgs::msg::JointState> ser;
  kr3_metrics::EnvelopeAccumulator acc;
  size_t msgs = 0;
  while (reader.has_next()) {
    auto bm = reader.read_next();
    if (bm->topic_name != topic) continue;
    rclcpp::SerializedMessage sm(*bm->serialized_data);
    sensor_msgs::msg::JointState m;
    ser.deserialize_message(&sm, &m);
    acc.add(m.name, m.position);
    ++msgs;
  }
  if (msgs == 0) {
    std::fprintf(stderr, "no %s messages in %s\n", topic.c_str(), uri.c_str());
    return 1;
  }
  const double d = 180.0 / M_PI;
  std::printf("joint,start_deg,min_deg,max_deg,from_start_deg,half_span_deg,mid_deg\n");
  for (const auto & j : acc.result()) {
    std::printf("%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", j.joint.c_str(), j.start * d, j.min * d,
                j.max * d, j.from_start * d, j.half_span * d, j.mid * d);
  }
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: envelope_from_bag <bag> [topic=/joint_states]\n");
    return 2;
  }
  try {
    return run(argv[1], argc > 2 ? argv[2] : "/joint_states");
  } catch (const std::exception & ex) {
    std::fprintf(stderr, "envelope_from_bag: %s\n", ex.what());
    return 1;
  } catch (...) {
    std::fprintf(stderr, "envelope_from_bag: unknown error\n");
    return 1;
  }
}
