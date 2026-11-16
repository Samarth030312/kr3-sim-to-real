// Record -> read round trip through rosbag2 (the P3 jitter pipeline) without a robot.
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "kr3_metrics/bag_tools.hpp"
#include "kr3_metrics/metrics.hpp"

namespace fs = std::filesystem;

TEST(BagJitter, WriteAndAnalyseBag)
{
  const fs::path uri = fs::path(::testing::TempDir()) / "kr3_run1";
  fs::remove_all(uri);
  {
    rosbag2_cpp::Writer w;
    rosbag2_storage::StorageOptions so;
    so.uri = uri.string();
    so.storage_id = "sqlite3";
    w.open(so, {"", ""});
    rosbag2_storage::TopicMetadata tm;
    tm.name = "/joint_states";
    tm.type = "sensor_msgs/msg/JointState";
    tm.serialization_format = "cdr";
    w.create_topic(tm);
    rclcpp::Serialization<sensor_msgs::msg::JointState> ser;
    int64_t t = 1000000000;
    for (int i = 0; i < 500; ++i) {
      t += (i != 250) ? 4000000 : 10000000;
      sensor_msgs::msg::JointState m;
      m.name = {"joint_a1"};
      m.position = {0.0};
      m.header.stamp.sec = static_cast<int32_t>(t / 1000000000);
      m.header.stamp.nanosec = static_cast<uint32_t>(t % 1000000000);
      auto sm = std::make_shared<rclcpp::SerializedMessage>();
      ser.serialize_message(&m, sm.get());
      w.write(sm, "/joint_states", "sensor_msgs/msg/JointState", rclcpp::Time(t));
    }
  }
  EXPECT_EQ(kr3_metrics::detect_storage(uri.string()), "sqlite3");
  const auto stamps = kr3_metrics::topic_stamps(uri.string());
  ASSERT_EQ(stamps.size(), 500u);
  EXPECT_EQ(kr3_metrics::topic_stamps(uri.string(), "/joint_states", true), stamps);
  EXPECT_THROW(kr3_metrics::topic_stamps(uri.string(), "/nope"), std::runtime_error);
  const auto s = kr3_metrics::cycle_stats(stamps);
  EXPECT_EQ(s.late, 1);
  EXPECT_NEAR(s.p50_ms, 4.0, 1e-9);
  // the CLI prints the same line
  const std::string cmd = std::string(JITTER_EXE) + " " + uri.string();
  std::unique_ptr<FILE, int (*)(FILE *)> p(popen(cmd.c_str(), "r"), pclose);
  char buf[512] = {0};
  ASSERT_TRUE(std::fgets(buf, sizeof(buf), p.get()));
  const std::string out(buf);
  EXPECT_NE(out.find(">6ms=1"), std::string::npos) << out;
  EXPECT_NE(out.find("p50=4.000"), std::string::npos) << out;
}
