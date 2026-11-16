// L0: a recorded session produces a rosbag2 recording of the cell topics and an experiment
// database entry with summary metrics (principle P6).
#include <gtest/gtest.h>

#include <filesystem>

#include "kr3_metrics/experiment_db.hpp"
#include "kr3_metrics/session_link.hpp"
#include "stack_fixture.hpp"

namespace fs = std::filesystem;

TEST(Recording, SessionIsRecordedToBagAndDatabase)
{
  const char * dir = std::getenv("KR3_TEST_LOG_DIR");
  const std::string run_dir = std::string(dir ? dir : "/tmp") + "/recording_runs";
  fs::remove_all(run_dir);
  std::string announced;
  {
    // gripper on: it publishes finger joints on /joint_states too, which must not skew the period
    kr3_test::LaunchedStack stack({"mode:=mock", "moveit:=false", "gripper:=parallel", "scene:=false",
                                   "record:=true", "run_dir:=" + run_dir}, "recording");
    kr3_test::Probe probe("kr3_rec_probe");
    ASSERT_TRUE(kr3_test::Probe::wait_for([&] { return probe.mode() == "ARMED"; }, 90))
      << "see " << stack.log();
    // the recorder announces its run for the applications of this session
    kr3_metrics::SessionLink session(*probe.node);
    EXPECT_TRUE(kr3_test::Probe::wait_for([&] { return !session.run_id().empty(); }, 10));
    announced = session.run_id();
    std::this_thread::sleep_for(std::chrono::seconds(5));  // ~1250 joint_states at 250 Hz
    probe.stop();  // executor joined before the subscription is destroyed
  }  // stack stopped with SIGINT -> recorder closes the bag and writes metrics

  ASSERT_TRUE(fs::exists(run_dir + "/experiments.db"));
  kr3_metrics::ExperimentDB db(run_dir + "/experiments.db");
  const auto runs = db.runs("E000_sessions");
  ASSERT_EQ(runs.size(), 1u);
  const std::string run_id = std::get<0>(runs.front());
  EXPECT_EQ(std::get<1>(runs.front()), "sim");
  EXPECT_EQ(announced, run_id);

  const auto m = db.metrics(run_id);
  ASSERT_TRUE(m.count("msgs/joint_states")) << "joint_states not recorded";
  EXPECT_GT(m.at("msgs/joint_states"), 500.0);
  EXPECT_TRUE(m.count("msgs/cell/status"));
  ASSERT_TRUE(m.count("joint_states_period_mean_ms"));
  EXPECT_NEAR(m.at("joint_states_period_mean_ms"), 4.0, 0.4);  // 250 Hz mock loop, arm only
  ASSERT_TRUE(m.count("joint_states_stamp_period_mean_ms"));  // driver cycle from header stamps
  EXPECT_NEAR(m.at("joint_states_stamp_period_mean_ms"), 4.0, 0.4);
  EXPECT_TRUE(m.count("msgs/robot_description")) << "URDF not in the bag (Foxglove 3D)";
  for (const auto & kv : m) {
    EXPECT_EQ(kv.first.find("/_action/"), std::string::npos) << kv.first << " must not be recorded";
  }

  const fs::path bag = run_dir + "/" + run_id;
  ASSERT_TRUE(fs::is_directory(bag));
  EXPECT_TRUE(fs::exists(bag / "metadata.yaml"));
  const auto hash = db.query_text("SELECT controllers_yaml_hash FROM config_snapshot WHERE run_id=?", run_id);
  ASSERT_TRUE(hash.has_value());
  EXPECT_EQ(hash->size(), 64u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
