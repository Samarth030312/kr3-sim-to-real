// L0 end-to-end dispensing: one closed glue bead (4 segments, flow stays on) with the nozzle
// 4 mm above the surface at 20 mm/s; path deviation and recorded data.
#include <gtest/gtest.h>

#include <filesystem>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "app_fixture.hpp"
#include "kr3_pick_place/spin_thread.hpp"
#include "kr3_apps/process_path.hpp"
#include "kr3_pick_place/pick_place.hpp"

namespace fs = std::filesystem;
using namespace kr3_apps;

static std::unique_ptr<kr3_apps_test::LaunchedApp> g_launch;
// plain node: each test spins it with a SpinThread declared AFTER its ROS objects, so the
// executor is stopped before those objects are destroyed (Humble rmw_wait rule)
static rclcpp::Node::SharedPtr g_ros_node;

TEST(Dispensing, ClosedBead)
{
  ProcessParams d;
  d.name = "dispense";
  d.io_topic = "/io/dispense_on";
  d.marker_topic = "/dispense/bead";
  auto job = load_job(ament_index_cpp::get_package_share_directory("kr3_apps") + "/config/dispensing_job.yaml", d);
  kr3_pick_place::Motion motion(g_ros_node, "manipulator", "world", "tool0", "torch_tcp");
  RecorderOptions ro;
  ro.app = "dispensing";
  ro.run_dir = kr3_apps_test::log_dir() + "/dispensing_run";
  ro.tcp_link = "torch_tcp";
  fs::remove_all(ro.run_dir);
  TaskRecorder rec(g_ros_node, ro);
  kr3_pick_place::SpinThread spin(g_ros_node);  // declared last: stopped first
  motion.wait_ready(120.0);
  ASSERT_TRUE(motion.ptp_joints(kr3_pick_place::kHome).ok);
  ProcessPath engine(g_ros_node, motion, rec, job.params);
  auto r = engine.run(job.paths[0].first, job.paths[0].second);
  std::cout << "glue: ok=" << r.ok << " dev max " << r.deviation.max_mm << " mm rms " << r.deviation.rms_mm
            << " mm, length " << r.length_m * 1000 << " mm, " << r.process_time_s << " s" << std::endl;
  EXPECT_TRUE(r.ok) << r.failed_step << ": " << r.detail;
  EXPECT_LT(r.deviation.max_mm, 1.0);
  EXPECT_NEAR(r.length_m, 0.34, 1e-6);
  // flow on once for the whole closed path, nozzle at the 4 mm standoff
  ASSERT_GE(r.io.size(), 2u);
  EXPECT_TRUE(r.io[r.io.size() - 2].on);
  EXPECT_FALSE(r.io.back().on);
  EXPECT_NEAR(r.io[r.io.size() - 2].tcp.z(), 0.036 + 0.004, 1e-3);
  rec.write_summary({{"paths", engine.json({r})}});
  rec.close();
  EXPECT_TRUE(fs::exists(rec.csv_path()));
  EXPECT_TRUE(fs::exists(rec.summary_path()));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_launch = std::make_unique<kr3_apps_test::LaunchedApp>(
    "dispensing.launch.xml", std::vector<std::string>{"max_speed:=1.0"}, "dispensing");
  g_ros_node = std::make_shared<rclcpp::Node>("kr3_dispensing_test");
  const int rc = RUN_ALL_TESTS();
  g_ros_node.reset();
  g_launch.reset();
  rclcpp::shutdown();
  return rc;
}
