// L0 end-to-end conveyor picking: belt + photo-eye (conveyor_sim), 5 parts picked from the
// stopped belt and placed on the pallet, belt restarted after each pick; recorded data.
#include <gtest/gtest.h>

#include <filesystem>
#include <set>

#include "app_fixture.hpp"
#include "kr3_pick_place/spin_thread.hpp"
#include "kr3_apps/cell_apps.hpp"

namespace fs = std::filesystem;
using namespace kr3_apps;

static std::unique_ptr<kr3_apps_test::LaunchedApp> g_launch;
// plain node: each test spins it with a SpinThread declared AFTER its ROS objects, so the
// executor is stopped before those objects are destroyed (Humble rmw_wait rule)
static rclcpp::Node::SharedPtr g_ros_node;

TEST(Conveyor, FivePartsFromBeltToPallet)
{
  kr3_pick_place::PickPlace app(g_ros_node);
  ConveyorClient conveyor(g_ros_node);
  RecorderOptions ro;
  ro.app = "conveyor_pick";
  ro.run_dir = kr3_apps_test::log_dir() + "/conveyor_run";
  ro.tcp_link = "gripper_tcp";
  fs::remove_all(ro.run_dir);
  TaskRecorder rec(g_ros_node, ro);
  kr3_pick_place::SpinThread spin(g_ros_node);  // declared last: stopped first
  app.motion().wait_ready(120.0);
  ConveyorPickConfig cfg;
  cfg.parts = 5;
  auto rep = run_conveyor_pick(app, conveyor, rec, cfg, [](const std::string & s) {std::cout << s << std::endl;});
  rec.write_summary({{"report", rep.json()}});
  rec.close();
  ASSERT_EQ(rep.results.size(), 5u);
  EXPECT_DOUBLE_EQ(rep.success_rate(), 1.0) << rep.json();
  // every part is now on the pallet, distinct parts
  std::set<std::string> ids;
  for (const auto & r : rep.results) {
    ids.insert(r.object_id);
    EXPECT_LT(r.xy_error_mm, 5.0);
    auto p = app.object_xyz(r.object_id);
    ASSERT_TRUE(p.has_value()) << r.object_id;
    EXPECT_GT(p->y(), 0.14) << r.object_id << " not on the pallet";
  }
  EXPECT_EQ(ids.size(), 5u);
  EXPECT_TRUE(fs::exists(rec.summary_path()));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_launch = std::make_unique<kr3_apps_test::LaunchedApp>(
    "conveyor.launch.xml", std::vector<std::string>{"max_speed:=1.0"}, "conveyor");
  g_ros_node = std::make_shared<rclcpp::Node>("kr3_conveyor_test");
  const int rc = RUN_ALL_TESTS();
  g_ros_node.reset();
  g_launch.reset();
  rclcpp::shutdown();
  return rc;
}
