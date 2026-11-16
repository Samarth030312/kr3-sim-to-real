// L0 end-to-end palletizing: 2 x 2 x 2 column stack built from an infeed station,
// every placement verified in x, y and z; recorded data.
#include <gtest/gtest.h>

#include <filesystem>

#include "app_fixture.hpp"
#include "kr3_pick_place/spin_thread.hpp"
#include "kr3_apps/cell_apps.hpp"

namespace fs = std::filesystem;
using namespace kr3_apps;

static std::unique_ptr<kr3_apps_test::LaunchedApp> g_launch;
// plain node: each test spins it with a SpinThread declared AFTER its ROS objects, so the
// executor is stopped before those objects are destroyed (Humble rmw_wait rule)
static rclcpp::Node::SharedPtr g_ros_node;

TEST(Palletizing, TwoByTwoByTwo)
{
  kr3_pick_place::PickPlace app(g_ros_node);
  SceneClient scene(g_ros_node);
  RecorderOptions ro;
  ro.app = "palletizing";
  ro.run_dir = kr3_apps_test::log_dir() + "/palletizing_run";
  ro.tcp_link = "gripper_tcp";
  fs::remove_all(ro.run_dir);
  TaskRecorder rec(g_ros_node, ro);
  kr3_pick_place::SpinThread spin(g_ros_node);  // declared last: stopped first
  app.motion().wait_ready(120.0);
  ASSERT_TRUE(kr3_apps_test::wait_for([&] {return app.world_objects().count("pallet") > 0;}, 60));
  PalletizingConfig cfg;  // 2 x 2 x 2 column stack
  auto rep = run_palletizing(app, scene, rec, cfg, [](const std::string & s) {std::cout << s << std::endl;});
  rec.write_summary({{"report", rep.json()}});
  rec.close();
  ASSERT_EQ(rep.results.size(), 8u);
  EXPECT_DOUBLE_EQ(rep.success_rate(), 1.0) << rep.json();
  const auto targets = make_pattern(cfg.pattern);
  for (size_t i = 0; i < targets.size(); ++i) {
    auto p = app.object_xyz("pal_" + std::to_string(i));
    ASSERT_TRUE(p.has_value());
    EXPECT_NEAR(p->x(), targets[i].x, 0.005);
    EXPECT_NEAR(p->y(), targets[i].y, 0.005);
    // L0 keeps every part at its 3 mm release clearance, so the stack grows by 53 mm per layer
    const double z = cfg.pattern.pallet_top_z + targets[i].layer * 0.053 + 0.025 + 0.003;
    EXPECT_NEAR(p->z(), z, 0.001) << "layer " << targets[i].layer;
  }
  EXPECT_TRUE(fs::exists(rec.csv_path()));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_launch = std::make_unique<kr3_apps_test::LaunchedApp>(
    "palletizing.launch.xml", std::vector<std::string>{"max_speed:=1.0"}, "palletizing");
  g_ros_node = std::make_shared<rclcpp::Node>("kr3_palletizing_test");
  const int rc = RUN_ALL_TESTS();
  g_ros_node.reset();
  g_launch.reset();
  rclcpp::shutdown();
  return rc;
}
