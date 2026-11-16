// L0 end-to-end: MoveIt 2 (OMPL + Pilz PTP/LIN), cell scene, virtual gripper and the full
// pick-and-place application on mock hardware, plus the supervisor refusing motion.
#include <gtest/gtest.h>

#include <std_srvs/srv/trigger.hpp>

#include "kr3_pick_place/pick_place.hpp"
#include "stack_fixture.hpp"

using kr3_pick_place::MotionError;
using kr3_pick_place::PickPlace;
using kr3_pick_place::Vec3;
using kr3_test::Probe;

static std::unique_ptr<kr3_test::LaunchedStack> g_stack;
static std::unique_ptr<Probe> g_probe;
static std::unique_ptr<PickPlace> g_app;

static int trials_from_env()
{
  const char * v = std::getenv("KR3_PICK_TRIALS");
  return v ? std::max(1, std::atoi(v)) : 5;
}

class PickPlaceL0 : public ::testing::Test
{
protected:
  Probe & p() { return *g_probe; }
  PickPlace & app() { return *g_app; }
};

TEST_F(PickPlaceL0, T01_SceneLoaded)
{
  auto objs = app().world_objects();
  for (const char * id : {"table", "back_wall", "tray", "block_1", "block_2", "block_3"}) {
    EXPECT_TRUE(objs.count(id)) << id;
  }
}

TEST_F(PickPlaceL0, T02_PtpJointHome)
{
  ASSERT_TRUE(app().home());
  for (const auto & [j, v] : kr3_pick_place::kHome) EXPECT_NEAR(p().joint(j), v, 2e-3) << j;
}

TEST_F(PickPlaceL0, T03_PilzLinReachesCartesianTarget)
{
  const Vec3 target(0.30, 0.05, 0.20);
  ASSERT_TRUE(app().motion().ptp(Vec3(0.30, 0.0, 0.25)).ok);
  auto r = app().motion().lin(target);
  ASSERT_TRUE(r.ok) << "error code " << r.error_code;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  auto tcp = app().motion().lookup_xyz("world", "gripper_tcp");
  ASSERT_TRUE(tcp.has_value());
  EXPECT_LT((*tcp - target).norm(), 1e-3) << "TCP " << (*tcp - target).norm() * 1000 << " mm off";
}

TEST_F(PickPlaceL0, T04_OmplFreeSpace)
{
  EXPECT_TRUE(app().motion().free(Vec3(0.25, -0.20, 0.25)).ok);
}

TEST_F(PickPlaceL0, T05_SinglePickAndPlace)
{
  auto r = app().run("block_1", {0.26, 0.28});
  ASSERT_TRUE(r.success) << "failed at " << r.failed_step << ": " << r.detail;
  auto f = app().object_xyz("block_1");
  ASSERT_TRUE(f.has_value());
  EXPECT_NEAR(f->x(), 0.26, 0.005);
  EXPECT_NEAR(f->y(), 0.28, 0.005);
}

TEST_F(PickPlaceL0, T06_FailedCycleRecovers)
{
  // a refused cycle (target inside the back wall) must not poison the next one
  const auto start = app().object_xyz("block_3");
  ASSERT_TRUE(start.has_value());
  auto r = app().run("block_3", {-0.40, 0.0});
  EXPECT_FALSE(r.success);
  auto back = app().object_xyz("block_3");
  ASSERT_TRUE(back.has_value()) << "object left attached after a failed cycle";
  EXPECT_LT((*back - *start).norm(), 1e-6) << "ghost object not restored";
  r = app().run("block_3", {0.20, 0.30});
  EXPECT_TRUE(r.success) << "next cycle failed at " << r.failed_step << ": " << r.detail;
}

TEST_F(PickPlaceL0, T07_RandomizedTrials)
{
  const int n = trials_from_env();
  auto report = kr3_pick_place::run_trials(
    app(), n, 7, "block_2", {0.28, 0.36, -0.05, 0.05}, {0.20, 0.34, 0.25, 0.30}, 0.031,
    [](const std::string & s) { std::cout << s << std::endl; });
  std::cout << report.summary() << std::endl;
  EXPECT_DOUBLE_EQ(report.success_rate(), 1.0) << report.summary();
}

TEST_F(PickPlaceL0, T08_SupervisorRefusesMotionInShadow)
{
  // MOVING -> SHADOW is not legal; disarm once settled
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "ARMED"; }, 5));
  ASSERT_TRUE(p().request_mode("SHADOW", "operator disarms").accepted);
  ASSERT_TRUE(Probe::wait_for([&] {
    auto s = app().motion().status();
    return s && !s->motion_allowed;
  }, 5));
  const double before = p().joint("joint_a1");
  EXPECT_THROW(app().motion().ptp(Vec3(0.30, 0.0, 0.25)), MotionError);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_NEAR(p().joint("joint_a1"), before, 1e-4);
  ASSERT_TRUE(p().request_mode("ARMED", "operator re-arms").accepted);
  app().motion().wait_ready(10.0);
  EXPECT_TRUE(app().home());
}

TEST_F(PickPlaceL0, T09_SceneReset)
{
  auto cli = p().client<std_srvs::srv::Trigger>("/scene_loader/reset");
  auto res = p().call<std_srvs::srv::Trigger>(cli, std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(res && res->success);
  EXPECT_TRUE(Probe::wait_for([&] {
    auto b = app().object_xyz("block_1");
    return b && std::abs(b->y() + 0.12) < 1e-6;
  }, 5));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_stack = std::make_unique<kr3_test::LaunchedStack>(
    std::vector<std::string>{"mode:=mock", "moveit:=true", "gripper:=parallel", "scene:=true",
                             "max_speed:=1.0"}, "moveit_pick_place");
  g_probe = std::make_unique<Probe>("kr3_pick_probe");
  g_app = std::make_unique<PickPlace>(g_probe->node);
  int rc = 1;
  try {
    g_app->motion().wait_ready(120.0);
    if (!Probe::wait_for([] { return g_app->world_objects().count("block_2") > 0; }, 60)) {
      throw std::runtime_error("cell scene was not loaded");
    }
    rc = RUN_ALL_TESTS();
  } catch (const std::exception & e) {
    std::cerr << "setup failed: " << e.what() << " (see " << g_stack->log() << ")" << std::endl;
  }
  g_probe->stop();  // no callbacks may run while the app is destroyed
  g_app.reset();
  g_probe.reset();
  g_stack.reset();
  rclcpp::shutdown();
  return rc;
}
