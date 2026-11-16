// End-to-end: hardware layer, controllers, cell supervisor gate and watchdog.
// Built twice: test_l0_supervisor_gate (mock hardware, 250 Hz) and, when Gazebo Fortress is
// installed, test_l1_supervisor_gate (KR3_GATE_L1: headless Gazebo physics). The safety
// behaviour must be identical on every level; only the hardware layer changes.
#include <gtest/gtest.h>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "stack_fixture.hpp"

using kr3_test::Probe;
using FJT = control_msgs::action::FollowJointTrajectory;
static const char * kJtc = "joint_trajectory_controller";
static const std::vector<std::string> kArm = {"joint_a1", "joint_a2", "joint_a3",
                                              "joint_a4", "joint_a5", "joint_a6"};
#ifdef KR3_GATE_L1
static const std::vector<std::string> kLaunch = {"mode:=gz", "gz_gui:=false", "moveit:=false",
                                                 "gripper:=none", "scene:=false"};
static constexpr double kMinRate = 50.0;   // gz ros2_control at the physics update rate
static const char * kLogName = "supervisor_gate_l1";
#else
static const std::vector<std::string> kLaunch = {"mode:=mock", "moveit:=false", "gripper:=none",
                                                 "scene:=false"};
static constexpr double kMinRate = 100.0;  // mock hardware at 250 Hz
static const char * kLogName = "supervisor_gate";
#endif

static std::unique_ptr<kr3_test::LaunchedStack> g_stack;
static std::unique_ptr<Probe> g_probe;
static rclcpp_action::Client<FJT>::SharedPtr g_fjt;

class Gate : public ::testing::Test
{
protected:
  Probe & p() { return *g_probe; }
  rclcpp_action::Client<FJT>::SharedPtr fjt()
  {
    // created once, destroyed explicitly in main() before the node (no static ROS objects)
    if (!g_fjt) g_fjt = rclcpp_action::create_client<FJT>(g_probe->node,
                                                      std::string("/") + kJtc + "/follow_joint_trajectory");
    return g_fjt;
  }
  FJT::Goal goal(double a1, double duration = 1.5)
  {
    FJT::Goal g;
    g.trajectory.joint_names = kArm;
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    for (const auto & j : kArm) pt.positions.push_back(p().joint(j));
    pt.positions[0] = a1;
    pt.time_from_start = rclcpp::Duration::from_seconds(duration);
    g.trajectory.points = {pt};
    return g;
  }
  // returns {accepted, error_code}
  std::pair<bool, int> send(const FJT::Goal & g)
  {
    if (!fjt()->wait_for_action_server(std::chrono::seconds(20))) return {false, -999};
    auto gh = fjt()->async_send_goal(g);
    if (gh.wait_for(std::chrono::seconds(15)) != std::future_status::ready || !gh.get()) return {false, -1};
    auto res = fjt()->async_get_result(gh.get());
    if (res.wait_for(std::chrono::seconds(15)) != std::future_status::ready) return {true, -2};
    auto r = res.get();
    return {true, r.result ? r.result->error_code : -3};
  }
};

TEST_F(Gate, T01_ReachesArmedWithControllerActive)
{
  ASSERT_TRUE(Probe::wait_for([&] {
    return p().mode() == "ARMED" && p().status().gated_controller_active;
  }, 90)) << "mode=" << p().mode();
  EXPECT_EQ(p().status().last_transition_reason.rfind("auto-arm", 0), 0u);
  EXPECT_TRUE(p().status().motion_allowed);
  EXPECT_EQ(p().controller_state(kJtc), "active");
}

TEST_F(Gate, T02_JointStatesRate)
{
  const double rate = p().js_rate(2.0);
  EXPECT_GT(rate, kMinRate) << "joint_states only " << rate << " Hz";
}

TEST_F(Gate, T03_TrajectoryExecutesAndMovingIsDetected)
{
  p().clear_modes();
  auto [accepted, code] = send(goal(0.4));
  ASSERT_TRUE(accepted);
  EXPECT_EQ(code, FJT::Result::SUCCESSFUL);
  EXPECT_NEAR(p().joint("joint_a1"), 0.4, 0.01);
  EXPECT_TRUE(Probe::wait_for([&] { return p().mode() == "ARMED"; }, 5));
  auto seen = p().modes_seen();
  EXPECT_NE(std::find(seen.begin(), seen.end(), "MOVING"), seen.end());
}

TEST_F(Gate, T04_ShadowBlocksMotion)
{
  auto r = p().request_mode("SHADOW", "operator disarms");
  ASSERT_TRUE(r.accepted) << r.message;
  ASSERT_TRUE(Probe::wait_for([&] { return p().controller_state(kJtc) == "inactive"; }, 10));
  const double before = p().joint("joint_a1");
  auto [accepted, code] = send(goal(-0.4));
  if (accepted) EXPECT_NE(code, FJT::Result::SUCCESSFUL);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_NEAR(p().joint("joint_a1"), before, 1e-3);
  EXPECT_FALSE(p().status().motion_allowed);
  std::this_thread::sleep_for(std::chrono::seconds(1));
  EXPECT_EQ(p().mode(), "SHADOW") << "auto-arm must be one-shot";
}

TEST_F(Gate, T05_IllegalRequestsRefused)
{
  EXPECT_FALSE(p().request_mode("MOVING").accepted);
  EXPECT_FALSE(p().request_mode("FAULT").accepted);
  EXPECT_FALSE(p().request_mode("BANANA").accepted);
  EXPECT_FALSE(p().request_mode("ARMED", "").accepted);
}

TEST_F(Gate, T06_Rearm)
{
  auto r = p().request_mode("ARMED", "operator confirms T1, zone clear");
  ASSERT_TRUE(r.accepted) << r.message;
  ASSERT_TRUE(Probe::wait_for([&] { return p().controller_state(kJtc) == "active"; }, 10));
  auto [accepted, code] = send(goal(0.0));
  ASSERT_TRUE(accepted);
  EXPECT_EQ(code, FJT::Result::SUCCESSFUL);
}

TEST_F(Gate, T07_WatchdogFaultAndAcknowledge)
{
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "ARMED"; }, 5));
  // dead driver: joint states stop flowing
  ASSERT_TRUE(p().switch_controllers({}, {"joint_state_broadcaster"}));
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "FAULT"; }, 5));
  EXPECT_NE(p().status().last_transition_reason.find("watchdog"), std::string::npos);
  EXPECT_TRUE(Probe::wait_for([&] { return p().controller_state(kJtc) == "inactive"; }, 10));
  EXPECT_FALSE(p().request_mode("ARMED", "skip the ack").accepted);
  EXPECT_FALSE(p().request_mode("SHADOW", "ack while stale").accepted);
  // driver back, operator acknowledges on the smartPAD, then re-arms explicitly
  ASSERT_TRUE(p().switch_controllers({"joint_state_broadcaster"}, {}));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  auto ack = p().request_mode("SHADOW", "acknowledged on smartPAD");
  ASSERT_TRUE(ack.accepted) << ack.message;
  std::this_thread::sleep_for(std::chrono::seconds(1));
  EXPECT_EQ(p().mode(), "SHADOW");
  ASSERT_TRUE(p().request_mode("ARMED", "operator re-arms after fault").accepted);
  EXPECT_TRUE(Probe::wait_for([&] {
    return p().mode() == "ARMED" && p().controller_state(kJtc) == "active";
  }, 15));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_stack = std::make_unique<kr3_test::LaunchedStack>(
    kLaunch, kLogName);
  g_probe = std::make_unique<Probe>("kr3_gate_probe");
  const int rc = RUN_ALL_TESTS();
  g_probe->stop();  // executor joined before the action client is destroyed
  g_fjt.reset();
  g_probe.reset();
  g_stack.reset();
  rclcpp::shutdown();
  return rc;
}
