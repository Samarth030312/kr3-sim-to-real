// L2 protocol SIL end to end: cell.launch.xml mode:=rsisim. The C++ RSI hardware interface
// talks UDP/XML to the C KR C4 simulator every 4 ms; controllers, supervisor and apps are the
// same as at L0 and L3. Ends with an RSI connection loss that must drive the cell to FAULT.
#include <gtest/gtest.h>

#include <dirent.h>
#include <signal.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <sstream>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "stack_fixture.hpp"

using kr3_test::Probe;
using FJT = control_msgs::action::FollowJointTrajectory;
static const char * kJtc = "joint_trajectory_controller";
static const std::vector<std::string> kArm = {"joint_a1", "joint_a2", "joint_a3",
                                              "joint_a4", "joint_a5", "joint_a6"};

static std::unique_ptr<kr3_test::LaunchedStack> g_stack;
static std::unique_ptr<Probe> g_probe;
static rclcpp_action::Client<FJT>::SharedPtr g_fjt;

static std::string log_dir()
{
  const char * d = std::getenv("KR3_LOG_DIR");
  return d ? d : "/tmp";
}

// SIGINT every process whose executable path ends in `name` (no pkill dependency).
static int signal_process(const std::string & name, int sig)
{
  int hits = 0;
  DIR * d = opendir("/proc");
  if (!d) return 0;
  while (dirent * e = readdir(d)) {
    const pid_t pid = static_cast<pid_t>(std::atoi(e->d_name));
    if (pid <= 0 || pid == getpid()) continue;
    std::ifstream f(std::string("/proc/") + e->d_name + "/cmdline");
    std::string argv0;
    std::getline(f, argv0, '\0');
    if (argv0.size() >= name.size() && argv0.compare(argv0.size() - name.size(), name.size(), name) == 0) {
      if (kill(pid, sig) == 0) ++hits;
    }
  }
  closedir(d);
  return hits;
}

static std::string read_file(const std::string & path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

class RsiSim : public ::testing::Test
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
  std::pair<bool, int> move_a1(double a1, double duration)
  {
    FJT::Goal g;
    g.trajectory.joint_names = kArm;
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    for (const auto & j : kArm) pt.positions.push_back(p().joint(j));
    pt.positions[0] = a1;
    pt.time_from_start = rclcpp::Duration::from_seconds(duration);
    g.trajectory.points = {pt};
    if (!fjt()->wait_for_action_server(std::chrono::seconds(20))) return {false, -999};
    auto gh = fjt()->async_send_goal(g);
    if (gh.wait_for(std::chrono::seconds(10)) != std::future_status::ready || !gh.get()) return {false, -1};
    auto res = fjt()->async_get_result(gh.get());
    if (res.wait_for(std::chrono::duration<double>(duration + 10.0)) != std::future_status::ready) return {true, -2};
    auto r = res.get();
    return {true, r.result ? r.result->error_code : -3};
  }
};

TEST_F(RsiSim, T01_ConnectsAndArms)
{
  ASSERT_TRUE(Probe::wait_for([&] {
    return p().mode() == "ARMED" && p().status().gated_controller_active;
  }, 90)) << "mode=" << p().mode() << " (see " << g_stack->log() << ")";
  EXPECT_EQ(p().status().hw_mode, "rsisim");
  // joint states come from the simulator's <AIPos>: start = home pose
  EXPECT_NEAR(p().joint("joint_a2"), -M_PI / 2, 1e-3);
  EXPECT_NEAR(p().joint("joint_a5"), M_PI / 2, 1e-3);
}

TEST_F(RsiSim, T02_LoopRunsAtTheRsiCycle)
{
  const double rate = p().js_rate(3.0);
  EXPECT_GT(rate, 200.0) << "joint_states " << rate << " Hz: the 4 ms RSI cycle must drive the loop";
  EXPECT_LT(rate, 300.0) << "joint_states " << rate << " Hz: faster than the controller clock?";
}

TEST_F(RsiSim, T03_TrajectoryThroughTheUdpLoop)
{
  auto [accepted, code] = move_a1(0.3, 2.0);
  ASSERT_TRUE(accepted);
  EXPECT_EQ(code, FJT::Result::SUCCESSFUL);
  // the simulated controller's actual axis (AIPos) followed the correction
  EXPECT_NEAR(p().joint("joint_a1"), 0.3, 0.01);
  std::tie(accepted, code) = move_a1(0.0, 2.0);
  ASSERT_TRUE(accepted);
  EXPECT_EQ(code, FJT::Result::SUCCESSFUL);
  EXPECT_NEAR(p().joint("joint_a1"), 0.0, 0.01);
}

TEST_F(RsiSim, T04_ConnectionLossDrivesFault)
{
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "ARMED"; }, 5));
  // the controller side goes away (RSI program stopped / cable pulled)
  ASSERT_GE(signal_process("/kr3_rsi_sim", SIGINT), 1) << "simulator process not found";
  ASSERT_TRUE(Probe::wait_for([&] { return p().mode() == "FAULT"; }, 10))
    << "mode=" << p().mode() << " (see " << g_stack->log() << ")";
  EXPECT_FALSE(p().status().motion_allowed);
  // simulator statistics recorded for the run
  const std::string stats = read_file(log_dir() + "/kr3_rsi_sim_stats.txt");
  ASSERT_FALSE(stats.empty()) << "no simulator stats in " << log_dir();
  EXPECT_NE(stats.find("stop_reason: signal"), std::string::npos) << stats;
  EXPECT_NE(stats.find("late_or_missing: "), std::string::npos);
  std::cout << "---- kr3_rsi_sim stats ----\n" << stats << std::endl;
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  std::remove((log_dir() + "/kr3_rsi_sim_stats.txt").c_str());
  g_stack = std::make_unique<kr3_test::LaunchedStack>(
    std::vector<std::string>{"mode:=rsisim", "moveit:=false", "gripper:=none", "scene:=false"}, "l2_rsisim");
  g_probe = std::make_unique<Probe>("kr3_rsi_probe");
  const int rc = RUN_ALL_TESTS();
  g_probe->stop();  // executor joined before the action client is destroyed
  g_fjt.reset();
  g_probe.reset();
  g_stack.reset();
  rclcpp::shutdown();
  return rc;
}
