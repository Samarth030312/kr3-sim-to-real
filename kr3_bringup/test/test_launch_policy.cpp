// Launch-time policy guard: invalid argument combinations must shut the whole launch down
// before anything can move. The cell supervisor validates and exits (on_exit="shutdown").
#include <gtest/gtest.h>

#include "stack_fixture.hpp"

using kr3_test::LaunchedStack;

TEST(LaunchPolicy, MockAboveFullSpeedShutsDown)
{
  LaunchedStack s({"mode:=mock", "max_speed:=1.5", "moveit:=false", "gripper:=none", "scene:=false"},
                  "policy_speed");
  EXPECT_TRUE(s.wait_exit(60.0)) << "launch kept running with max_speed 1.5 (see " << s.log() << ")";
}

TEST(LaunchPolicy, UnknownModeRefused)
{
  LaunchedStack s({"mode:=warp", "moveit:=false"}, "policy_mode");
  EXPECT_TRUE(s.wait_exit(60.0)) << "launch accepted mode:=warp (see " << s.log() << ")";
}

TEST(LaunchPolicy, ValidMockLaunchKeepsRunning)
{
  LaunchedStack s({"mode:=mock", "max_speed:=1.0", "moveit:=false", "gripper:=none", "scene:=false"},
                  "policy_ok");
  EXPECT_FALSE(s.wait_exit(15.0)) << "valid launch exited (see " << s.log() << ")";
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
