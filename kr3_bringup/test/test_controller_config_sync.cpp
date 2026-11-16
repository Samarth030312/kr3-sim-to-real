// The per-mode controller configurations must stay identical except the L1 servo model:
// ros2_controllers_gz.yaml may differ from ros2_controllers.yaml only in the trajectory
// controller's command interface and gains (ADR-0007); the other modes link to the base file.
// Also checks that the L1 servo model is physically sane: every arm joint has gains, the lag
// tau = (1 - ff) / p is positive and below 50 ms, and the discrete loop at 250 Hz is stable
// without overshoot (0 < 1 - p * dt < 1).
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

namespace fs = std::filesystem;

namespace
{
const fs::path kCfg = fs::path(KR3_BRINGUP_SOURCE_DIR) / "config";

std::string read(const fs::path & p)
{
  std::ifstream f(p);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

// the JTC parameters without the keys the L1 servo model may change
YAML::Node without_servo(const fs::path & p)
{
  YAML::Node root = YAML::LoadFile(p.string());
  auto params = root["joint_trajectory_controller"]["ros__parameters"];
  params.remove("command_interfaces");
  params.remove("gains");
  return root;
}
}  // namespace

TEST(ControllerConfig, OtherModesUseTheBaseFile)
{
  const auto base = read(kCfg / "ros2_controllers.yaml");
  ASSERT_FALSE(base.empty());
  for (const char * m : {"mock", "rsisim", "real"}) {
    const auto p = kCfg / (std::string("ros2_controllers_") + m + ".yaml");
    ASSERT_TRUE(fs::exists(p)) << p;
    EXPECT_EQ(read(p), base) << p << " must be the base configuration";
  }
}

TEST(ControllerConfig, GzDiffersOnlyInTheServoModel)
{
  const auto base = without_servo(kCfg / "ros2_controllers.yaml");
  const auto gz = without_servo(kCfg / "ros2_controllers_gz.yaml");
  EXPECT_EQ(YAML::Dump(gz), YAML::Dump(base))
    << "ros2_controllers_gz.yaml drifted from ros2_controllers.yaml outside the servo block";
}

TEST(ControllerConfig, GzServoModelIsPhysicallySane)
{
  const YAML::Node jtc = YAML::LoadFile((kCfg / "ros2_controllers_gz.yaml").string())
    ["joint_trajectory_controller"]["ros__parameters"];
  ASSERT_EQ(jtc["command_interfaces"].size(), 1u);
  EXPECT_EQ(jtc["command_interfaces"][0].as<std::string>(), "velocity");
  const double dt = 1.0 / 250.0;
  for (const auto & j : jtc["joints"]) {
    const auto name = j.as<std::string>();
    const auto g = jtc["gains"][name];
    ASSERT_TRUE(g) << "no gains for " << name;
    const double p = g["p"].as<double>(), ff = g["ff_velocity_scale"].as<double>();
    EXPECT_GT(p, 0.0) << name;
    EXPECT_GE(ff, 0.0) << name;
    EXPECT_LE(ff, 1.0) << name;
    const double tau = (1.0 - ff) / p;
    EXPECT_GT(tau, 0.0) << name << ": a lag-free servo is not a physical prior";
    EXPECT_LT(tau, 0.05) << name;
    const double loop = 1.0 - p * dt;  // error factor per controller cycle
    EXPECT_GT(loop, 0.0) << name << ": overshooting discrete loop";
    EXPECT_LT(loop, 1.0) << name;
  }
}
