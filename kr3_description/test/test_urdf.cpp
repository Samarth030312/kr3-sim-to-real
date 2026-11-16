// Model tests (testing pyramid 'Model' layer): the xacro expands in every mode, matches the
// datasheet, and the frames follow the documented conventions.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <string>

#include "kr3_common/kuka_frames.hpp"
#include "kr3_common/urdf_kinematics.hpp"

using kr3_common::JointValues;
using kr3_common::UrdfKinematics;
using kr3_common::Vec3;

namespace
{

const std::string kShare = ament_index_cpp::get_package_share_directory("kr3_description");
const std::array<std::string, 6> kJoints{"joint_a1", "joint_a2", "joint_a3",
                                         "joint_a4", "joint_a5", "joint_a6"};

std::string run(const std::string & cmd, int * status = nullptr)
{
  std::string out;
  std::unique_ptr<FILE, int (*)(FILE *)> p(popen(cmd.c_str(), "r"), pclose);
  if (!p) {
    throw std::runtime_error("popen failed: " + cmd);
  }
  char buf[4096];
  while (std::fgets(buf, sizeof(buf), p.get())) {
    out += buf;
  }
  const int rc = pclose(p.release());
  if (status) {
    *status = rc;
  }
  return out;
}

std::string xacro(const std::map<std::string, std::string> & args = {})
{
  std::string cmd = "xacro " + kShare + "/urdf/kr3r540.urdf.xacro";
  for (const auto & [k, v] : args) {
    cmd += " " + k + ":=" + v;
  }
  int rc = 0;
  std::string urdf = run(cmd + " 2>/dev/null", &rc);
  if (rc != 0 || urdf.empty()) {
    throw std::runtime_error("xacro failed: " + cmd);
  }
  return urdf;
}

JointValues home()
{
  const double h = kr3_common::kPi / 2;
  return {{"joint_a1", 0}, {"joint_a2", -h}, {"joint_a3", h},
          {"joint_a4", 0}, {"joint_a5", h}, {"joint_a6", 0}};
}

}  // namespace

class XacroModes : public ::testing::TestWithParam<std::tuple<std::string, std::string>> {};

TEST_P(XacroModes, Expands)
{
  const auto & [mode, gripper] = GetParam();
  const std::string urdf = xacro({{"mode", mode}, {"gripper", gripper},
                                  {"controllers_file", "/tmp/c.yaml"}});
  EXPECT_NE(urdf.find("<ros2_control"), std::string::npos);
  UrdfKinematics kin(urdf);
  for (const auto & j : kJoints) {
    EXPECT_TRUE(kin.joints().count(j)) << j;
  }
  EXPECT_EQ(kin.has_link("gripper_tcp"), gripper == "parallel");
  const std::map<std::string, std::string> plugin{
    {"mock", "mock_components/GenericSystem"}, {"gz", "ign_ros2_control/IgnitionSystem"},
    {"rsisim", "kr3_rsi/RsiHardwareInterface"}, {"real", "kr3_rsi/RsiHardwareInterface"}};
  EXPECT_NE(urdf.find(plugin.at(mode)), std::string::npos) << mode;
}

INSTANTIATE_TEST_SUITE_P(
  AllModes, XacroModes,
  ::testing::Combine(::testing::Values("mock", "gz", "rsisim", "real"),
                     ::testing::Values("parallel", "none")));

TEST(Model, CheckUrdfIfAvailable)
{
  if (std::system("command -v check_urdf >/dev/null 2>&1") != 0) {
    GTEST_SKIP() << "check_urdf not installed";
  }
  const std::string path = ::testing::TempDir() + "kr3_check.urdf";
  std::ofstream(path) << xacro();
  int rc = 0;
  const std::string out = run("check_urdf " + path + " 2>&1", &rc);
  EXPECT_EQ(rc, 0) << out;
}

TEST(Model, LimitsMatchDatasheet)
{
  const YAML::Node ds = YAML::LoadFile(kShare + "/config/datasheet_limits.yaml")["axes_deg"];
  UrdfKinematics kin(xacro());
  for (const auto & j : kJoints) {
    const auto & joint = kin.joints().at(j);
    EXPECT_NEAR(kr3_common::rad2deg(*joint.lower), ds[j]["lower"].as<double>(), 1e-6) << j;
    EXPECT_NEAR(kr3_common::rad2deg(*joint.upper), ds[j]["upper"].as<double>(), 1e-6) << j;
    EXPECT_NEAR(kr3_common::rad2deg(*joint.velocity), ds[j]["velocity"].as<double>(), 1e-6) << j;
  }
}

TEST(Model, ReachMatchesDatasheet)
{
  // wrist centre (A5) horizontal distance from A1 axis when stretched: datasheet 541 mm
  UrdfKinematics kin(xacro());
  JointValues zero;
  for (const auto & j : kJoints) {
    zero[j] = 0.0;
  }
  EXPECT_NEAR(kin.fk(zero, "base_link", "link_5")(0, 3) * 1000.0, 541.0, 2.0);
}

TEST(Model, HomeToolDown)
{
  UrdfKinematics kin(xacro());
  const auto t = kin.fk(home(), "world", "tool0");
  EXPECT_TRUE(t.col(2).head(3).isApprox(Vec3(0, 0, -1), 1e-9));
  const auto tcp = kin.fk(home(), "world", "gripper_tcp");
  EXPECT_LT(tcp(2, 3), t(2, 3));  // TCP is below the flange when pointing down
}

TEST(Model, InitialPositionsInsideLimits)
{
  const YAML::Node init = YAML::LoadFile(kShare + "/config/initial_positions.yaml")["initial_positions"];
  JointValues q;
  for (const auto & kv : init) {
    q[kv.first.as<std::string>()] = kv.second.as<double>();
  }
  UrdfKinematics kin(xacro());
  EXPECT_TRUE(kin.within_limits(q, kr3_common::deg2rad(5)));
}

TEST(Model, MountPoseArgument)
{
  UrdfKinematics kin(xacro({{"mount_z", "0.75"}}));
  EXPECT_NEAR(kin.fk({}, "world", "base_link")(2, 3), 0.75, 1e-12);
}
