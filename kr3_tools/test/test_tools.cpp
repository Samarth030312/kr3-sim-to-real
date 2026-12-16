// Tools tests: FK validation end to end on the real xacro, CLI argument handling, net check.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../src/proc.hpp"

namespace
{
std::string tmp(const std::string & n) { return ::testing::TempDir() + n; }

std::vector<std::string> lines(const std::string & path)
{
  std::ifstream f(path);
  std::vector<std::string> out;
  for (std::string l; std::getline(f, l);) { out.push_back(l); }
  return out;
}

std::vector<std::string> split(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  for (std::string c; std::getline(ss, c, ',');) { out.push_back(c); }
  return out;
}
}  // namespace

TEST(FkValidate, TemplateRoundtripPassesGate)
{
  const std::string tpl = tmp("kr3_tpl.csv");
  int rc = -1;
  kr3_tools::capture(std::string(FK_EXE) + " --make-template " + tpl, &rc);
  ASSERT_EQ(rc, 0);
  ASSERT_NE(lines(tpl).at(0).find("SYNTHETIC"), std::string::npos);
  const std::string err = tmp("kr3_err.csv");
  const std::string out = kr3_tools::capture(std::string(FK_EXE) + " " + tpl + " --out " + err, &rc);
  EXPECT_EQ(rc, 0) << out;   // model vs itself: gate passes
  EXPECT_NE(out.find("PASS"), std::string::npos);
  EXPECT_EQ(lines(err).at(0).rfind("index,pos_err_mm", 0), 0u);
}

TEST(FkValidate, DetectsWrongReading)
{
  const std::string tpl = tmp("kr3_tpl2.csv");
  int rc = -1;
  kr3_tools::capture(std::string(FK_EXE) + " --make-template " + tpl, &rc);
  ASSERT_EQ(rc, 0);
  auto ls = lines(tpl);
  const auto hdr = split(ls.at(2));
  const std::size_t xi = std::find(hdr.begin(), hdr.end(), "x") - hdr.begin();
  auto vals = split(ls.back());
  vals[xi] = std::to_string(std::stod(vals[xi]) + 2.0);  // corrupt x by 2 mm -> gate must fail
  std::string row;
  for (std::size_t i = 0; i < vals.size(); ++i) { row += (i ? "," : "") + vals[i]; }
  ls.back() = row;
  std::ofstream f(tpl);
  for (const auto & l : ls) { f << l << "\n"; }
  f.close();
  const std::string out = kr3_tools::capture(std::string(FK_EXE) + " " + tpl, &rc);
  EXPECT_EQ(rc, 1) << out;
  EXPECT_NE(out.find("FAIL"), std::string::npos);
}

TEST(FkValidate, BadArguments)
{
  int rc = -1;
  kr3_tools::capture(std::string(FK_EXE) + " --bogus 2>&1", &rc);
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(FK_EXE) + " 2>&1", &rc);   // no csv, no template
  EXPECT_EQ(rc, 2);
}

TEST(NetCheck, FailsCleanlyWithoutRobot)
{
  int rc = -1;
  const std::string out =
    kr3_tools::capture("KUKA_IF=kr3-no-such-if0 timeout 30 " + std::string(NET_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 1) << out;
  EXPECT_NE(out.find("FAIL"), std::string::npos);
  EXPECT_NE(out.find("link down / no interface kr3-no-such-if0"), std::string::npos);
}

TEST(NetCheck, MissingToolsStopTheCheckLoudly)
{
  // #31: without ip/ping every later check ran on empty output (one even PASSED)
  int rc = -1;
  const std::string out = kr3_tools::capture(
    "env PATH=/nonexistent KUKA_IF=kr3-no-such-if0 " + std::string(NET_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 1) << out;
  EXPECT_NE(out.find("tool missing: ip"), std::string::npos) << out;
  EXPECT_EQ(out.find("PASS"), std::string::npos) << out;
}

TEST(NetCheck, RefusesShellInjection)
{
  int rc = -1;
  kr3_tools::capture("KUKA_IF='eth0;touch /tmp/kr3_pwned' " + std::string(NET_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 1);
  EXPECT_NE(std::system("test -e /tmp/kr3_pwned"), 0);
}

TEST(KukaCli, RejectsBadArguments)
{
  int rc = -1;
  kr3_tools::capture(std::string(CLI_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(CLI_EXE) + " sim --mode warp 2>&1", &rc);
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(CLI_EXE) + " arm 2>&1", &rc);            // --reason is mandatory
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(CLI_EXE) + " arm --reason 2>&1", &rc);   // option without value
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(CLI_EXE) + " teleport 2>&1", &rc);
  EXPECT_EQ(rc, 2);
  const std::string help = kr3_tools::capture(std::string(CLI_EXE) + " --help", &rc);
  EXPECT_EQ(rc, 0);
  EXPECT_NE(help.find("usage: kuka_cli"), std::string::npos);
}

// Robot meshes must be binary STL in metres, sized like a KR 3 R540 (C tool stl_info).
TEST(StlInfo, Kr3MeshesAreMetresAndPlausible)
{
  const std::string dir =
    ament_index_cpp::get_package_share_directory("kr3_description") + "/meshes/kr3r540/visual/";
  int rc = -1;
  const std::string out = kr3_tools::capture(std::string(STL_EXE) + " " + dir + "link_2.stl " + dir +
                                             "link_4.stl " + dir + "base_link.stl 2>&1", &rc);
  ASSERT_EQ(rc, 0) << out;
  std::istringstream lines(out);
  std::string line;
  int n = 0;
  while (std::getline(lines, line)) {
    ++n;
    const auto p = line.find("size=(");
    ASSERT_NE(p, std::string::npos) << line;
    double dx = 0, dy = 0, dz = 0;
    ASSERT_EQ(std::sscanf(line.c_str() + p, "size=(%lf %lf %lf)", &dx, &dy, &dz), 3) << line;
    const double longest = std::max({dx, dy, dz});
    EXPECT_GT(longest, 0.08) << line;   // a KR3 link is decimetres long ...
    EXPECT_LT(longest, 0.45) << line;   // ... and never metres (mm units would give 100s)
  }
  EXPECT_EQ(n, 3);
}

TEST(StlInfo, RejectsNonStl)
{
  int rc = -1;
  kr3_tools::capture(std::string(STL_EXE) + " /etc/hostname 2>&1", &rc);
  EXPECT_EQ(rc, 2);
  kr3_tools::capture(std::string(STL_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 1);
}

TEST(CellClearance, CornersBecomeBoxesInMetres)
{
  const std::string csv = tmp("corners.csv");
  {
    std::ofstream f(csv);
    f << "# id,x1,y1,z1,x2,y2,z2 [mm], smartPAD tool 0 base 0\n"
      << "fence_front,700,-400,0,720,400,900\n"
      << "box_left,300,250,-20,100,450,180\n";
  }
  int rc = -1;
  const std::string out = kr3_tools::capture(std::string(CLEAR_EXE) + " --from-corners " + csv + " 2>&1", &rc);
  EXPECT_EQ(rc, 0) << out;
  EXPECT_NE(out.find("{id: fence_front, type: box, size: [0.020, 0.800, 0.900], position: [0.710, 0.000, 0.450]}"),
            std::string::npos) << out;
  // corners in any order: size from the absolute difference
  EXPECT_NE(out.find("{id: box_left, type: box, size: [0.200, 0.200, 0.200], position: [0.200, 0.350, 0.080]}"),
            std::string::npos) << out;
}

TEST(CellClearance, RejectsBadInput)
{
  int rc = -1;
  kr3_tools::capture(std::string(CLEAR_EXE) + " 2>&1", &rc);
  EXPECT_EQ(rc, 1);
  const std::string csv = tmp("bad_corners.csv");
  { std::ofstream f(csv); f << "table,1,2,3\n"; }
  const std::string out = kr3_tools::capture(std::string(CLEAR_EXE) + " --from-corners " + csv + " 2>&1", &rc);
  EXPECT_EQ(rc, 1);
  EXPECT_NE(out.find("need id + 6 numbers"), std::string::npos) << out;
}
