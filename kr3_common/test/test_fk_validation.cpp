#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <random>

#include "kr3_common/fk_validation.hpp"
#include "test_urdf_string.hpp"

using namespace kr3_common;

namespace
{
std::vector<std::array<double, 6>> poses(int n, unsigned seed = 1)
{
  std::mt19937 rng(seed);
  auto u = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  std::vector<std::array<double, 6>> out;
  for (int i = 0; i < n; ++i) {
    const double sign = u(0, 1) < 0.5 ? -1.0 : 1.0;
    out.push_back({u(-160, 160), u(-150, 40), u(-100, 145), u(-170, 170), sign * u(15, 110), u(-300, 300)});
  }
  return out;
}
std::string tmpfile(const std::string & name) { return ::testing::TempDir() + name; }
}  // namespace

TEST(FkValidation, SelfConsistentRowsPassGate)
{
  UrdfKinematics kin(kr3_test_urdf());
  const auto s = fk::summarize(fk::compare(kin, fk::synthesize_rows(kin, poses(18))));
  EXPECT_TRUE(s.passed) << s.text();
  EXPECT_LT(s.max_pos_mm, 1e-6);
}

TEST(FkValidation, LinkLengthErrorIsDetected)
{
  UrdfKinematics truth(kr3_test_urdf(0.262));
  UrdfKinematics model(kr3_test_urdf());
  const auto s = fk::summarize(fk::compare(model, fk::synthesize_rows(truth, poses(18))));
  EXPECT_FALSE(s.passed);
  EXPECT_GT(s.max_pos_mm, 1.0);
}

TEST(FkValidation, TooFewPosesFailsGate)
{
  UrdfKinematics kin(kr3_test_urdf());
  EXPECT_FALSE(fk::summarize(fk::compare(kin, fk::synthesize_rows(kin, poses(5)))).passed);
  EXPECT_FALSE(fk::summarize({}).passed);
}

TEST(FkValidation, CsvRoundtrip)
{
  UrdfKinematics kin(kr3_test_urdf());
  const auto rows = fk::synthesize_rows(kin, poses(3));
  const std::string p = tmpfile("kr3_poses.csv");
  fk::write_rows_csv(p, rows, "# comment line\n");
  const auto back = fk::read_rows(p);
  ASSERT_EQ(back.size(), 3u);
  EXPECT_NEAR(back[0].at("x"), rows[0].at("x"), 1e-3);
  const std::string e = tmpfile("kr3_err.csv");
  fk::write_errors_csv(e, fk::compare(kin, back));
  std::ifstream f(e);
  std::string header;
  std::getline(f, header);
  EXPECT_EQ(header.rfind("index,pos_err_mm", 0), 0u);
}

TEST(FkValidation, MissingColumnsThrow)
{
  const std::string p = tmpfile("kr3_bad.csv");
  std::ofstream(p) << "a1,a2\n1,2\n";
  EXPECT_THROW(fk::read_rows(p), std::runtime_error);
  EXPECT_THROW(fk::read_rows(tmpfile("does_not_exist.csv")), std::runtime_error);
}

TEST(FkValidation, RemoveToolRoundtrip)
{
  // flange rows -> with a tool (as the smartPAD would show them) -> remove_tool -> flange again
  UrdfKinematics kin(kr3_test_urdf());
  const KukaFrame tool{36.704, 0.237, 32.399, -3.9776, -4.5859, 0.0};
  const auto flange = fk::synthesize_rows(kin, poses(6));
  auto with_tool = flange;
  for (auto & r : with_tool) {
    const KukaFrame f = matrix_to_kuka_frame(
      kuka_frame_to_matrix({r.at("x"), r.at("y"), r.at("z"), r.at("a"), r.at("b"), r.at("c")}) *
      kuka_frame_to_matrix(tool));
    r["x"] = f.x; r["y"] = f.y; r["z"] = f.z; r["a"] = f.a; r["b"] = f.b; r["c"] = f.c;
  }
  const auto s = fk::summarize(fk::compare(kin, fk::remove_tool(with_tool, tool)));
  EXPECT_LT(s.max_pos_mm, 1e-6);
  EXPECT_LT(s.max_rot_deg, 1e-4);  // acos near 1: ~1e-6 deg numerical noise
}

TEST(FkValidation, RemoveToolRealHomeReading)
{
  // KR C4 2026-11-09: HOME {0,-90,90,0,90,0} displayed with TOOL_DATA[1] "HO1" active.
  // The flange there is (280, 0, 550) mm in the KR 3 R540 datasheet geometry.
  fk::Row r{{"x", 243.30}, {"y", 0.24}, {"z", 517.60}, {"a", -176.02}, {"b", 4.59}, {"c", -180.00}};
  const auto f = fk::remove_tool({r}, {36.704, 0.237, 32.399, -3.9776, -4.5859, 0.0}).at(0);
  EXPECT_NEAR(f.at("x"), 280.0, 0.01);
  EXPECT_NEAR(f.at("y"), 0.0, 0.01);
  EXPECT_NEAR(f.at("z"), 550.0, 0.01);
}
