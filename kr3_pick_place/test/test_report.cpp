#include <gtest/gtest.h>

#include "kr3_pick_place/pick_place.hpp"

using kr3_pick_place::Report;
using kr3_pick_place::TrialResult;

TEST(Report, RateAndGate)
{
  Report r;
  for (int i = 0; i < 200; ++i) {
    TrialResult t;
    t.trial = i;
    t.success = (i != 3);
    t.cycle_time_s = 10.0;
    r.trials.push_back(t);
  }
  EXPECT_DOUBLE_EQ(r.success_rate(), 199.0 / 200.0);
  EXPECT_TRUE(r.p5_gate());
  EXPECT_NE(r.summary().find("PASS"), std::string::npos);
  EXPECT_NE(r.to_json().find("\"success_rate\": 0.995"), std::string::npos);
  Report small;
  small.trials.assign(r.trials.begin(), r.trials.begin() + 10);
  EXPECT_NE(small.summary().find("not met"), std::string::npos);
  EXPECT_DOUBLE_EQ(Report{}.success_rate(), 0.0);
}

TEST(Motion, ToolDownPointsZDown)
{
  auto t = kr3_pick_place::make_iso(kr3_pick_place::Vec3::Zero(), kr3_pick_place::kToolDown);
  EXPECT_TRUE(t.rotation().col(2).isApprox(Eigen::Vector3d(0, 0, -1), 1e-12));
}

TEST(Motion, PoseRoundTrip)
{
  auto t = kr3_pick_place::make_iso({0.1, 0.2, 0.3}, kr3_pick_place::kToolDown);
  auto p = kr3_pick_place::iso_to_pose(t);
  EXPECT_DOUBLE_EQ(p.position.x, 0.1);
  EXPECT_DOUBLE_EQ(p.position.z, 0.3);
  EXPECT_NEAR(std::abs(p.orientation.y), 1.0, 1e-12);
}
