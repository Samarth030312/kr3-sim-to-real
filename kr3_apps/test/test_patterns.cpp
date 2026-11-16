#include <gtest/gtest.h>

#include "kr3_apps/cell_apps.hpp"

TEST(Pattern, TwoByTwoByTwoInterlocked)
{
  kr3_apps::PalletPattern p;  // 2 x 2 x 2, pitch 50 x 60 mm
  p.interlock = true;          // brick bond is an option (physically unstable at this pitch)
  auto t = kr3_apps::make_pattern(p);
  ASSERT_EQ(t.size(), 8u);
  EXPECT_DOUBLE_EQ(t[0].x, p.origin_x);
  EXPECT_DOUBLE_EQ(t[1].x, p.origin_x + p.pitch_x);
  EXPECT_DOUBLE_EQ(t[2].y, p.origin_y + p.pitch_y);
  // second layer: half-pitch brick shift and one layer higher
  EXPECT_EQ(t[4].layer, 1);
  EXPECT_DOUBLE_EQ(t[4].x, p.origin_x + 0.5 * p.pitch_x);
  EXPECT_DOUBLE_EQ(t[4].surface_z, p.pallet_top_z + p.layer_height);
  EXPECT_DOUBLE_EQ(t[0].surface_z, p.pallet_top_z);
}

TEST(Pattern, DefaultIsAPhysicallyStableColumnStack)
{
  const kr3_apps::PalletPattern p;
  EXPECT_FALSE(p.interlock);
  EXPECT_DOUBLE_EQ(p.layer_height, 0.05);  // = block height; release clearance comes from PickPlace
  const auto t = kr3_apps::make_pattern(p);
  ASSERT_EQ(t.size(), 8u);
  EXPECT_DOUBLE_EQ(t[4].x, t[0].x);  // layer 2 directly on layer 1
  EXPECT_DOUBLE_EQ(t[4].y, t[0].y);
  EXPECT_DOUBLE_EQ(t[4].surface_z, p.pallet_top_z + 0.05);
}

TEST(Pattern, NoInterlockAndIndices)
{
  kr3_apps::PalletPattern p;
  p.rows = 3;
  p.cols = 1;
  p.layers = 3;
  p.interlock = false;
  auto t = kr3_apps::make_pattern(p);
  ASSERT_EQ(t.size(), 9u);
  for (size_t i = 0; i < t.size(); ++i) {
    EXPECT_EQ(t[i].index, static_cast<int>(i));
    EXPECT_DOUBLE_EQ(t[i].x, p.origin_x);
  }
}

TEST(Report, RateAndJson)
{
  kr3_apps::HandlingReport r;
  r.app = "palletizing";
  for (int i = 0; i < 4; ++i) {
    kr3_apps::HandlingResult h;
    h.index = i;
    h.success = i != 2;
    h.xy_error_mm = 0.1;
    h.z_error_mm = 0.0;
    r.results.push_back(h);
  }
  EXPECT_DOUBLE_EQ(r.success_rate(), 0.75);
  EXPECT_NE(r.json().find("\"success_rate\": 0.75"), std::string::npos);
  EXPECT_DOUBLE_EQ(kr3_apps::HandlingReport{}.success_rate(), 0.0);
}

TEST(Json, Escaping)
{
  EXPECT_EQ(kr3_apps::json_str("a\"b\\c\n"), "\"a\\\"b\\\\c\\n\"");
  EXPECT_EQ(kr3_apps::json_num(NAN), "null");
}
