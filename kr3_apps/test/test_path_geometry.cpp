#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>

#include "kr3_apps/path_geometry.hpp"
#include "kr3_apps/process_path.hpp"

using kr3_apps::Seam;
using kr3_apps::Vec3;
constexpr double kPi = 3.14159265358979323846;

TEST(Circle, SemicircleThroughThreePoints)
{
  auto c = kr3_apps::circle_from_points({0.30, 0.03, 0.036}, {0.32, 0.05, 0.036}, {0.34, 0.03, 0.036});
  ASSERT_TRUE(c.has_value());
  EXPECT_NEAR(c->radius, 0.02, 1e-12);
  EXPECT_TRUE(c->center.isApprox(Vec3(0.32, 0.03, 0.036), 1e-12));
  EXPECT_NEAR(c->sweep, kPi, 1e-9);
}

TEST(Circle, SweepPassesThroughMidPoint)
{
  // three-quarter arc: mid on the far side
  auto c = kr3_apps::circle_from_points({1, 0, 0}, {-1, 0, 0}, {0, -1, 0});
  ASSERT_TRUE(c.has_value());
  EXPECT_NEAR(c->sweep, 1.5 * kPi, 1e-9);
  Seam s{"a", Seam::Type::Arc, {1, 0, 0}, {-1, 0, 0}, {0, -1, 0}};
  auto pts = kr3_apps::sample_seam(s, 0.01);
  EXPECT_LT(kr3_apps::distance_to_polyline({-1, 0, 0}, pts), 1e-4);
  EXPECT_TRUE(pts.front().isApprox(Vec3(1, 0, 0)));
  EXPECT_TRUE(pts.back().isApprox(Vec3(0, -1, 0), 1e-9));
}

TEST(Circle, CollinearRejected)
{
  EXPECT_FALSE(kr3_apps::circle_from_points({0, 0, 0}, {1, 0, 0}, {2, 0, 0}).has_value());
}

TEST(Seam, LengthAndSampling)
{
  Seam l{"l", Seam::Type::Line, {0, 0, 0}, {}, {0.08, 0, 0}};
  EXPECT_NEAR(kr3_apps::seam_length(l), 0.08, 1e-12);
  auto pts = kr3_apps::sample_seam(l, 0.001);
  EXPECT_EQ(pts.size(), 81u);
  Seam a{"a", Seam::Type::Arc, {0.30, 0.03, 0}, {0.32, 0.05, 0}, {0.34, 0.03, 0}};
  EXPECT_NEAR(kr3_apps::seam_length(a), 0.02 * kPi, 1e-9);
  EXPECT_NEAR(kr3_apps::polyline_length(kr3_apps::sample_seam(a, 0.0002)), 0.02 * kPi, 1e-6);
  EXPECT_TRUE(kr3_apps::seam_direction(a).isApprox(Vec3(0, 1, 0), 1e-9));
}

TEST(Weave, AmplitudeAndEnds)
{
  Seam s{"w", Seam::Type::Line, {0, 0, 0}, {}, {0.03, 0, 0}, 0.0015, 1.0};
  auto pts = kr3_apps::weave_path(s, 0.008, 12);
  ASSERT_GT(pts.size(), 40u);
  EXPECT_TRUE(pts.front().isApprox(s.start));
  EXPECT_TRUE(pts.back().isApprox(s.end));
  double max_lat = 0;
  for (const auto & p : pts) max_lat = std::max(max_lat, std::abs(p.y()));
  EXPECT_NEAR(max_lat, 0.0015, 1e-4);
  Seam none{"n", Seam::Type::Line, {0, 0, 0}, {}, {0.03, 0, 0}};
  EXPECT_EQ(kr3_apps::weave_path(none, 0.008).size(), 2u);
}

TEST(Torch, PushTiltsTipForward)
{
  const Vec3 dir(1, 0, 0);
  auto q0 = kr3_apps::torch_orientation(dir, 0, 0);
  EXPECT_TRUE((q0 * Vec3::UnitZ()).isApprox(Vec3(0, 0, -1), 1e-12));
  auto q = kr3_apps::torch_orientation(dir, 0, 10);
  const Vec3 z = q * Vec3::UnitZ();
  EXPECT_GT(z.x(), 0.15);  // tip leans toward the travel direction
  EXPECT_NEAR(std::acos(-z.z()) * 180 / kPi, 10.0, 1e-9);
  EXPECT_NEAR(z.y(), 0.0, 1e-12);
  auto qw = kr3_apps::torch_orientation(dir, 30, 0);
  EXPECT_NEAR(std::abs((qw * Vec3::UnitZ()).y()), std::sin(30 * kPi / 180), 1e-9);
}

TEST(Stats, DistanceAndPercentiles)
{
  std::vector<Vec3> poly = {{0, 0, 0}, {1, 0, 0}};
  EXPECT_NEAR(kr3_apps::distance_to_polyline({0.5, 0.002, 0}, poly), 0.002, 1e-12);
  EXPECT_NEAR(kr3_apps::distance_to_polyline({1.5, 0, 0}, poly), 0.5, 1e-12);
  std::vector<double> d;
  for (int i = 1; i <= 100; ++i) d.push_back(i * 1e-5);  // 0.01 .. 1.0 mm
  auto s = kr3_apps::path_stats(d);
  EXPECT_NEAR(s.max_mm, 1.0, 1e-9);
  EXPECT_NEAR(s.p95_mm, 0.95, 1e-9);
  EXPECT_NEAR(s.mean_mm, 0.505, 1e-9);
  EXPECT_EQ(kr3_apps::path_stats({}).n, 0u);
}

TEST(Job, LoadsSeamsAndRejectsBadInput)
{
  const std::string path = testing::TempDir() + "/job.yaml";
  std::ofstream(path) << "process: {travel_speed: 0.01, standoff: 0.002}\n"
                         "paths:\n"
                         "  - id: a\n"
                         "    segments:\n"
                         "      - {type: line, start: [0,0,0], end: [0.1,0,0], weave: {amplitude: 0.001, frequency: 2}}\n"
                         "      - {type: arc, start: [0.1,0,0], mid: [0.12,0.02,0], end: [0.1,0.04,0]}\n";
  auto job = kr3_apps::load_job(path, {});
  EXPECT_DOUBLE_EQ(job.params.travel_speed, 0.01);
  EXPECT_DOUBLE_EQ(job.params.standoff, 0.002);
  ASSERT_EQ(job.paths.size(), 1u);
  EXPECT_EQ(job.paths[0].second.size(), 2u);
  EXPECT_DOUBLE_EQ(job.paths[0].second[0].weave_amplitude, 0.001);
  EXPECT_EQ(job.paths[0].second[1].type, Seam::Type::Arc);
  std::ofstream(path) << "paths:\n  - id: b\n    segments:\n"
                         "      - {type: arc, start: [0,0,0], mid: [1,0,0], end: [2,0,0]}\n";
  EXPECT_THROW(kr3_apps::load_job(path, {}), std::runtime_error);
  std::ofstream(path) << "process: {travel_speed: 0.5}\npaths: []\n";
  EXPECT_THROW(kr3_apps::load_job(path, {}), std::runtime_error);
  std::remove(path.c_str());
}
