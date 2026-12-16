#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "kr3_metrics/metrics.hpp"

using namespace kr3_metrics;

TEST(Metrics, Rmse)
{
  std::vector<std::vector<double>> sim(100, {0.0, 0.0}), real;
  for (int i = 0; i < 100; ++i) {
    real.push_back({0.1, (i % 2) ? 0.2 : -0.2});
  }
  const auto r = rmse_per_joint(sim, real);
  EXPECT_NEAR(r[0], 0.1, 1e-12);
  EXPECT_NEAR(r[1], 0.2, 1e-12);
  EXPECT_THROW(rmse_per_joint({{0, 0}, {0, 0}, {0, 0}}, {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}),
               std::invalid_argument);
}

TEST(Metrics, CycleStats4msWithOneLatePacket)
{
  std::vector<int64_t> t;
  int64_t acc = 0;
  for (int i = 0; i < 1000; ++i) {
    acc += 4000000;
    t.push_back(acc + (i >= 500 ? 5000000 : 0));  // one 9 ms gap
  }
  const auto s = cycle_stats(t);
  EXPECT_EQ(s.n, 999);
  EXPECT_NEAR(s.p50_ms, 4.0, 1e-9);
  EXPECT_NEAR(s.max_ms, 9.0, 1e-9);
  EXPECT_EQ(s.late, 1);
  EXPECT_NEAR(s.jitter_p99_ms(), 0.0, 1e-9);
  EXPECT_NE(s.text().find("p99"), std::string::npos);
  EXPECT_THROW(cycle_stats({1}), std::invalid_argument);
}

TEST(Metrics, LagRecoversKnownDelay)
{
  const double dt = 0.004;
  std::vector<double> cmd;
  for (double t = 0; t < 4.0 - 1e-9; t += dt) {
    cmd.push_back(std::sin(2 * M_PI * 0.7 * t) + 0.3 * std::sin(2 * M_PI * 2.3 * t));
  }
  const std::size_t delay = 12;  // 48 ms
  std::vector<double> meas(delay, cmd[0]);
  meas.insert(meas.end(), cmd.begin(), cmd.end() - delay);
  EXPECT_NEAR(command_to_motion_lag(cmd, meas, dt), 0.048, dt);
}

TEST(Metrics, Helpers)
{
  EXPECT_NEAR(tcp_error_mm({0, 0, 0.001}, {0, 0, 0}), 1.0, 1e-12);
  EXPECT_NEAR(percentile({1, 2, 3, 4}, 50), 2.5, 1e-12);
}

TEST(TrackingStats, RmsAndMaxOverallAndWhileMoving)
{
  kr3_metrics::TrackingStats t;
  const std::vector<std::string> j = {"a1", "a2"};
  const double d = M_PI / 180.0;  // 1 deg
  t.add(j, {1 * d, 0.0}, {0.0, 0.0});         // standing
  t.add(j, {3 * d, -2 * d}, {0.1, 0.0});      // moving
  t.add(j, {-4 * d, 2 * d}, {0.0, -0.2});     // moving
  const auto m = t.metrics();
  EXPECT_EQ(t.samples(), 3u);
  EXPECT_EQ(t.moving_samples(), 2u);
  EXPECT_NEAR(m.at("tracking_rms_deg/a1"), std::sqrt((1.0 + 9.0 + 16.0) / 3.0), 1e-9);
  EXPECT_NEAR(m.at("tracking_max_deg/a1"), 4.0, 1e-9);
  EXPECT_NEAR(m.at("tracking_rms_moving_deg/a1"), std::sqrt((9.0 + 16.0) / 2.0), 1e-9);
  EXPECT_NEAR(m.at("tracking_max_moving_deg/a2"), 2.0, 1e-9);
  EXPECT_TRUE(kr3_metrics::TrackingStats().metrics().empty());
}

TEST(Metrics, VelocityLagFitRecoversAServoGain)
{
  // P position servo, K = 25 1/s, following a trapezoidal velocity profile: e = v / K
  std::vector<double> e, v;
  for (int i = 0; i < 2000; ++i) {
    const double t = i * 0.004;
    const double vel = t < 1.0 ? 0.7 * t : (t < 6.0 ? 0.7 : std::max(0.0, 0.7 - 0.7 * (t - 6.0)));
    v.push_back(vel);
    e.push_back(vel / 25.0 + ((i % 7) - 3) * 1e-6);  // small measurement noise
  }
  const auto f = kr3_metrics::fit_velocity_lag(e, v, 0.01);
  EXPECT_NEAR(f.tau_s, 0.04, 1e-4);
  EXPECT_GT(f.r2, 0.999);
  EXPECT_NEAR(f.max_abs, 0.7 / 25.0, 1e-5);
  EXPECT_GT(f.near_max, 1000u);  // constant-velocity plateau: many samples at the peak
  // no motion -> nothing fitted
  const auto none = kr3_metrics::fit_velocity_lag({0.1, 0.2}, {0.0, 0.0}, 0.01);
  EXPECT_EQ(none.n, 0u);
  EXPECT_THROW(kr3_metrics::fit_velocity_lag({0.1}, {}, 0.0), std::invalid_argument);
}

TEST(Metrics, StopAnalysisMatchesAKnownDeceleration)
{
  // 0.5 rad/s until t0 = 1 s, then constant deceleration 5 rad/s^2: stops after 0.1 s, having
  // travelled v^2 / (2 a) = 0.025 rad; then at rest for 1 s. Sampled at 250 Hz.
  std::vector<double> t, q;
  const double v = 0.5, a = 5.0, t0 = 1.0, ts = v / a;
  for (int i = 0; i <= 600; ++i) {
    const double ti = i * 0.004;
    double qi;
    if (ti <= t0) {
      qi = v * ti;
    } else if (ti <= t0 + ts) {
      const double d = ti - t0;
      qi = v * t0 + v * d - 0.5 * a * d * d;
    } else {
      qi = v * t0 + v * v / (2.0 * a);
    }
    t.push_back(ti);
    q.push_back(qi);
  }
  const auto s = kr3_metrics::analyze_stop(t, q, t0);
  ASSERT_TRUE(s.stopped);
  EXPECT_NEAR(s.v_at_request, 0.5, 0.01);
  EXPECT_NEAR(s.stop_time_s, 0.1, 0.008);         // within two samples
  EXPECT_NEAR(s.stop_distance, 0.025, 0.0005);
  EXPECT_NEAR(s.drift, 0.0, 1e-9);
  // never comes to rest -> not stopped
  std::vector<double> tm(t.begin(), t.begin() + 300), qm;
  for (double ti : tm) qm.push_back(v * ti);
  EXPECT_FALSE(kr3_metrics::analyze_stop(tm, qm, 0.5).stopped);
  EXPECT_THROW(kr3_metrics::analyze_stop(t, q, 99.0), std::invalid_argument);
}

TEST(Metrics, StopAnalysisSpeedWhenTheStopFallsWithinOneSample)
{
  // L1 case (2026-11-08): 0.5 rad/s, then at rest from the next 4 ms sample on. The speed at the
  // request is the speed before it, not a difference across the stop (which gave 0.267 rad/s).
  std::vector<double> t, q;
  const double v = 0.5, t0 = 1.0;
  for (int i = 0; i <= 600; ++i) {
    const double ti = i * 0.004;
    t.push_back(ti);
    q.push_back(v * std::min(ti, t0 + 0.0003));  // 0.3 ms of motion after the request
  }
  const auto s = kr3_metrics::analyze_stop(t, q, t0 + 0.0001);
  ASSERT_TRUE(s.stopped);
  EXPECT_NEAR(s.v_at_request, 0.5, 1e-9);
  EXPECT_LE(s.stop_time_s, 0.008);
  EXPECT_NEAR(s.stop_distance, 0.00015, 1e-5);  // 0.3 ms at 0.5 rad/s, from the interpolated q(t0)
}

TEST(Metrics, StopSpeedRobustToArrivalJitter)
{
  // #29: positions on the controller's exact 4 ms grid at 0.05 rad/s, stamps = arrival time with
  // +-0.5 ms jitter (worst case: alternating). One 4 ms difference is off by up to 25 %; the
  // 5-sample fit must stay within 5 %.
  std::vector<double> t, q;
  const double v = 0.05;
  for (int k = 0; k < 200; ++k) {
    const double grid = 0.004 * k;
    const double moving = std::min(grid, 0.5);  // stops at 0.5 s
    q.push_back(v * moving);
    t.push_back(grid + ((k % 2) ? 0.0005 : -0.0005));
  }
  for (const double t0 : {0.2001, 0.2041, 0.3003}) {
    const auto s = kr3_metrics::analyze_stop(t, q, t0);
    EXPECT_NEAR(s.v_at_request, v, 0.05 * v) << "t0 " << t0;
  }
}
