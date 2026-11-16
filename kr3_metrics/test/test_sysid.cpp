#include <gtest/gtest.h>

#include <cmath>

#include "kr3_metrics/sysid.hpp"

using namespace kr3_metrics;

namespace
{
// one segment: smooth back-and-forth moves (cosine profiles, 0.07 rad, ~0.2 rad/s), sampled at 100 Hz;
// y = Lag_T[r(t - D)] simulated at 0.1 ms (finer than the fit grid), plus optional noise-free output
Segment make_segment(double delay, double lag)
{
  const double dt = 1e-4, T = 6.0;
  std::vector<double> tf, rf;
  for (double t = 0; t <= T; t += dt) {
    const double ph = std::fmod(t, 1.5);
    // velocity steps (ramps with sharp corners): only such excitation separates a lag from a delay;
    // on smooth profiles a lag T looks like a dead time T (the real H01/H03/H04 data are smooth)
    const double s = ph < 0.6 ? ph / 0.6 : (ph < 0.75 ? 1.0 : (ph < 1.35 ? 1.0 - (ph - 0.75) / 0.6 : 0.0));
    tf.push_back(t);
    rf.push_back(0.07 * s);
  }
  std::vector<double> yf(tf.size());
  const double alpha = lag > 0 ? 1 - std::exp(-dt / lag) : 1.0;
  double st = rf.front();
  const auto nd = static_cast<long>(std::lround(delay / dt));
  for (size_t i = 0; i < tf.size(); ++i) {
    const long j = static_cast<long>(i) - nd;
    st += alpha * (rf[j < 0 ? 0 : static_cast<size_t>(j)] - st);
    yf[i] = st;
  }
  Segment s;
  for (size_t i = 0; i < tf.size(); i += 100) {  // 100 Hz like controller_state
    s.t.push_back(100.0 + tf[i]);
    s.r.push_back(rf[i]);
    s.y.push_back(yf[i]);
  }
  return s;
}
}  // namespace

TEST(SysId, RecoversDelayAndLag)
{
  const auto r = identify_delay_lag({make_segment(0.020, 0.010)});
  EXPECT_NEAR(r.best.delay_s, 0.020, 0.0015);
  EXPECT_NEAR(r.best.lag_s, 0.010, 0.0025);
  EXPECT_LT(r.best.rmse, 0.7 * r.best_delay_only.rmse);  // 100 Hz sampling blurs the corners
  EXPECT_LT(r.best.rmse, 0.2 * r.best_lag_only.rmse);
}

TEST(SysId, PureDelayIsRecognised)
{
  const auto r = identify_delay_lag({make_segment(0.030, 0.0)});
  EXPECT_NEAR(r.best.delay_s, 0.030, 0.0015);
  EXPECT_LE(r.best.lag_s, 0.002);
  EXPECT_LT(r.best_delay_only.rmse, 0.1 * r.best_lag_only.rmse);
}

TEST(SysId, SegmentsSplitOnGaps)
{
  std::vector<double> t{0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 5, 5.01, 5.02, 5.03, 5.04, 5.05,
                        5.06, 5.07, 5.08, 5.09};
  std::vector<double> v(t.size(), 0.0);
  EXPECT_EQ(split_segments(t, v, v).size(), 2u);
}
