// Command-to-motion identification (P4): which dead time D and first-order lag T turn the commanded
// position r(t) into the measured position y(t)?   y_hat(t) = Lag_T[ r(t - D) ]
//
// Fitted by grid search over D and T on recorded data (controller_state: reference = r,
// feedback = y). The data come in segments (one per armed motion block); each segment starts at
// rest, so the lag state starts at r. The best pure delay (T = 0), the best pure lag (D = 0) and the
// best combination are reported: their RMSEs tell which mechanism the plant has.
#pragma once

#include <cstddef>
#include <vector>

namespace kr3_metrics
{

struct Segment
{
  std::vector<double> t, r, y;  // time [s], commanded, measured [rad]; t strictly increasing
};

struct DelayLag
{
  double delay_s{0}, lag_s{0}, rmse{0};
};

struct SysIdResult
{
  DelayLag best, best_delay_only, best_lag_only;
  double rmse_raw{0};  // y vs r without any model
  std::size_t samples{0};
};

/// Splits one recorded stream into segments wherever time jumps by more than max_gap_s.
std::vector<Segment> split_segments(const std::vector<double> & t, const std::vector<double> & r,
                                    const std::vector<double> & y, double max_gap_s = 0.1);

/// RMSE of the model y_hat = Lag_T[r(t - D)] against y over all segments (simulated on a dt grid).
double delay_lag_rmse(const std::vector<Segment> & segs, double delay_s, double lag_s, double dt = 0.001);

/// Grid search D in [0, d_max] and T in [0, t_max] with the given steps.
SysIdResult identify_delay_lag(const std::vector<Segment> & segs, double d_max = 0.060, double d_step = 0.001,
                               double t_max = 0.040, double t_step = 0.002);

}  // namespace kr3_metrics
