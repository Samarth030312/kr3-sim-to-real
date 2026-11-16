#include "kr3_metrics/sysid.hpp"

#include <algorithm>
#include <cmath>

namespace kr3_metrics
{
namespace
{
// linear interpolation of (t, v) at time q; clamped to the ends (a segment starts and ends at rest)
double interp(const std::vector<double> & t, const std::vector<double> & v, double q, size_t & hint)
{
  if (q <= t.front()) return v.front();
  if (q >= t.back()) return v.back();
  while (hint + 1 < t.size() && t[hint + 1] < q) ++hint;
  while (hint > 0 && t[hint] > q) --hint;
  const double a = (q - t[hint]) / (t[hint + 1] - t[hint]);
  return v[hint] + a * (v[hint + 1] - v[hint]);
}
}  // namespace

std::vector<Segment> split_segments(const std::vector<double> & t, const std::vector<double> & r,
                                    const std::vector<double> & y, double max_gap_s)
{
  std::vector<Segment> out;
  const size_t n = std::min({t.size(), r.size(), y.size()});
  for (size_t i = 0; i < n; ++i) {
    if (out.empty() || t[i] - out.back().t.back() > max_gap_s) out.emplace_back();
    if (!out.back().t.empty() && t[i] <= out.back().t.back()) continue;  // keep t strictly increasing
    out.back().t.push_back(t[i]);
    out.back().r.push_back(r[i]);
    out.back().y.push_back(y[i]);
  }
  out.erase(std::remove_if(out.begin(), out.end(), [](const Segment & s) { return s.t.size() < 10; }), out.end());
  return out;
}

double delay_lag_rmse(const std::vector<Segment> & segs, double delay_s, double lag_s, double dt)
{
  double sum = 0;
  size_t n = 0;
  const double alpha = lag_s > 0 ? 1.0 - std::exp(-dt / lag_s) : 1.0;
  for (const auto & s : segs) {
    size_t hint = 0, k = 0;
    double state = s.r.front();
    // simulate on the dt grid from the segment start; compare at the measurement times
    for (double tg = s.t.front(); k < s.t.size(); tg += dt) {
      state += alpha * (interp(s.t, s.r, tg - delay_s, hint) - state);
      while (k < s.t.size() && s.t[k] <= tg + 0.5 * dt) {
        if (s.t[k] >= tg - 0.5 * dt) {
          const double e = s.y[k] - state;
          sum += e * e;
          ++n;
        }
        ++k;
      }
    }
  }
  return n ? std::sqrt(sum / static_cast<double>(n)) : NAN;
}

SysIdResult identify_delay_lag(const std::vector<Segment> & segs, double d_max, double d_step, double t_max,
                               double t_step)
{
  SysIdResult res;
  res.best.rmse = res.best_delay_only.rmse = res.best_lag_only.rmse = INFINITY;
  for (const auto & s : segs) res.samples += s.t.size();
  res.rmse_raw = delay_lag_rmse(segs, 0.0, 0.0);
  // integer grid indices: a floating-point counter accumulates rounding and can skip the last value
  const int nd = static_cast<int>(std::lround(d_max / d_step)), nt = static_cast<int>(std::lround(t_max / t_step));
  for (int i = 0; i <= nd; ++i) {
    const double d = i * d_step;
    for (int k = 0; k <= nt; ++k) {
      const double tl = k * t_step;
      const double e = delay_lag_rmse(segs, d, tl);
      if (e < res.best.rmse) res.best = {d, tl, e};
      if (k == 0 && e < res.best_delay_only.rmse) res.best_delay_only = {d, 0, e};
    }
  }
  for (int k = 0; k <= 100; ++k) {  // pure lag 0-100 ms in 1 ms: may need more than t_max
    const double tl = k * 0.001;
    const double e = delay_lag_rmse(segs, 0.0, tl);
    if (e < res.best_lag_only.rmse) res.best_lag_only = {0, tl, e};
  }
  return res;
}

}  // namespace kr3_metrics
