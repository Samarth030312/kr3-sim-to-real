#include "kr3_metrics/metrics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace kr3_metrics
{

std::vector<double> rmse_per_joint(const std::vector<std::vector<double>> & sim,
                                   const std::vector<std::vector<double>> & real)
{
  if (sim.size() != real.size() || sim.empty()) {
    throw std::invalid_argument("rmse_per_joint: sample count mismatch or empty");
  }
  const std::size_t cols = sim.front().size();
  std::vector<double> acc(cols, 0.0);
  for (std::size_t i = 0; i < sim.size(); ++i) {
    if (sim[i].size() != cols || real[i].size() != cols) {
      throw std::invalid_argument("rmse_per_joint: joint count mismatch");
    }
    for (std::size_t j = 0; j < cols; ++j) {
      const double d = sim[i][j] - real[i][j];
      acc[j] += d * d;
    }
  }
  for (auto & a : acc) {
    a = std::sqrt(a / static_cast<double>(sim.size()));
  }
  return acc;
}

double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {
    throw std::invalid_argument("percentile of empty set");
  }
  std::sort(v.begin(), v.end());
  const double pos = p / 100.0 * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(pos));
  const auto hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (pos - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

std::string CycleStats::text() const
{
  char buf[256];
  std::snprintf(buf, sizeof(buf), "n=%d mean=%.3f ms p50=%.3f p99=%.3f max=%.3f >%gms=%d",
                n, mean_ms, p50_ms, p99_ms, max_ms, late_threshold_ms, late);
  return buf;
}

double CycleStats::jitter_p99_ms(double nominal_ms) const
{
  return std::abs(p99_ms - nominal_ms);
}

CycleStats cycle_stats(std::vector<int64_t> stamps_ns, double late_threshold_ms)
{
  if (stamps_ns.size() < 2) {
    throw std::invalid_argument("need at least two timestamps");
  }
  std::sort(stamps_ns.begin(), stamps_ns.end());
  std::vector<double> dt;
  dt.reserve(stamps_ns.size() - 1);
  for (std::size_t i = 1; i < stamps_ns.size(); ++i) {
    dt.push_back(static_cast<double>(stamps_ns[i] - stamps_ns[i - 1]) / 1e6);
  }
  const double mean = std::accumulate(dt.begin(), dt.end(), 0.0) / static_cast<double>(dt.size());
  const int late = static_cast<int>(std::count_if(dt.begin(), dt.end(),
                                    [&](double d) { return d > late_threshold_ms; }));
  return {static_cast<int>(dt.size()), mean, percentile(dt, 50), percentile(dt, 99),
          *std::max_element(dt.begin(), dt.end()), late, late_threshold_ms};
}

double command_to_motion_lag(const std::vector<double> & cmd, const std::vector<double> & meas,
                             double dt, double max_lag_s)
{
  if (cmd.size() != meas.size() || cmd.size() < 2 || dt <= 0) {
    throw std::invalid_argument("command_to_motion_lag: bad input");
  }
  auto centred = [](const std::vector<double> & x) {
    const double m = std::accumulate(x.begin(), x.end(), 0.0) / static_cast<double>(x.size());
    std::vector<double> c(x.size());
    std::transform(x.begin(), x.end(), c.begin(), [m](double v) { return v - m; });
    return c;
  };
  const auto c = centred(cmd);
  const auto m = centred(meas);
  const std::size_t n = c.size();
  const std::size_t max_k = std::min(static_cast<std::size_t>(max_lag_s / dt), n - 1);
  std::size_t best_k = 0;
  double best = -std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k <= max_k; ++k) {
    double dot = 0, na = 0, nb = 0;
    for (std::size_t i = 0; i + k < n; ++i) {
      dot += c[i] * m[i + k];
      na += c[i] * c[i];
      nb += m[i + k] * m[i + k];
    }
    // normalised (Pearson) correlation: an unnormalised dot product favours short lags
    const double den = std::sqrt(na * nb);
    const double v = den > 0 ? dot / den : -std::numeric_limits<double>::infinity();
    if (v > best) {
      best = v;
      best_k = k;
    }
  }
  return static_cast<double>(best_k) * dt;
}

double tcp_error_mm(const std::vector<double> & a, const std::vector<double> & b)
{
  if (a.size() != b.size()) {
    throw std::invalid_argument("tcp_error_mm: size mismatch");
  }
  double s = 0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    s += (a[i] - b[i]) * (a[i] - b[i]);
  }
  return std::sqrt(s) * 1000.0;
}

void TrackingStats::add(const std::vector<std::string> & joints, const std::vector<double> & errors,
                        const std::vector<double> & ref_velocities)
{
  bool moving = false;
  for (double v : ref_velocities) moving = moving || std::abs(v) > moving_threshold_;
  ++n_;
  if (moving) ++n_moving_;
  for (size_t i = 0; i < joints.size() && i < errors.size(); ++i) {
    const double e = std::abs(errors[i]) * 180.0 / M_PI;
    Acc & a = acc_[joints[i]];
    a.sq += e * e;
    a.max = std::max(a.max, e);
    ++a.n;
    if (moving) {
      a.sq_m += e * e;
      a.max_m = std::max(a.max_m, e);
      ++a.n_m;
    }
  }
}

std::map<std::string, double> TrackingStats::metrics() const
{
  std::map<std::string, double> m;
  if (n_ == 0) return m;
  m["tracking_samples"] = static_cast<double>(n_);
  m["tracking_samples_moving"] = static_cast<double>(n_moving_);
  for (const auto & [j, a] : acc_) {
    if (a.n) {
      m["tracking_rms_deg/" + j] = std::sqrt(a.sq / a.n);
      m["tracking_max_deg/" + j] = a.max;
    }
    if (a.n_m) {
      m["tracking_rms_moving_deg/" + j] = std::sqrt(a.sq_m / a.n_m);
      m["tracking_max_moving_deg/" + j] = a.max_m;
    }
  }
  return m;
}

LagFit fit_velocity_lag(const std::vector<double> & e, const std::vector<double> & v, double v_min)
{
  if (e.size() != v.size()) throw std::invalid_argument("fit_velocity_lag: size mismatch");
  LagFit f;
  double sev = 0.0, svv = 0.0, se = 0.0, see = 0.0;
  for (size_t i = 0; i < e.size(); ++i) {
    if (!std::isfinite(e[i]) || !std::isfinite(v[i]) || std::abs(v[i]) < v_min) continue;
    ++f.n;
    sev += e[i] * v[i];
    svv += v[i] * v[i];
    se += e[i];
    see += e[i] * e[i];
    if (std::abs(e[i]) > f.max_abs) {
      f.max_abs = std::abs(e[i]);
      f.v_at_max = v[i];
    }
  }
  if (f.n == 0 || svv <= 0.0) return f;
  f.tau_s = sev / svv;
  f.rms = std::sqrt(see / static_cast<double>(f.n));
  double ss_res = 0.0;
  for (size_t i = 0; i < e.size(); ++i) {
    if (!std::isfinite(e[i]) || !std::isfinite(v[i]) || std::abs(v[i]) < v_min) continue;
    const double r = e[i] - f.tau_s * v[i];
    ss_res += r * r;
    if (std::abs(e[i]) >= 0.99 * f.max_abs) ++f.near_max;
  }
  const double mean = se / static_cast<double>(f.n);
  const double ss_tot = see - static_cast<double>(f.n) * mean * mean;
  f.r2 = ss_tot > 0.0 ? 1.0 - ss_res / ss_tot : 0.0;
  return f;
}

StopStats analyze_stop(const std::vector<double> & t, const std::vector<double> & q, double t0,
                       double v_rest, double hold_s)
{
  if (t.size() != q.size() || t.size() < 3) throw std::invalid_argument("analyze_stop: need >= 3 samples");
  StopStats s;
  // first sample at or after t0
  size_t i0 = 0;
  while (i0 < t.size() && t[i0] < t0) ++i0;
  if (i0 == 0 || i0 >= t.size() - 1) throw std::invalid_argument("analyze_stop: t0 outside the samples");
  auto vel = [&](size_t i) {  // central difference where possible
    const size_t a = i > 0 ? i - 1 : i, b = i + 1 < t.size() ? i + 1 : i;
    const double dt = t[b] - t[a];
    return dt > 0.0 ? (q[b] - q[a]) / dt : 0.0;
  };
  // speed at the request: from the last two samples before it. A central difference at i0 spans
  // the stop itself when the arm halts within one sample (L1: 0.5 rad/s to rest in 4 ms) and
  // reported half the speed (0.267 instead of 0.5 rad/s).
  // Least-squares slope over the last (up to) 5 samples before it (20 ms at 4 ms): the stamps are
  // packet arrival times with ~0.5 ms jitter, which made one 4 ms difference +-12 % noisy (#29);
  // exact for constant speed.
  if (i0 >= 2) {
    const size_t a = i0 >= 5 ? i0 - 5 : 0;
    const double n = static_cast<double>(i0 - a);
    double st = 0.0, sq = 0.0, stt = 0.0, stq = 0.0;
    for (size_t k = a; k < i0; ++k) {
      const double tk = t[k] - t[a];  // shifted for conditioning
      st += tk; sq += q[k]; stt += tk * tk; stq += tk * q[k];
    }
    const double den = n * stt - st * st;
    s.v_at_request = den > 0.0 ? std::abs((n * stq - st * sq) / den) : std::abs(vel(i0));
  } else {
    s.v_at_request = std::abs(vel(i0));
  }
  // q at t0 by linear interpolation between i0-1 and i0
  const double w = (t0 - t[i0 - 1]) / (t[i0] - t[i0 - 1]);
  const double q0 = q[i0 - 1] + w * (q[i0] - q[i0 - 1]);
  for (size_t i = i0; i < t.size(); ++i) {
    // rest window: every sample in [t_i, t_i + hold_s] slower than v_rest
    size_t j = i;
    bool rest = true;
    while (j < t.size() && t[j] <= t[i] + hold_s) {
      if (std::abs(vel(j)) >= v_rest) { rest = false; break; }
      ++j;
    }
    if (!rest || t.back() < t[i] + hold_s) continue;
    s.stopped = true;
    s.stop_time_s = t[i] - t0;
    s.stop_distance = std::abs(q[i] - q0);
    for (size_t k = i; k < t.size(); ++k) s.drift = std::max(s.drift, std::abs(q[k] - q[i]));
    break;
  }
  return s;
}

}  // namespace kr3_metrics
