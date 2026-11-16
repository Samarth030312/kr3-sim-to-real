// Twin-tracking and timing metrics (roadmap Ch. 9 table).
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace kr3_metrics
{

/// RMS of (sim - real) per column; inputs are samples x joints (row-major vectors of rows).
/// Throws std::invalid_argument on shape mismatch.
std::vector<double> rmse_per_joint(const std::vector<std::vector<double>> & sim,
                                   const std::vector<std::vector<double>> & real);

struct CycleStats
{
  int n;
  double mean_ms, p50_ms, p99_ms, max_ms;
  int late;                  // periods above late_threshold_ms
  double late_threshold_ms;
  std::string text() const;
  double jitter_p99_ms(double nominal_ms = 4.0) const;
};

/// Statistics of the period between consecutive timestamps [ns] (sorted internally).
/// Receive-time jitter is an upper bound; driver-side IPOC timing is better if exposed.
CycleStats cycle_stats(std::vector<int64_t> stamps_ns, double late_threshold_ms = 6.0);

/// Delay [s] that best aligns measured to commanded signal (normalised cross-correlation).
double command_to_motion_lag(const std::vector<double> & cmd, const std::vector<double> & meas,
                             double dt, double max_lag_s = 0.5);

double tcp_error_mm(const std::vector<double> & fk_xyz, const std::vector<double> & target_xyz);

/// Linear-interpolated percentile (numpy default), p in [0, 100].
double percentile(std::vector<double> v, double p);

/// Joint tracking error of a trajectory controller (reference - feedback), per joint:
/// RMS and max over all samples and over the samples where the reference moves. This is the
/// level-to-level correlation metric (L0 mock ~0, L1 physics, L2 protocol, L3 real arm).
class TrackingStats
{
public:
  explicit TrackingStats(double moving_threshold = 1e-3) : moving_threshold_(moving_threshold) {}
  /// errors [rad] and reference velocities [rad/s] in the order of `joints`.
  void add(const std::vector<std::string> & joints, const std::vector<double> & errors,
           const std::vector<double> & ref_velocities);
  size_t samples() const { return n_; }
  size_t moving_samples() const { return n_moving_; }
  /// tracking_rms_deg/<joint>, tracking_max_deg/<joint>, tracking_rms_moving_deg/<joint>,
  /// tracking_max_moving_deg/<joint>, tracking_samples, tracking_samples_moving.
  std::map<std::string, double> metrics() const;

private:
  struct Acc { double sq{0}, max{0}, sq_m{0}, max_m{0}; size_t n{0}, n_m{0}; };
  double moving_threshold_;
  std::map<std::string, Acc> acc_;
  size_t n_{0}, n_moving_{0};
};

/// Velocity-proportional tracking lag: least-squares fit e = tau * v over the samples with
/// |v| >= v_min (e: position error reference - feedback, v: reference velocity). A position
/// servo with proportional gain K follows a ramp with e = v / K, so tau = 1 / K; r2 near 1 means
/// the error is explained by that lag alone. Also reports RMS and peak |e| of those samples and
/// how many sit within 1 % of the peak (many = a clamp, not a transient).
struct LagFit
{
  size_t n{0};            // samples used (|v| >= v_min)
  double tau_s{0.0};      // fitted lag [s]
  double r2{0.0};         // coefficient of determination of the fit
  double rms{0.0};        // RMS |e| over the samples used
  double max_abs{0.0};    // peak |e| over the samples used
  double v_at_max{0.0};   // reference velocity at that peak
  size_t near_max{0};     // samples with |e| >= 0.99 * max_abs
};
LagFit fit_velocity_lag(const std::vector<double> & e, const std::vector<double> & v, double v_min);

/// How a joint comes to rest after a stop request at t0 (fault-injection campaigns).
/// Velocity is taken from finite differences of the positions (same on every level).
struct StopStats
{
  bool stopped{false};      // came to rest (|v| < v_rest for hold_s) before the samples end
  double v_at_request{0.0}; // |velocity| at t0 [rad/s]
  double stop_time_s{0.0};  // t0 -> start of the rest window
  double stop_distance{0.0};// |q(rest) - q(t0)| [rad]
  double drift{0.0};        // max |q - q(rest)| after coming to rest [rad]
};
/// t [s] ascending, q [rad]; t0 inside the samples. v_rest default 0.01 rad/s, hold 0.3 s.
StopStats analyze_stop(const std::vector<double> & t, const std::vector<double> & q, double t0,
                       double v_rest = 0.01, double hold_s = 0.3);

}  // namespace kr3_metrics
