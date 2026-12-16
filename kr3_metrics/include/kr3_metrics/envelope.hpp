// Joint envelope of a run: how far each axis moves, so the RSI correction envelope (AXISCORR)
// and the KRL start pose of an application can be chosen from data (L3, stage 3).
#pragma once

#include <string>
#include <vector>

namespace kr3_metrics
{

struct JointEnvelope
{
  std::string joint;
  double start = 0.0;      ///< first sample [rad]
  double min = 0.0;        ///< [rad]
  double max = 0.0;        ///< [rad]
  double from_start = 0.0; ///< max |q - start| [rad]: envelope needed if RSI starts at `start`
  double half_span = 0.0;  ///< (max - min) / 2 [rad]: envelope needed from the best start pose
  double mid = 0.0;        ///< (max + min) / 2 [rad]: that best start pose
};

/// Accumulates joint positions sample by sample (joint order may differ between samples).
class EnvelopeAccumulator
{
public:
  void add(const std::vector<std::string> & names, const std::vector<double> & positions);
  /// One entry per joint, in first-seen order. Empty if nothing was added.
  std::vector<JointEnvelope> result() const;

private:
  std::vector<JointEnvelope> joints_;
};

}  // namespace kr3_metrics
