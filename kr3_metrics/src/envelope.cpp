#include "kr3_metrics/envelope.hpp"

#include <algorithm>
#include <cmath>

namespace kr3_metrics
{

void EnvelopeAccumulator::add(const std::vector<std::string> & names,
                              const std::vector<double> & positions)
{
  const size_t n = std::min(names.size(), positions.size());
  for (size_t i = 0; i < n; ++i) {
    const double q = positions[i];
    if (!std::isfinite(q)) continue;
    auto it = std::find_if(joints_.begin(), joints_.end(),
                           [&](const JointEnvelope & j) { return j.joint == names[i]; });
    if (it == joints_.end()) {
      JointEnvelope j;
      j.joint = names[i];
      j.start = j.min = j.max = q;
      joints_.push_back(j);
      continue;
    }
    it->min = std::min(it->min, q);
    it->max = std::max(it->max, q);
    it->from_start = std::max(it->from_start, std::fabs(q - it->start));
  }
}

std::vector<JointEnvelope> EnvelopeAccumulator::result() const
{
  std::vector<JointEnvelope> out = joints_;
  for (auto & j : out) {
    j.half_span = 0.5 * (j.max - j.min);
    j.mid = 0.5 * (j.max + j.min);
  }
  return out;
}

}  // namespace kr3_metrics
