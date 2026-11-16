// Compact SHA-256 (FIPS 180-4) so config hashing needs no extra dependency.
#pragma once
#include <cstdint>
#include <string>

namespace kr3_metrics::detail
{
class Sha256
{
public:
  Sha256();
  void update(const uint8_t * data, std::size_t len);
  void update(const std::string & s) { update(reinterpret_cast<const uint8_t *>(s.data()), s.size()); }
  std::string hex();

private:
  void block(const uint8_t * p);
  uint32_t h_[8];
  uint8_t buf_[64];
  std::size_t buf_len_ = 0;
  uint64_t total_ = 0;
};
}  // namespace kr3_metrics::detail
