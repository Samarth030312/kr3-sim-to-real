// Read rosbag2 recordings (mcap or sqlite3, auto-detected) for jitter reports (P3).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace kr3_metrics
{

/// "mcap" if the bag directory (or file) contains .mcap files, else "sqlite3".
std::string detect_storage(const std::string & uri);

/// Timestamps [ns] of every message on `topic`. With use_header, reads the std_msgs/Header
/// stamp that is the first field of the message (CDR) instead of the receive time.
/// Throws std::runtime_error if the topic is not in the bag.
std::vector<int64_t> topic_stamps(const std::string & uri, const std::string & topic = "/joint_states",
                                  bool use_header = false);

}  // namespace kr3_metrics
