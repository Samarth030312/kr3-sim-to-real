#include "kr3_metrics/bag_tools.hpp"

#include <cstring>
#include <filesystem>
#include <stdexcept>

#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

namespace fs = std::filesystem;

namespace kr3_metrics
{

std::string detect_storage(const std::string & uri)
{
  if (fs::is_directory(uri)) {
    for (const auto & e : fs::directory_iterator(uri)) {
      if (e.path().extension() == ".mcap") {
        return "mcap";
      }
    }
    return "sqlite3";
  }
  return fs::path(uri).extension() == ".mcap" ? "mcap" : "sqlite3";
}

std::vector<int64_t> topic_stamps(const std::string & uri, const std::string & topic, bool use_header)
{
  rosbag2_storage::StorageOptions so;
  so.uri = uri;
  so.storage_id = detect_storage(uri);
  rosbag2_cpp::ConverterOptions co{"", ""};
  rosbag2_cpp::Reader reader;
  reader.open(so, co);
  bool found = false;
  std::string names;
  for (const auto & t : reader.get_all_topics_and_types()) {
    found |= t.name == topic;
    names += t.name + " ";
  }
  if (!found) {
    throw std::runtime_error("topic " + topic + " not in bag (has: " + names + ")");
  }
  std::vector<int64_t> out;
  while (reader.has_next()) {
    auto msg = reader.read_next();
    if (msg->topic_name != topic) {
      continue;
    }
    if (!use_header) {
      out.push_back(msg->time_stamp);
      continue;
    }
    // CDR: 4-byte encapsulation header, then Header.stamp {int32 sec, uint32 nanosec}
    const auto & buf = msg->serialized_data;
    if (buf->buffer_length < 12) {
      throw std::runtime_error("message too short for a header stamp");
    }
    int32_t sec;
    uint32_t nsec;
    std::memcpy(&sec, buf->buffer + 4, 4);
    std::memcpy(&nsec, buf->buffer + 8, 4);
    out.push_back(static_cast<int64_t>(sec) * 1000000000LL + nsec);
  }
  return out;
}

}  // namespace kr3_metrics
