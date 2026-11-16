// Cycle/jitter statistics of a topic in a rosbag2 recording (P3 latency report).
//   jitter_from_bag <bag> [--topic /joint_states] [--header] [--late-ms 6]
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include "kr3_metrics/bag_tools.hpp"
#include "kr3_metrics/metrics.hpp"

int main(int argc, char ** argv)
{
  std::string bag, topic = "/joint_states";
  bool header = false;
  double late_ms = 6.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--topic" && i + 1 < argc) {
      topic = argv[++i];
    } else if (a == "--header") {
      header = true;
    } else if (a == "--late-ms" && i + 1 < argc) {
      late_ms = std::stod(argv[++i]);
    } else if (a == "-h" || a == "--help") {
      std::printf("usage: jitter_from_bag <bag> [--topic T] [--header] [--late-ms MS]\n");
      return 0;
    } else if (!a.empty() && a[0] != '-' && bag.empty()) {
      bag = a;
    } else {
      std::fprintf(stderr, "unknown argument '%s'\n", a.c_str());
      return 2;
    }
  }
  if (bag.empty()) {
    std::fprintf(stderr, "usage: jitter_from_bag <bag> [--topic T] [--header] [--late-ms MS]\n");
    return 2;
  }
  try {
    const auto s = kr3_metrics::cycle_stats(kr3_metrics::topic_stamps(bag, topic, header), late_ms);
    std::printf("%s\n", s.text().c_str());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  return 0;
}
