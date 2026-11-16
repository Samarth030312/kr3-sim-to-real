// kuka_cli: one entry point for the lab.
//   kuka_cli check                        # KLI network health check (read-only)
//   kuka_cli sim [--mode mock] [--max-speed 0.1] [--rviz] [--teleop]
//   kuka_cli record [--tag run] [--out runs]   # rosbag2 of the topics every run must keep
//   kuka_cli jitter <bag> [--topic T]     # cycle statistics of a recording
//   kuka_cli fk <poses.csv>               # Phase 1 FK validation
//   kuka_cli status                       # current cell supervisor status
//   kuka_cli arm|disarm|ack --reason "..."    # supervisor mode requests
#include <cstdio>
#include <ctime>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "proc.hpp"

namespace
{
const std::vector<std::string> kRecordTopics{
  "/joint_states", "/real/joint_states", "/cell/status", "/tf", "/tf_static",
  "/joint_trajectory_controller/controller_state", "/twin/rmse_deg"};

int usage(int rc)
{
  std::fprintf(rc ? stderr : stdout,
               "usage: kuka_cli {check|sim|record|jitter|fk|status|arm|disarm|ack} [options]\n"
               "  sim [--mode mock|gz|rsisim|real] [--max-speed S] [--rviz] [--teleop]\n"
               "  record [--tag T] [--out DIR]   jitter <bag> [--topic T]   fk <csv>\n"
               "  arm|disarm|ack --reason \"...\"  (reason is mandatory)\n");
  return rc;
}

std::string storage_id()
{
  int rc = 0;
  kr3_tools::capture("ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1", &rc);
  return rc == 0 ? "mcap" : "sqlite3";
}

std::string yaml_quote(const std::string & s)
{
  std::string o = "'";
  for (char c : s) { o += (c == '\'') ? std::string("''") : std::string(1, c); }
  return o + "'";
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) { return usage(2); }
  const std::string cmd = argv[1];
  std::vector<std::string> positional;
  std::map<std::string, std::string> opt;
  std::set<std::string> flags;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--rviz" || a == "--teleop") {
      flags.insert(a);
    } else if (a.rfind("--", 0) == 0) {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "option %s needs a value\n", a.c_str());
        return usage(2);
      }
      opt[a] = argv[++i];
    } else {
      positional.push_back(a);
    }
  }
  auto get = [&](const std::string & k, const std::string & d) { return opt.count(k) ? opt[k] : d; };

  if (cmd == "-h" || cmd == "--help") { return usage(0); }
  if (cmd == "check") { return kr3_tools::run({"ros2", "run", "kr3_tools", "kuka_net_check"}); }
  if (cmd == "sim") {
    const std::string mode = get("--mode", "mock");
    if (mode != "mock" && mode != "gz" && mode != "rsisim" && mode != "real") {
      std::fprintf(stderr, "invalid --mode '%s'\n", mode.c_str());
      return usage(2);
    }
    return kr3_tools::run({"ros2", "launch", "kr3_bringup", "cell.launch.xml", "mode:=" + mode,
                           "max_speed:=" + get("--max-speed", "0.1"),
                           std::string("rviz:=") + (flags.count("--rviz") ? "true" : "false"),
                           std::string("teleop:=") + (flags.count("--teleop") ? "true" : "false")});
  }
  if (cmd == "record") {
    char stamp[32];
    const std::time_t t = std::time(nullptr);
    std::tm tm_local{};
    localtime_r(&t, &tm_local);  // reentrant (localtime shares a static buffer)
    std::strftime(stamp, sizeof(stamp), "%Y-%m-%d-%H%M", &tm_local);
    std::vector<std::string> a{"ros2", "bag", "record", "-s", storage_id(), "-o",
                               get("--out", "runs") + "/" + stamp + "_" + get("--tag", "run")};
    a.insert(a.end(), kRecordTopics.begin(), kRecordTopics.end());
    return kr3_tools::run(a);
  }
  if (cmd == "jitter") {
    if (positional.size() != 1) { return usage(2); }
    return kr3_tools::run({"ros2", "run", "kr3_metrics", "jitter_from_bag", positional[0],
                           "--topic", get("--topic", "/joint_states")});
  }
  if (cmd == "fk") {
    if (positional.size() != 1) { return usage(2); }
    return kr3_tools::run({"ros2", "run", "kr3_tools", "fk_validate", positional[0]});
  }
  if (cmd == "status") {
    return kr3_tools::run({"ros2", "topic", "echo", "--once", "/cell/status"});
  }
  if (cmd == "arm" || cmd == "disarm" || cmd == "ack") {
    if (!opt.count("--reason") || opt["--reason"].empty()) {
      std::fprintf(stderr, "--reason is mandatory for %s\n", cmd.c_str());
      return usage(2);
    }
    const std::string target = (cmd == "arm") ? "ARMED" : "SHADOW";
    return kr3_tools::run({"ros2", "service", "call", "/cell/request_mode",
                           "kr3_interfaces/srv/RequestMode",
                           "{target: '" + target + "', reason: " + yaml_quote(opt["--reason"]) + "}"});
  }
  std::fprintf(stderr, "unknown command '%s'\n", cmd.c_str());
  return usage(2);
}
