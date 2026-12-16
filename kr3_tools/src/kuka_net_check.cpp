// kuka_net_check - C++ twin of Test-KukaConnection. Exit 0 = PASS, 1 = FAIL.
// Read-only: no robot motion, no configuration change.
// Env overrides: KUKA_IF, KUKA_PC_IP, KUKA_KRC_IP, KUKA_KRC_MAC, KUKA_RSI_PORT.
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <string>

#include "proc.hpp"

namespace
{
int g_rc = 0;
std::string env(const char * k, const char * dflt)
{
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * v = std::getenv(k);
  return (v && *v) ? v : dflt;
}
void pass(const std::string & m) { std::printf("  \033[32mPASS\033[0m %s\n", m.c_str()); }
void fail(const std::string & m) { std::printf("  \033[31mFAIL\033[0m %s\n", m.c_str()); g_rc = 1; }
void warn(const std::string & m) { std::printf("  \033[33mWARN\033[0m %s\n", m.c_str()); }
bool contains(const std::string & h, const std::string & n) { return h.find(n) != std::string::npos; }
std::string lower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}
bool safe(const std::string & s)
{
  return std::all_of(s.begin(), s.end(), [](unsigned char c) {
    return std::isalnum(c) || c == '.' || c == ':' || c == '-' || c == '_';
  });
}
}  // namespace

int main()
{
  const std::string iface = env("KUKA_IF", "enp7s0");  // dev PC Ethernet port (profile kuka-kli, ~/pc-setup/kuka-network.sh)
  const std::string pc = env("KUKA_PC_IP", "172.31.1.101");
  const std::string krc = env("KUKA_KRC_IP", "172.31.1.147");
  const std::string mac = env("KUKA_KRC_MAC", "");  // empty: report the MAC found; set it to pin the controller
  const std::string port = env("KUKA_RSI_PORT", "59152");
  for (const auto & v : {iface, pc, krc, mac, port}) {
    if (!safe(v)) {
      std::fprintf(stderr, "refusing unsafe value '%s'\n", v.c_str());
      return 1;
    }
  }
  char ts[64];
  const std::time_t t = std::time(nullptr);
  std::tm tm_local{};
  localtime_r(&t, &tm_local);  // reentrant (localtime shares a static buffer)
  std::strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%S%z", &tm_local);
  std::printf("== KUKA KLI check %s (if=%s pc=%s krc=%s) ==\n", ts, iface.c_str(), pc.c_str(), krc.c_str());

  std::string state;
  std::ifstream("/sys/class/net/" + iface + "/operstate") >> state;
  state == "up" ? pass("link up (" + iface + ")") : fail("link down / no interface " + iface);

  // Without ip/ping every capture() is empty and the checks below would report nonsense (the
  // "no default route" check even PASSED on empty output, #31): stop before the checks that need them.
  for (const char * tool : {"ip", "ping"}) {
    int tool_rc = 0;
    kr3_tools::capture(std::string("command -v ") + tool + " 2>/dev/null", &tool_rc);
    if (tool_rc != 0) {
      fail(std::string("tool missing: ") + tool + " (install iproute2 / iputils-ping, or run on the host)");
      return 1;
    }
  }

  contains(kr3_tools::capture("ip -4 addr show " + iface + " 2>/dev/null"), pc + "/16")
    ? pass("address " + pc + "/16") : fail("address " + pc + "/16 missing on " + iface);
  contains(kr3_tools::capture("ip route get " + krc + " 2>/dev/null"), "dev " + iface + " src " + pc)
    ? pass("route to " + krc + " via " + iface) : fail("wrong route to " + krc);

  bool default_on_robot = false;
  const std::string routes = kr3_tools::capture("ip route 2>/dev/null");
  for (std::size_t pos = 0, nl; pos < routes.size(); pos = nl + 1) {
    nl = routes.find('\n', pos);
    if (nl == std::string::npos) { nl = routes.size(); }
    const std::string line = routes.substr(pos, nl - pos);
    default_on_robot |= contains(line, "default") && contains(line, iface);
  }
  default_on_robot ? fail("default route on robot NIC!") : pass("no default route on robot NIC");

  int rc = 0;
  const std::string ping = kr3_tools::capture("ping -c 5 -i 0.2 -W 1 -I " + pc + " " + krc + " 2>&1", &rc);
  if (rc == 0) {
    std::string last, line;
    for (char c : ping) {
      if (c == '\n') { if (!line.empty()) { last = line; } line.clear(); } else { line += c; }
    }
    if (!line.empty()) { last = line; }
    pass("ping: " + last);
  } else {
    fail("ping " + krc);
  }
  const std::string neigh = lower(kr3_tools::capture("ip neigh show " + krc + " 2>/dev/null"));
  const auto at = neigh.find("lladdr ");
  const std::string found = at == std::string::npos ? "" : neigh.substr(at + 7, 17);
  if (found.empty()) {
    fail("no ARP entry for " + krc);
  } else if (mac.empty()) {
    pass("ARP: controller MAC " + found + " (set KUKA_KRC_MAC to pin it)");
  } else {
    found == lower(mac) ? pass("ARP MAC matches controller (" + found + ")")
                        : fail("ARP MAC " + found + ", expected " + mac);
  }

  int ufw_rc = -1;
  kr3_tools::capture("command -v ufw 2>/dev/null", &ufw_rc);  // popen, not std::system
  if (ufw_rc == 0) {
    const std::string ufw = kr3_tools::capture("ufw status 2>/dev/null");
    if (contains(ufw, "Status: active")) {
      contains(ufw, port + "/udp") ? pass("ufw allows RSI UDP " + port)
                                   : warn("ufw active but no rule for UDP " + port);
    }
  }
  return g_rc;
}
