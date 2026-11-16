// L2 protocol loop without ROS: this test is the RSI client, kr3_rsi_sim is the KR C4.
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "kr3_rsi/rsi_protocol.h"

extern char ** environ;

namespace
{
class Client
{
public:
  Client()
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = 0;  // ephemeral
    bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof(a));
    socklen_t len = sizeof(a);
    getsockname(fd_, reinterpret_cast<sockaddr *>(&a), &len);
    port_ = ntohs(a.sin_port);
  }
  ~Client() { close(fd_); }
  int port() const { return port_; }

  // Wait for one state packet; returns false on timeout.
  bool recv_state(rsi_state_t * s, int timeout_ms)
  {
    pollfd p{fd_, POLLIN, 0};
    if (poll(&p, 1, timeout_ms) <= 0) return false;
    char buf[RSI_MAX_PACKET + 1];
    socklen_t len = sizeof(peer_);
    const ssize_t n = recvfrom(fd_, buf, RSI_MAX_PACKET, 0, reinterpret_cast<sockaddr *>(&peer_), &len);
    return n > 0 && rsi_parse_state(buf, static_cast<size_t>(n), s) == RSI_OK;
  }

  void reply(const double ak[6], uint64_t ipoc)
  {
    rsi_command_t c{};
    for (int i = 0; i < 6; ++i) c.ak[i] = ak[i];
    c.ipoc = ipoc;
    char buf[RSI_MAX_PACKET + 1];
    const int n = rsi_build_command(buf, sizeof(buf), "ImFree", &c);
    sendto(fd_, buf, static_cast<size_t>(n), 0, reinterpret_cast<sockaddr *>(&peer_), sizeof(peer_));
  }

private:
  int fd_{-1};
  int port_{0};
  sockaddr_in peer_{};
};

pid_t spawn_sim(const std::vector<std::string> & args)
{
  const char * exe = std::getenv("KR3_RSI_SIM");
  std::vector<std::string> all = {exe ? exe : "kr3_rsi_sim"};
  all.insert(all.end(), args.begin(), args.end());
  std::vector<char *> argv;
  for (auto & a : all) argv.push_back(const_cast<char *>(a.c_str()));
  argv.push_back(nullptr);
  pid_t pid = -1;
  posix_spawn(&pid, argv[0], nullptr, nullptr, argv.data(), environ);
  return pid;
}

int wait_exit(pid_t pid, int timeout_ms)
{
  for (int t = 0; t < timeout_ms; t += 10) {
    int st = 0;
    if (waitpid(pid, &st, WNOHANG) == pid) return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
    usleep(10000);
  }
  kill(pid, SIGKILL);
  waitpid(pid, nullptr, 0);
  return -2;
}

std::string read_file(const std::string & path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}
}  // namespace

TEST(RsiSimLoop, FollowsCorrectionAndKeeps4msCycle)
{
  Client cl;
  const std::string stats = "/tmp/kr3_rsi_sim_loop_" + std::to_string(getpid()) + ".txt";
  const pid_t sim = spawn_sim({"--client-ip", "127.0.0.1", "--client-port", std::to_string(cl.port()),
                               "--stats", stats});
  ASSERT_GT(sim, 0);
  rsi_state_t s;
  ASSERT_TRUE(cl.recv_state(&s, 2000)) << "no RSI packet from the simulator";
  const double a1_start = s.aipos[0];
  EXPECT_DOUBLE_EQ(s.aipos[1], -90.0);  // default --init matches the platform's home pose
  double ak[6] = {5.0, 0, 0, 0, 0, 0};  // +5 deg on A1, absolute w.r.t. RSI start
  uint64_t prev_ipoc = 0;
  int ipoc_steps_wrong = 0;
  const auto t0 = std::chrono::steady_clock::now();
  int packets = 0;
  while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(800)) {
    cl.reply(ak, s.ipoc);
    ASSERT_TRUE(cl.recv_state(&s, 100));
    if (prev_ipoc && s.ipoc != prev_ipoc + 4) ipoc_steps_wrong++;
    prev_ipoc = s.ipoc;
    packets++;
  }
  EXPECT_NEAR(s.aipos[0], a1_start + 5.0, 1e-3);
  EXPECT_EQ(ipoc_steps_wrong, 0) << "IPOC must advance by the 4 ms cycle";
  EXPECT_NEAR(packets, 200, 20) << "expected ~250 packets/s";
  kill(sim, SIGINT);
  EXPECT_EQ(wait_exit(sim, 3000), 0);
  const std::string st = read_file(stats);
  EXPECT_NE(st.find("stop_reason: signal"), std::string::npos) << st;
  EXPECT_NE(st.find("reply_latency_us"), std::string::npos);
  std::remove(stats.c_str());
}

TEST(RsiSimLoop, SpeedLimitAndAxisRangeAreEnforced)
{
  Client cl;
  const pid_t sim = spawn_sim({"--client-ip", "127.0.0.1", "--client-port", std::to_string(cl.port())});
  rsi_state_t s;
  ASSERT_TRUE(cl.recv_state(&s, 2000));
  double ak[6] = {0, 500.0, 0, 0, 0, 0};  // A2 far beyond +50 deg
  cl.reply(ak, s.ipoc);
  ASSERT_TRUE(cl.recv_state(&s, 100));
  // one cycle: at most 529 deg/s * 4 ms = 2.116 deg
  EXPECT_LE(s.aipos[1] - (-90.0), 2.2);
  for (int i = 0; i < 150; ++i) {
    cl.reply(ak, s.ipoc);
    ASSERT_TRUE(cl.recv_state(&s, 100));
  }
  EXPECT_LE(s.aipos[1], 50.0 + 1e-9) << "A2 upper limit +50 deg";
  kill(sim, SIGINT);
  wait_exit(sim, 3000);
}

TEST(RsiSimLoop, FirstOrderLagAndDelay)
{
  Client cl;
  const pid_t sim = spawn_sim({"--client-ip", "127.0.0.1", "--client-port", std::to_string(cl.port()),
                               "--lag-ms", "40", "--delay-cycles", "3"});
  rsi_state_t s;
  ASSERT_TRUE(cl.recv_state(&s, 2000));
  const double a1_0 = s.aipos[0];
  double ak[6] = {1.0, 0, 0, 0, 0, 0};
  std::vector<double> a1;
  for (int i = 0; i < 60; ++i) {
    cl.reply(ak, s.ipoc);
    ASSERT_TRUE(cl.recv_state(&s, 100));
    a1.push_back(s.aipos[0] - a1_0);
  }
  EXPECT_NEAR(a1[1], 0.0, 1e-9) << "pure delay: no motion in the first cycles";
  EXPECT_GT(a1[10], 0.3);
  EXPECT_LT(a1[10], 0.95) << "first-order lag: not there yet";
  EXPECT_NEAR(a1.back(), 1.0, 0.01);
  kill(sim, SIGINT);
  wait_exit(sim, 3000);
}

TEST(RsiSimLoop, StopsAfterMissingReplies)
{
  Client cl;
  const std::string stats = "/tmp/kr3_rsi_sim_timeout_" + std::to_string(getpid()) + ".txt";
  const pid_t sim = spawn_sim({"--client-ip", "127.0.0.1", "--client-port", std::to_string(cl.port()),
                               "--max-late", "10", "--stats", stats});
  rsi_state_t s;
  ASSERT_TRUE(cl.recv_state(&s, 2000));
  double ak[6] = {0, 0, 0, 0, 0, 0};
  for (int i = 0; i < 20; ++i) {
    cl.reply(ak, s.ipoc);
    ASSERT_TRUE(cl.recv_state(&s, 100));
  }
  // client goes silent -> controller stops RSI after 10 late cycles
  EXPECT_EQ(wait_exit(sim, 3000), 3);
  const std::string st = read_file(stats);
  EXPECT_NE(st.find("RSI timeout"), std::string::npos) << st;
  std::remove(stats.c_str());
}

TEST(RsiSimLoop, WrongIpocCountsAsLate)
{
  Client cl;
  const pid_t sim = spawn_sim({"--client-ip", "127.0.0.1", "--client-port", std::to_string(cl.port()),
                               "--max-late", "5"});
  rsi_state_t s;
  ASSERT_TRUE(cl.recv_state(&s, 2000));
  double ak[6] = {0, 0, 0, 0, 0, 0};
  cl.reply(ak, s.ipoc);
  for (int i = 0; i < 10 && cl.recv_state(&s, 100); ++i) {
    cl.reply(ak, s.ipoc - 4);  // echo the previous cycle: stale answer
  }
  EXPECT_EQ(wait_exit(sim, 3000), 3);
}

TEST(RsiSimLoop, RejectsBadArguments)
{
  EXPECT_EQ(wait_exit(spawn_sim({"--cycle-ms", "5"}), 2000), 2);
  EXPECT_EQ(wait_exit(spawn_sim({"--init", "0,0,0"}), 2000), 2);
  EXPECT_EQ(wait_exit(spawn_sim({"--init", "0,60,0,0,0,0"}), 2000), 2);  // A2 > +50
  EXPECT_EQ(wait_exit(spawn_sim({"--bogus"}), 2000), 2);
}
