// Integration-test harness for kr3_apps: starts `ros2 launch kr3_apps <file> run_app:=false ...`
// as its own process group and gives the test a spinning node to drive the app in-process.
#pragma once

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

extern char ** environ;

namespace kr3_apps_test
{
using namespace std::chrono_literals;

inline std::string log_dir()
{
  const char * d = std::getenv("KR3_TEST_LOG_DIR");
  std::string dir = d ? d : "/tmp";
  std::filesystem::create_directories(dir);
  return dir;
}

class LaunchedApp
{
public:
  LaunchedApp(const std::string & launch_file, const std::vector<std::string> & args, const std::string & name)
  {
    std::string cmd = "exec ros2 launch kr3_apps " + launch_file + " run_app:=false";
    for (const auto & a : args) cmd += " " + a;
    log_ = log_dir() + "/" + name + ".launch.log";
    cmd += " > " + log_ + " 2>&1";
    // run the stack from the log directory: core dumps of crashing stack nodes land next to the
    // launch log instead of the test's working directory
    cmd = "cd '" + log_dir() + "' && " + cmd;
    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    std::vector<char *> argv = {const_cast<char *>("/bin/bash"), const_cast<char *>("-c"),
                                const_cast<char *>(cmd.c_str()), nullptr};
    if (posix_spawn(&pid_, "/bin/bash", nullptr, &attr, argv.data(), environ) != 0) pid_ = -1;
    posix_spawnattr_destroy(&attr);
  }
  ~LaunchedApp()
  {
    if (pid_ <= 0) return;
    kill(-pid_, SIGINT);
    for (int i = 0; i < 200; ++i) {
      if (waitpid(pid_, nullptr, WNOHANG) == pid_) return;
      std::this_thread::sleep_for(100ms);
    }
    kill(-pid_, SIGKILL);
    waitpid(pid_, nullptr, 0);
  }
  const std::string & log() const { return log_; }

private:
  pid_t pid_{-1};
  std::string log_;
};

class SpinningNode
{
public:
  explicit SpinningNode(const std::string & name)
  : node(std::make_shared<rclcpp::Node>(name)),
    exec_(std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4))
  {
    exec_->add_node(node);
    spin_ = std::thread([this] {exec_->spin();});
  }
  // Stop spinning BEFORE destroying objects whose callbacks run on this executor
  // (recorders, motion clients); otherwise a callback can run on a freed object.
  void stop()
  {
    exec_->cancel();
    if (spin_.joinable()) spin_.join();
  }
  ~SpinningNode() { stop(); }
  rclcpp::Node::SharedPtr node;

private:
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> exec_;
  std::thread spin_;
};

inline bool wait_for(const std::function<bool()> & pred, double timeout_s)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < end) {
    try {
      if (pred()) return true;
    } catch (...) {
    }
    std::this_thread::sleep_for(100ms);
  }
  return false;
}

}  // namespace kr3_apps_test
