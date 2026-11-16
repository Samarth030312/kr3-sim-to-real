// C++ integration-test harness: starts the real launch file as a child process group and gives
// tests a probe node (cell status, joint states, supervisor requests, controller switching).
#pragma once

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "kr3_interfaces/msg/cell_status.hpp"
#include "kr3_interfaces/srv/request_mode.hpp"

extern char ** environ;

namespace kr3_test
{
using namespace std::chrono_literals;

// ros2 launch kr3_bringup cell.launch.xml <args...> in its own process group.
class LaunchedStack
{
public:
  explicit LaunchedStack(const std::vector<std::string> & args, const std::string & log_name)
  {
    std::string cmd = "exec ros2 launch kr3_bringup cell.launch.xml";
    for (const auto & a : args) cmd += " " + a;
    const char * dir = std::getenv("KR3_TEST_LOG_DIR");
    log_ = std::string(dir ? dir : "/tmp") + "/" + log_name + ".launch.log";
    cmd += " > " + log_ + " 2>&1";
    // run the stack from the log directory (core dumps of stack nodes land next to the log)
    cmd = "cd '" + std::string(dir ? dir : "/tmp") + "' && " + cmd;
    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    std::vector<char *> argv = {const_cast<char *>("/bin/bash"), const_cast<char *>("-c"),
                                const_cast<char *>(cmd.c_str()), nullptr};
    if (posix_spawn(&pid_, "/bin/bash", nullptr, &attr, argv.data(), environ) != 0) pid_ = -1;
    posix_spawnattr_destroy(&attr);
  }

  ~LaunchedStack() { stop(); }

  bool running()
  {
    if (pid_ <= 0) return false;
    int status = 0;
    pid_t r = waitpid(pid_, &status, WNOHANG);
    if (r == pid_) {
      exit_status_ = status;
      pid_ = -1;
      return false;
    }
    return true;
  }

  // Wait for the launch process to exit on its own (policy tests).
  bool wait_exit(double timeout_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (std::chrono::steady_clock::now() < end) {
      if (!running()) return true;
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  void stop()
  {
    if (!running()) return;
    kill(-pid_, SIGINT);
    if (!wait_exit(20.0)) {
      kill(-pid_, SIGKILL);
      waitpid(pid_, nullptr, 0);
      pid_ = -1;
    }
  }

  const std::string & log() const { return log_; }

private:
  pid_t pid_{-1};
  int exit_status_{0};
  std::string log_;
};

class Probe
{
public:
  explicit Probe(const std::string & name)
  {
    node = std::make_shared<rclcpp::Node>(name);
    rclcpp::QoS qos(50);
    qos.transient_local();
    status_sub_ = node->create_subscription<kr3_interfaces::msg::CellStatus>(
      "/cell/status", qos, [this](kr3_interfaces::msg::CellStatus::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        status_ = *m;
        has_status_ = true;
        if (modes_seen_.empty() || modes_seen_.back() != m->mode) modes_seen_.push_back(m->mode);
      });
    js_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 100, [this](sensor_msgs::msg::JointState::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        bool arm = false;
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          joints_[m->name[i]] = m->position[i];
          arm = arm || m->name[i].rfind("joint_a", 0) == 0;
        }
        if (arm) {
          stamps_.push_back(std::chrono::steady_clock::now());
          if (stamps_.size() > 4000) stamps_.erase(stamps_.begin(), stamps_.begin() + 2000);
        }
      });
    req_ = node->create_client<kr3_interfaces::srv::RequestMode>("/cell/request_mode");
    switch_ = node->create_client<controller_manager_msgs::srv::SwitchController>(
      "/controller_manager/switch_controller");
    list_ = node->create_client<controller_manager_msgs::srv::ListControllers>(
      "/controller_manager/list_controllers");
    exec_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    exec_->add_node(node);
    spin_ = std::thread([this] { exec_->spin(); });
  }

  // Stop spinning before destroying objects whose callbacks run on this executor.
  void stop()
  {
    exec_->cancel();
    if (spin_.joinable()) spin_.join();
    kept_.clear();  // entities created during tests die only after the executor is joined
  }
  ~Probe() { stop(); }

  // Service client that stays alive until stop(): destroying it while the executor waits
  // on it would be a use-after-free in Humble rmw.
  template <typename SrvT>
  typename rclcpp::Client<SrvT>::SharedPtr client(const std::string & name)
  {
    auto c = node->create_client<SrvT>(name);
    kept_.push_back(c);
    return c;
  }

  static bool wait_for(const std::function<bool()> & pred, double timeout_s, double period_s = 0.05)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (std::chrono::steady_clock::now() < end) {
      try {
        if (pred()) return true;
      } catch (...) {
      }
      std::this_thread::sleep_for(std::chrono::duration<double>(period_s));
    }
    return false;
  }

  kr3_interfaces::msg::CellStatus status()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return status_;
  }
  bool has_status()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return has_status_;
  }
  std::string mode() { return has_status() ? status().mode : std::string(); }
  std::vector<std::string> modes_seen()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return modes_seen_;
  }
  void clear_modes()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    modes_seen_.clear();
  }
  double joint(const std::string & n)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = joints_.find(n);
    return it == joints_.end() ? std::nan("") : it->second;
  }
  bool have_joint(const std::string & n)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return joints_.count(n) > 0;
  }
  // Average arm joint_states rate over the last `window_s` seconds.
  double js_rate(double window_s)
  {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      stamps_.clear();
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(window_s));
    std::lock_guard<std::mutex> lk(mtx_);
    if (stamps_.size() < 2) return 0.0;
    const double dt = std::chrono::duration<double>(stamps_.back() - stamps_.front()).count();
    return (stamps_.size() - 1) / dt;
  }

  template <typename SrvT>
  typename SrvT::Response::SharedPtr call(typename rclcpp::Client<SrvT>::SharedPtr cli,
                                          typename SrvT::Request::SharedPtr req, double timeout_s = 10.0)
  {
    if (!cli->wait_for_service(std::chrono::duration<double>(timeout_s))) return nullptr;
    auto f = cli->async_send_request(req);
    if (f.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready) return nullptr;
    return f.get();
  }

  kr3_interfaces::srv::RequestMode::Response request_mode(const std::string & target,
                                                          const std::string & reason = "integration test")
  {
    auto req = std::make_shared<kr3_interfaces::srv::RequestMode::Request>();
    req->target = target;
    req->reason = reason;
    auto res = call<kr3_interfaces::srv::RequestMode>(req_, req);
    return res ? *res : kr3_interfaces::srv::RequestMode::Response();
  }

  std::string controller_state(const std::string & name)
  {
    auto res = call<controller_manager_msgs::srv::ListControllers>(
      list_, std::make_shared<controller_manager_msgs::srv::ListControllers::Request>());
    if (!res) return "";
    for (const auto & c : res->controller) {
      if (c.name == name) return c.state;
    }
    return "";
  }

  bool switch_controllers(const std::vector<std::string> & activate,
                          const std::vector<std::string> & deactivate)
  {
    auto req = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    req->activate_controllers = activate;
    req->deactivate_controllers = deactivate;
    req->strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
    req->activate_asap = true;
    req->timeout.sec = 3;
    auto res = call<controller_manager_msgs::srv::SwitchController>(switch_, req);
    return res && res->ok;
  }

  rclcpp::Node::SharedPtr node;

private:
  std::mutex mtx_;
  kr3_interfaces::msg::CellStatus status_;
  bool has_status_{false};
  std::vector<std::string> modes_seen_;
  std::map<std::string, double> joints_;
  std::vector<std::chrono::steady_clock::time_point> stamps_;
  rclcpp::Subscription<kr3_interfaces::msg::CellStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Client<kr3_interfaces::srv::RequestMode>::SharedPtr req_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> exec_;
  std::vector<std::shared_ptr<void>> kept_;
  std::thread spin_;
};

}  // namespace kr3_test
