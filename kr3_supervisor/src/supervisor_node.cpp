// ROS 2 wrapper around kr3_supervisor::Supervisor.
//
// Inputs : /joint_states (watchdog + motion detection), KLI link check (real mode only)
// Outputs: /cell/status (kr3_interfaces/CellStatus)
// Service: /cell/request_mode (kr3_interfaces/RequestMode)
// Gate   : the gated controller is ACTIVE only in ARMED/MOVING; in every other mode the
//          supervisor deactivates it via controller_manager/switch_controller, so no ROS client
//          can move the arm. If the configuration violates policy (e.g. real mode with
//          max_speed_scaling > 0.25) the node logs FATAL and exits 1; the launch file uses
//          on_exit="shutdown", which makes this the launch-time policy guard.
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "kr3_interfaces/msg/cell_status.hpp"
#include "kr3_interfaces/srv/request_mode.hpp"
#include "kr3_supervisor/supervisor_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;
using kr3_supervisor::Mode;

namespace
{
double mono_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class SupervisorNode : public rclcpp::Node
{
public:
  using CellStatus = kr3_interfaces::msg::CellStatus;
  using RequestMode = kr3_interfaces::srv::RequestMode;
  using SwitchController = controller_manager_msgs::srv::SwitchController;
  using ListControllers = controller_manager_msgs::srv::ListControllers;
  using ListHardware = controller_manager_msgs::srv::ListHardwareComponents;

  explicit SupervisorNode(const kr3_supervisor::SupervisorConfig & cfg)
  : Node("cell_supervisor"), sup_(cfg)
  {
    gated_controller_ = declare_parameter<std::string>("gated_controller", "joint_trajectory_controller");
    std::vector<std::string> def_joints;
    for (int i = 1; i <= 6; ++i) {def_joints.push_back("joint_a" + std::to_string(i));}
    arm_joints_ = declare_parameter<std::vector<std::string>>("arm_joints", def_joints);
    link_check_cmd_ = declare_parameter<std::string>("link_check_cmd", "ping -c 1 -W 1 172.31.1.147");
    link_check_period_ = declare_parameter<double>("link_check_period_s", 2.0);
    link_ok_ = sup_.is_sim();

    cb_timer_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_client_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    auto status_qos = rclcpp::QoS(20).transient_local();
    pub_ = create_publisher<CellStatus>("/cell/status", status_qos);
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 50, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_js(*m);});
    srv_ = create_service<RequestMode>(
      "/cell/request_mode",
      [this](const std::shared_ptr<RequestMode::Request> req,
      std::shared_ptr<RequestMode::Response> res) {on_request(*req, *res);},
      rmw_qos_profile_services_default, cb_timer_);
    switch_cli_ = create_client<SwitchController>(
      "/controller_manager/switch_controller", rmw_qos_profile_services_default, cb_client_);
    list_cli_ = create_client<ListControllers>(
      "/controller_manager/list_controllers", rmw_qos_profile_services_default, cb_client_);
    hw_cli_ = create_client<ListHardware>(
      "/controller_manager/list_hardware_components", rmw_qos_profile_services_default, cb_client_);

    tick_timer_ = create_wall_timer(20ms, [this] {tick();}, cb_timer_);
    poll_timer_ = create_wall_timer(500ms, [this] {poll_controllers();}, cb_client_);
    hw_timer_ = create_wall_timer(100ms, [this] {poll_hardware();}, cb_client_);
    pub_timer_ = create_wall_timer(100ms, [this] {publish();}, cb_timer_);

    if (!sup_.is_sim()) {
      link_thread_ = std::thread([this] {link_loop();});
    }
    const auto & c = sup_.config();
    RCLCPP_INFO(get_logger(), "cell supervisor up: hw_mode=%s auto_arm=%s max_speed=%.2f gate=%s",
      c.hw_mode.c_str(), c.auto_arm ? "true" : "false", c.max_speed_scaling,
      gated_controller_.empty() ? "none" : gated_controller_.c_str());
  }

  ~SupervisorNode() override
  {
    stop_ = true;
    if (link_thread_.joinable()) {link_thread_.join();}
  }

private:
  // --- inputs ----------------------------------------------------------------------------
  void on_js(const sensor_msgs::msg::JointState & msg)
  {
    const double now = mono_now();
    std::map<std::string, double> pos;
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      for (const auto & j : arm_joints_) {
        if (msg.name[i] == j) {pos[j] = msg.position[i];}
      }
    }
    if (pos.empty()) {return;}  // gripper-only messages do not feed the arm watchdog
    std::lock_guard<std::mutex> lk(mtx_);
    if (last_pos_time_ && now - *last_pos_time_ > 1e-4) {
      const double dt = now - *last_pos_time_;
      double inst = 0.0;
      for (const auto & [n, p] : pos) {
        auto it = last_pos_.find(n);
        if (it != last_pos_.end()) {inst = std::max(inst, std::abs(p - it->second) / dt);}
      }
      // low-pass so a single jittery sample does not flip MOVING/ARMED
      max_vel_ = 0.7 * max_vel_ + 0.3 * inst;
    }
    last_pos_ = pos;
    last_pos_time_ = now;
    last_js_time_ = now;
  }

  // Runs `/bin/sh -c cmd` with output discarded; true only for exit status 0 within timeout_s.
  // posix_spawn, not std::system: system() makes the whole process ignore SIGINT/SIGQUIT while
  // the command runs (a Ctrl+C to the safety supervisor could be lost) and has no timeout. A
  // check that hangs (e.g. ping on a dead route) is killed and reported as "link not ok", never
  // left holding the last good value.
  static bool run_check(const std::string & cmd, double timeout_s)
  {
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
    std::string c = cmd;
    char sh[] = "/bin/sh";
    char dash_c[] = "-c";
    char * argv[] = {sh, dash_c, c.data(), nullptr};
    pid_t pid = -1;
    const int err = posix_spawn(&pid, sh, &fa, nullptr, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    if (err != 0) {return false;}
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    int st = 0;
    while (true) {
      const pid_t r = waitpid(pid, &st, WNOHANG);
      if (r == pid) {return WIFEXITED(st) && WEXITSTATUS(st) == 0;}
      if (r < 0) {return false;}
      if (std::chrono::steady_clock::now() >= deadline) {
        kill(pid, SIGKILL);
        waitpid(pid, &st, 0);
        return false;
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  void link_loop()
  {
    while (!stop_ && rclcpp::ok()) {
      const bool ok = run_check(link_check_cmd_, std::max(1.0, link_check_period_));
      {
        std::lock_guard<std::mutex> lk(mtx_);
        link_ok_ = ok;
      }
      for (int i = 0; i < static_cast<int>(link_check_period_ * 10) && !stop_; ++i) {
        std::this_thread::sleep_for(100ms);
      }
    }
  }

  // Joint states only count as fresh while the hardware component is ACTIVE: when a
  // hardware interface fails (e.g. RSI connection lost) the controller_manager keeps the
  // broadcaster publishing frozen values, so message age alone is not a valid watchdog.
  double js_age()
  {
    if (!hw_ok_) {return std::numeric_limits<double>::infinity();}
    std::lock_guard<std::mutex> lk(mtx_);
    return last_js_time_ ? mono_now() - *last_js_time_ : std::numeric_limits<double>::infinity();
  }

  // --- core loop -------------------------------------------------------------------------
  void tick()
  {
    bool link_ok;
    double vel;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      link_ok = link_ok_;
      vel = max_vel_;
    }
    const Mode before = sup_.mode();
    if (!hw_ok_ && sup_.may_command_motion()) {
      std::string failure;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        failure = hw_failure_;
      }
      sup_.fault("hardware " + failure + " - joint states are frozen");
    }
    try {
      sup_.step(link_ok, js_age(), vel);
    } catch (const kr3_supervisor::TransitionRefused & e) {
      RCLCPP_ERROR(get_logger(), "%s", e.what());
    }
    if (sup_.mode() != before) {log_transition();}
    enforce_gate();
  }

  void log_transition()
  {
    const auto & t = sup_.history().back();
    if (t.to == Mode::FAULT) {
      RCLCPP_ERROR(get_logger(), "%s -> %s: %s", kr3_supervisor::to_string(t.from),
        kr3_supervisor::to_string(t.to), t.reason.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s -> %s: %s", kr3_supervisor::to_string(t.from),
        kr3_supervisor::to_string(t.to), t.reason.c_str());
    }
    publish();
  }

  void enforce_gate()
  {
    if (gated_controller_.empty() || switch_pending_) {return;}
    std::optional<bool> active;
    std::string state;
    {
      std::lock_guard<std::mutex> lk(ctrl_mtx_);
      active = ctrl_active_;
      state = ctrl_state_;
    }
    if (!active) {return;}
    const bool want = sup_.may_command_motion();
    if (want == *active) {return;}
    // Activation needs a configured (inactive) controller. While the spawner is still loading or
    // configuring it, wait: that is start-up, not a failure. A refused switch of a configured
    // controller still faults the cell (on_switched).
    if (want && state != "inactive") {return;}
    if (!switch_cli_->service_is_ready()) {return;}
    auto req = std::make_shared<SwitchController::Request>();
    if (want) {
      req->activate_controllers = {gated_controller_};
    } else {
      req->deactivate_controllers = {gated_controller_};
    }
    req->strictness = SwitchController::Request::STRICT;
    req->activate_asap = true;
    req->timeout.sec = 2;
    switch_pending_ = true;
    switch_cli_->async_send_request(
      req, [this, want](rclcpp::Client<SwitchController>::SharedFuture fut) {
        on_switched(fut, want);
      });
  }

  void on_switched(rclcpp::Client<SwitchController>::SharedFuture fut, bool want)
  {
    bool ok = false;
    try {
      ok = fut.get()->ok;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "switch_controller failed: %s", e.what());
    }
    switch_pending_ = false;
    if (ok) {
      {
        std::lock_guard<std::mutex> lk(ctrl_mtx_);
        ctrl_active_ = want;
        ctrl_state_ = want ? "active" : "inactive";
      }
      RCLCPP_INFO(get_logger(), "%s %s", gated_controller_.c_str(), want ? "ACTIVATED" : "DEACTIVATED");
    } else if (want) {
      RCLCPP_ERROR(get_logger(), "could not activate %s", gated_controller_.c_str());
      sup_.fault("could not activate " + gated_controller_);
    }
    publish();
  }

  void poll_controllers()
  {
    if (gated_controller_.empty() || switch_pending_ || !list_cli_->service_is_ready()) {return;}
    list_cli_->async_send_request(
      std::make_shared<ListControllers::Request>(),
      [this](rclcpp::Client<ListControllers>::SharedFuture fut) {
        try {
          for (const auto & c : fut.get()->controller) {
            if (c.name == gated_controller_ && !switch_pending_) {
              std::lock_guard<std::mutex> lk(ctrl_mtx_);
              ctrl_active_ = (c.state == "active");
              ctrl_state_ = c.state;
            }
          }
        } catch (const std::exception &) {
        }
      });
  }

  void poll_hardware()
  {
    if (!hw_cli_->service_is_ready()) {return;}
    hw_cli_->async_send_request(
      std::make_shared<ListHardware::Request>(),
      [this](rclcpp::Client<ListHardware>::SharedFuture fut) {
        try {
          bool ok = true;
          std::string failure;
          for (const auto & c : fut.get()->component) {
            if (c.state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
              ok = false;
              failure = "'" + c.name + "' is " + c.state.label;
            }
          }
          {
            std::lock_guard<std::mutex> lk(mtx_);
            hw_failure_ = failure;
          }
          if (hw_ok_ && !ok) {RCLCPP_ERROR(get_logger(), "hardware %s", failure.c_str());}
          if (!hw_ok_ && ok) {RCLCPP_INFO(get_logger(), "hardware active again");}
          hw_ok_ = ok;
        } catch (const std::exception &) {
        }
      });
  }

  // --- interface -------------------------------------------------------------------------
  void on_request(const RequestMode::Request & req, RequestMode::Response & res)
  {
    auto target = kr3_supervisor::mode_from_string(req.target);
    if (!target) {
      res.accepted = false;
      res.message = "unknown mode '" + req.target + "'";
    } else {
      try {
        sup_.request(*target, req.reason, js_age());
        res.accepted = true;
        res.message = std::string("-> ") + kr3_supervisor::to_string(*target);
        log_transition();
      } catch (const kr3_supervisor::TransitionRefused & e) {
        res.accepted = false;
        res.message = e.what();
        RCLCPP_WARN(get_logger(), "request refused: %s", e.what());
      }
    }
    res.mode = kr3_supervisor::to_string(sup_.mode());
    enforce_gate();
  }

  void publish()
  {
    CellStatus m;
    m.stamp = now();
    m.mode = kr3_supervisor::to_string(sup_.mode());
    m.hw_mode = sup_.config().hw_mode;
    m.motion_allowed = sup_.may_command_motion();
    m.max_speed_scaling = sup_.config().max_speed_scaling;
    m.last_transition_reason = sup_.last_reason();
    const double age = js_age();
    m.joint_state_age_s = std::isinf(age) ? -1.0 : age;
    m.gated_controller = gated_controller_;
    {
      std::lock_guard<std::mutex> lk(ctrl_mtx_);
      m.gated_controller_active = ctrl_active_.value_or(false);
    }
    pub_->publish(m);
  }

  kr3_supervisor::Supervisor sup_;
  std::string gated_controller_;
  std::vector<std::string> arm_joints_;
  std::string link_check_cmd_;
  double link_check_period_{2.0};

  std::mutex mtx_;
  std::optional<double> last_js_time_;
  std::map<std::string, double> last_pos_;
  std::optional<double> last_pos_time_;
  double max_vel_{0.0};
  bool link_ok_{true};
  std::mutex ctrl_mtx_;     // ctrl_active_ / ctrl_state_: written by client callbacks, read by the tick
  std::optional<bool> ctrl_active_;
  std::string ctrl_state_;  // lifecycle state from list_controllers (unconfigured/inactive/active)
  std::atomic<bool> switch_pending_{false};
  std::atomic<bool> stop_{false};
  std::thread link_thread_;

  rclcpp::CallbackGroup::SharedPtr cb_timer_, cb_client_;
  rclcpp::Publisher<CellStatus>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Service<RequestMode>::SharedPtr srv_;
  rclcpp::Client<SwitchController>::SharedPtr switch_cli_;
  rclcpp::Client<ListControllers>::SharedPtr list_cli_;
  rclcpp::Client<ListHardware>::SharedPtr hw_cli_;
  std::atomic<bool> hw_ok_{true};
  std::string hw_failure_;
  rclcpp::TimerBase::SharedPtr tick_timer_, poll_timer_, hw_timer_, pub_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Read the configuration through a short-lived node so validation happens before anything
  // starts; a policy violation is fatal (exit 1) and shuts the launch down.
  kr3_supervisor::SupervisorConfig cfg;
  auto params = std::make_shared<rclcpp::Node>(
    "cell_supervisor", rclcpp::NodeOptions().allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true));
  auto num = [&](const std::string & n, double def) {
      rclcpp::Parameter p;
      if (!params->get_parameter(n, p)) {return def;}
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {return double(p.as_int());}
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {return p.as_double();}
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {return std::stod(p.as_string());}
      return def;
    };
  auto flag = [&](const std::string & n, bool def) {
      rclcpp::Parameter p;
      if (!params->get_parameter(n, p)) {return def;}
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {return p.as_bool();}
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        return p.as_string() == "true" || p.as_string() == "True" || p.as_string() == "1";
      }
      return def;
    };
  {
    rclcpp::Parameter p;
    if (params->get_parameter("hw_mode", p)) {cfg.hw_mode = p.value_to_string();}
  }
  const bool sim = kr3_supervisor::is_sim_hw_mode(cfg.hw_mode);
  cfg.watchdog_timeout_s = num("watchdog_timeout_s", sim ? 0.5 : 0.1);
  cfg.moving_velocity_threshold = num("moving_velocity_threshold", 0.005);
  cfg.settle_time_s = num("settle_time_s", 0.3);
  cfg.max_speed_scaling = num("max_speed_scaling", 0.1);
  // auto_arm defaults to true in simulation and is silently forced off for real hardware
  cfg.auto_arm = flag("auto_arm", sim) && sim;
  params.reset();

  std::shared_ptr<SupervisorNode> node;
  try {
    cfg.validate();
    node = std::make_shared<SupervisorNode>(cfg);
  } catch (const std::invalid_argument & e) {
    RCLCPP_FATAL(rclcpp::get_logger("cell_supervisor"), "policy violation, refusing to start: %s",
      e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4);
  ex.add_node(node);
  ex.spin();
  ex.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
