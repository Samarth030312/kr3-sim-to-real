// teleop_keyboard - jog the KR3 from the keyboard through MoveIt Servo.
//
//   ros2 launch kr3_bringup cell.launch.xml mode:=mock|gz teleop:=true rviz:=true
//   ros2 run kr3_tools teleop_keyboard          (needs a real terminal: scripts/sim.sh teleop)
//
// Safety model (unchanged by this tool):
//   - The cell supervisor gates motion: Servo's controller only moves the arm while the
//     supervisor is ARMED and has activated forward_position_controller.
//   - Every key press commands motion for `hold_s` (default 0.4 s). Holding a key (keyboard
//     auto-repeat) keeps it moving; releasing it stops the command within hold_s, and Servo stops
//     the arm 0.1 s after the last command (incoming_command_timeout).
//   - Speed is a unitless fraction (0.05..1.0) of servo.yaml's scale, which the supervisor's
//     max_speed_scaling limits again. Space = stop now.
// On the real arm (mode:=real) use T1 with the enabling switch; this tool is not a deadman.
#include <exception>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <control_msgs/action/gripper_command.hpp>
#include <control_msgs/msg/joint_jog.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "kr3_interfaces/msg/cell_status.hpp"

using namespace std::chrono_literals;

namespace
{
std::atomic<bool> g_quit{false};
void on_signal(int) { g_quit = true; }

// Restores the terminal however the program ends.
class RawTerminal
{
public:
  RawTerminal()
  {
    ok_ = isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &old_) == 0;
    if (!ok_) return;
    termios raw = old_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  }
  ~RawTerminal()
  {
    if (ok_) tcsetattr(STDIN_FILENO, TCSANOW, &old_);
  }
  bool ok() const { return ok_; }

private:
  termios old_{};
  bool ok_{false};
};

const char * kHelp =
  "\n KR3 keyboard teleop (MoveIt Servo)\n"
  "   translate   w/s  +X/-X    a/d  +Y/-Y    r/f  +Z/-Z\n"
  "   rotate      u/o  roll     i/k  pitch    j/l  yaw\n"
  "   joints      1..6 select joint, then w/s = +/-     c = back to Cartesian\n"
  "   frame       t    toggle base_link / tool0\n"
  "   speed       + / -\n"
  "   gripper     z close   x open\n"
  "   stop        SPACE     quit  q / Ctrl-C\n\n";
}  // namespace

class Teleop : public rclcpp::Node
{
public:
  Teleop() : Node("teleop_keyboard")
  {
    hold_s_ = declare_parameter<double>("hold_s", 0.4);
    speed_ = std::clamp(declare_parameter<double>("speed", 0.3), 0.05, 1.0);
    twist_ = create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
    joint_ = create_publisher<control_msgs::msg::JointJog>("/servo_node/delta_joint_cmds", 10);
    start_ = create_client<std_srvs::srv::Trigger>("/servo_node/start_servo");
    gripper_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
      this, "/gripper_controller/gripper_cmd");
    status_ = create_subscription<kr3_interfaces::msg::CellStatus>(
      "/cell/status", 10, [this](kr3_interfaces::msg::CellStatus::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        mode_ = m->mode;
        cap_ = m->max_speed_scaling;
        gated_ = m->gated_controller + (m->gated_controller_active ? " active" : " inactive");
      });
  }

  bool start_servo()
  {
    if (!start_->wait_for_service(10s)) return false;
    auto f = start_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    return f.wait_for(5s) == std::future_status::ready && f.get()->success;
  }

  // Returns false when the user quits.
  bool key(char c)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (c == 'q') return false;
    if (c == ' ') { axis_ = -1; return true; }
    if (c == '+' || c == '=') { speed_ = std::min(1.0, speed_ + 0.05); return true; }
    if (c == '-' || c == '_') { speed_ = std::max(0.05, speed_ - 0.05); return true; }
    if (c == 't') { frame_ = frame_ == "base_link" ? "tool0" : "base_link"; return true; }
    if (c == 'c') { joint_mode_ = -1; axis_ = -1; return true; }
    if (c >= '1' && c <= '6') { joint_mode_ = c - '1'; axis_ = -1; return true; }
    if (c == 'z' || c == 'x') { grip(c == 'z' ? 0.0 : 0.05); return true; }
    static const std::string keys = "wsadrfuoikjl";
    const auto p = keys.find(c);
    if (p == std::string::npos) return true;
    if (joint_mode_ >= 0 && p > 1) return true;  // joint mode: only w/s
    axis_ = static_cast<int>(p / 2);
    sign_ = (p % 2 == 0) ? 1.0 : -1.0;
    last_key_ = now();
    return true;
  }

  // Called at 50 Hz: publish the held command (or nothing, so Servo stops).
  void tick()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (axis_ < 0 || (now() - last_key_).seconds() > hold_s_) return;
    const double v = sign_ * speed_;
    if (joint_mode_ >= 0) {
      control_msgs::msg::JointJog j;
      j.header.stamp = now();
      j.header.frame_id = "base_link";
      j.joint_names = {"joint_a" + std::to_string(joint_mode_ + 1)};
      j.velocities = {v};
      joint_->publish(j);
      return;
    }
    geometry_msgs::msg::TwistStamped t;
    t.header.stamp = now();
    t.header.frame_id = frame_;
    double * a[6] = {&t.twist.linear.x, &t.twist.linear.y, &t.twist.linear.z,
                     &t.twist.angular.x, &t.twist.angular.y, &t.twist.angular.z};
    *a[axis_] = v;
    twist_->publish(t);
  }

  std::string status_line()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    static const char * names[6] = {"X", "Y", "Z", "roll", "pitch", "yaw"};
    const bool moving = axis_ >= 0 && (now() - last_key_).seconds() <= hold_s_;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "\r[%-7s cap %3.0f%%] %s  speed %3.0f%%  %-9s %-26s",
                  mode_.c_str(), 100.0 * cap_,
                  joint_mode_ >= 0 ? ("joint A" + std::to_string(joint_mode_ + 1)).c_str() : frame_.c_str(),
                  100.0 * speed_,
                  moving ? (joint_mode_ >= 0 ? (sign_ > 0 ? "+" : "-") : names[axis_]) : "idle",
                  gated_.c_str());
    return buf;
  }

private:
  void grip(double gap)
  {
    if (!gripper_->action_server_is_ready()) return;
    control_msgs::action::GripperCommand::Goal g;
    g.command.position = gap;
    g.command.max_effort = 40.0;
    gripper_->async_send_goal(g);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_;
  rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_;
  rclcpp::Subscription<kr3_interfaces::msg::CellStatus>::SharedPtr status_;
  std::mutex mtx_;
  double hold_s_{0.4}, speed_{0.3}, sign_{1.0}, cap_{0.0};
  int axis_{-1}, joint_mode_{-1};
  std::string frame_{"base_link"}, mode_{"?"}, gated_{"?"};
  rclcpp::Time last_key_{0, 0, RCL_ROS_TIME};
};

static int run(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  auto node = std::make_shared<Teleop>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spin([&exec] { exec.spin(); });

  std::printf("%s", kHelp);
  std::printf(" starting servo... ");
  std::fflush(stdout);
  std::printf(node->start_servo() ? "ok\n" : "FAILED (is the cell running with teleop:=true?)\n");

  int rc = 0;
  {
    RawTerminal term;
    if (!term.ok()) {
      std::fprintf(stderr, "stdin is not a terminal: run it interactively (scripts/sim.sh teleop)\n");
      rc = 1;
    }
    auto next = std::chrono::steady_clock::now();
    while (rc == 0 && !g_quit && rclcpp::ok()) {
      pollfd pfd{STDIN_FILENO, POLLIN, 0};
      if (poll(&pfd, 1, 5) > 0) {
        char buf[32];
        const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
        for (ssize_t i = 0; i < n; ++i) {
          if (buf[i] == 27 || !node->key(buf[i])) g_quit = true;  // ESC or q
        }
      }
      const auto t = std::chrono::steady_clock::now();
      if (t >= next) {
        node->tick();
        std::printf("%s", node->status_line().c_str());
        std::fflush(stdout);
        next = t + 20ms;
      }
    }
  }  // terminal restored here
  std::printf("\nteleop stopped\n");
  exec.cancel();
  spin.join();
  rclcpp::shutdown();
  return rc;
}

// An exception must not escape main: std::terminate would skip the destructors (bags and DB
// entries are closed there). Catching unwinds the stack, logs the reason and exits non-zero.
int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "teleop_keyboard: fatal: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "teleop_keyboard: fatal: unknown exception\n");
  }
  try {
    if (rclcpp::ok()) rclcpp::shutdown();
  } catch (...) {
  }
  return 1;
}
