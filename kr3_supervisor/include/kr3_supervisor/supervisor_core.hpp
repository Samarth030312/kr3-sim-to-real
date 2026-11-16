// Cell supervisor state machine (roadmap Ch. 9, Fig. 11) -- no ROS dependencies.
//
// Only ARMED and MOVING allow motion. Every fault drops to FAULT, and FAULT is left only by
// an explicit acknowledgement. The node (supervisor_node.cpp) feeds observations (link,
// joint-state age, motion) and enforces the decision by activating/deactivating the gated
// controller. KUKA's own safety (e-stop, enabling switch, T1) stays the last line of defence.
#pragma once

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace kr3_supervisor
{

enum class Mode { OFFLINE = 0, SIM_ONLY = 1, LINK_OK = 2, SHADOW = 3, ARMED = 4, MOVING = 5, FAULT = 6 };

const char * to_string(Mode m);
std::optional<Mode> mode_from_string(const std::string & s);  // case-insensitive, trims blanks

const std::map<Mode, std::set<Mode>> & allowed();
const std::set<Mode> & requestable();
bool is_sim_hw_mode(const std::string & hw_mode);

class TransitionRefused : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct SupervisorConfig
{
  std::string hw_mode{"mock"};
  double watchdog_timeout_s{0.5};          // joint states older than this while ARMED/MOVING -> FAULT
  double moving_velocity_threshold{0.005}; // rad/s
  double settle_time_s{0.3};               // no motion this long: MOVING -> ARMED
  bool auto_arm{false};                    // simulation only; refused for real hardware
  double max_speed_scaling{0.1};

  // Throws std::invalid_argument with a readable message.
  void validate() const;
};

struct Transition
{
  double stamp;
  Mode from;
  Mode to;
  std::string reason;
};

class Supervisor
{
public:
  using Clock = std::function<double()>;

  explicit Supervisor(SupervisorConfig config = {}, Clock clock = {});

  Mode mode() const { return mode_; }
  void force_mode(Mode m) { mode_ = m; }   // tests only
  const SupervisorConfig & config() const { return cfg_; }
  const std::vector<Transition> & history() const { return history_; }
  bool is_sim() const { return is_sim_hw_mode(cfg_.hw_mode); }
  std::string last_reason() const { return history_.empty() ? "start" : history_.back().reason; }
  bool may_command_motion() const { return mode_ == Mode::ARMED || mode_ == Mode::MOVING; }

  // External request (service). Throws TransitionRefused.
  void request(Mode target, const std::string & reason,
               double joint_state_age_s = std::numeric_limits<double>::infinity());
  // Periodic observations.
  void step(bool link_ok, double joint_state_age_s, double max_abs_velocity);
  // External fault report; only meaningful when armed.
  void fault(const std::string & reason);

private:
  void go(Mode next, const std::string & reason);

  SupervisorConfig cfg_;
  Clock clock_;
  Mode mode_{Mode::OFFLINE};
  std::vector<Transition> history_;
  std::optional<double> still_since_;
  bool auto_armed_{false};  // auto-arm is one-shot: after any disarm/fault an operator re-arms
};

}  // namespace kr3_supervisor
