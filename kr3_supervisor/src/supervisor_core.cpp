#include "kr3_supervisor/supervisor_core.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>

namespace kr3_supervisor
{

const char * to_string(Mode m)
{
  switch (m) {
    case Mode::OFFLINE: return "OFFLINE";
    case Mode::SIM_ONLY: return "SIM_ONLY";
    case Mode::LINK_OK: return "LINK_OK";
    case Mode::SHADOW: return "SHADOW";
    case Mode::ARMED: return "ARMED";
    case Mode::MOVING: return "MOVING";
    case Mode::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

std::optional<Mode> mode_from_string(const std::string & s)
{
  std::string t;
  for (char c : s) {
    if (!std::isspace(static_cast<unsigned char>(c))) {
      t.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
  }
  for (Mode m : {Mode::OFFLINE, Mode::SIM_ONLY, Mode::LINK_OK, Mode::SHADOW, Mode::ARMED,
      Mode::MOVING, Mode::FAULT})
  {
    if (t == to_string(m)) {return m;}
  }
  return std::nullopt;
}

const std::map<Mode, std::set<Mode>> & allowed()
{
  static const std::map<Mode, std::set<Mode>> table{
    {Mode::OFFLINE, {Mode::SIM_ONLY, Mode::LINK_OK}},
    {Mode::SIM_ONLY, {Mode::OFFLINE}},
    {Mode::LINK_OK, {Mode::SHADOW, Mode::OFFLINE}},
    {Mode::SHADOW, {Mode::ARMED, Mode::LINK_OK}},
    {Mode::ARMED, {Mode::MOVING, Mode::SHADOW, Mode::FAULT}},
    // MOVING -> SHADOW: the operator disarms mid-motion (the gate stops the arm). A request
    // towards a safer state is never refused.
    {Mode::MOVING, {Mode::ARMED, Mode::SHADOW, Mode::FAULT}},
    {Mode::FAULT, {Mode::SHADOW}},
  };
  return table;
}

const std::set<Mode> & requestable()
{
  static const std::set<Mode> r{Mode::OFFLINE, Mode::SIM_ONLY, Mode::LINK_OK, Mode::SHADOW,
    Mode::ARMED};
  return r;
}

bool is_sim_hw_mode(const std::string & hw_mode)
{
  return hw_mode == "mock" || hw_mode == "gz" || hw_mode == "rsisim";
}

void SupervisorConfig::validate() const
{
  if (!is_sim_hw_mode(hw_mode) && hw_mode != "real") {
    throw std::invalid_argument("hw_mode must be one of mock, gz, rsisim, real; got '" + hw_mode + "'");
  }
  if (hw_mode == "real" && auto_arm) {
    throw std::invalid_argument("auto_arm is refused for real hardware: arming needs an operator");
  }
  if (!(max_speed_scaling > 0.0 && max_speed_scaling <= 1.0)) {
    throw std::invalid_argument("max_speed_scaling must be in (0, 1]");
  }
  if (hw_mode == "real" && max_speed_scaling > 0.25) {
    throw std::invalid_argument(
            "real mode: max_speed_scaling above 0.25 refused by policy (T1 sessions)");
  }
  if (!(watchdog_timeout_s > 0.0)) {
    throw std::invalid_argument("watchdog_timeout_s must be > 0");
  }
}

Supervisor::Supervisor(SupervisorConfig config, Clock clock)
: cfg_(std::move(config)), clock_(std::move(clock))
{
  cfg_.validate();
  if (!clock_) {
    clock_ = [] {
        return std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      };
  }
}

void Supervisor::go(Mode next, const std::string & reason)
{
  if (next == mode_) {return;}
  if (!allowed().at(mode_).count(next)) {
    throw TransitionRefused(std::string(to_string(mode_)) + " -> " + to_string(next) +
            " refused (" + reason + ")");
  }
  history_.push_back({clock_(), mode_, next, reason});
  mode_ = next;
  if (next == Mode::ARMED) {still_since_.reset();}
}

void Supervisor::request(Mode target, const std::string & reason, double age)
{
  if (!requestable().count(target)) {
    throw TransitionRefused(std::string(to_string(target)) +
            " cannot be requested; it is decided by the supervisor");
  }
  bool blank = std::all_of(reason.begin(), reason.end(),
      [](char c) {return std::isspace(static_cast<unsigned char>(c));});
  if (blank) {
    throw TransitionRefused("a reason is required for every requested transition");
  }
  if (target == Mode::ARMED && age > cfg_.watchdog_timeout_s) {
    throw TransitionRefused("cannot arm: joint states are stale");
  }
  if (mode_ == Mode::FAULT && target == Mode::SHADOW && age > cfg_.watchdog_timeout_s) {
    throw TransitionRefused("cannot acknowledge fault: joint states are stale");
  }
  go(target, reason);
}

void Supervisor::step(bool link_ok, double age, double max_vel)
{
  const bool fresh = age <= cfg_.watchdog_timeout_s;
  const double now = clock_();
  switch (mode_) {
    case Mode::OFFLINE:
      if (link_ok) {
        go(Mode::LINK_OK, is_sim() ? "simulated link" : "ping + ARP OK");
      } else if (!is_sim()) {
        go(Mode::SIM_ONLY, "no KLI link");
      }
      break;
    case Mode::SIM_ONLY:
      if (link_ok) {go(Mode::OFFLINE, "KLI link appeared");}
      break;
    case Mode::LINK_OK:
      if (!link_ok) {
        go(Mode::OFFLINE, "link lost");
      } else if (fresh) {
        go(Mode::SHADOW, "driver configured, read-only states");
      }
      break;
    case Mode::SHADOW:
      if (!fresh) {
        go(Mode::LINK_OK, "driver deactivated (joint states stale)");
      } else if (cfg_.auto_arm && is_sim() && !auto_armed_) {
        auto_armed_ = true;
        go(Mode::ARMED, "auto-arm (simulation only, once)");
      }
      break;
    case Mode::ARMED:
    case Mode::MOVING:
      if (!fresh) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "watchdog: no joint states for %.3f s", age);
        go(Mode::FAULT, buf);
      } else if (!link_ok) {
        go(Mode::FAULT, "link lost while armed");
      } else if (mode_ == Mode::ARMED && max_vel > cfg_.moving_velocity_threshold) {
        go(Mode::MOVING, "command accepted (motion detected)");
      } else if (mode_ == Mode::MOVING) {
        if (max_vel > cfg_.moving_velocity_threshold) {
          still_since_.reset();
        } else if (!still_since_) {
          still_since_ = now;
        } else if (now - *still_since_ >= cfg_.settle_time_s) {
          go(Mode::ARMED, "goal reached (motion settled)");
        }
      }
      break;
    case Mode::FAULT:
      break;  // stays until acknowledged via request(SHADOW)
  }
}

void Supervisor::fault(const std::string & reason)
{
  if (may_command_motion()) {go(Mode::FAULT, reason);}
}

}  // namespace kr3_supervisor
