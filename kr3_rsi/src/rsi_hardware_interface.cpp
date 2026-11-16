#include "kr3_rsi/rsi_hardware_interface.hpp"

#include <system_error>
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace kr3_rsi
{
namespace
{
constexpr double kDeg = M_PI / 180.0;

int64_t mono_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string param(const hardware_interface::HardwareInfo & info, const std::string & key,
                  const std::string & fallback)
{
  auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() || it->second.empty() ? fallback : it->second;
}
}  // namespace

RsiHardwareInterface::CallbackReturn RsiHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != kAxes) {
    RCLCPP_FATAL(logger_, "expected %zu joints, got %zu", kAxes, info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto & j : info_.joints) {
    if (j.command_interfaces.size() != 1 || j.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(logger_, "joint '%s' needs exactly one position command interface", j.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  try {
    client_port_ = std::stoi(param(info_, "client_port", "59152"));
    bind_address_ = param(info_, "bind_address", "0.0.0.0");
    controller_ip_ = param(info_, "controller_ip", "");
    enforce_controller_ip_ = param(info_, "enforce_controller_ip", "false") == "true";
    read_timeout_ms_ = std::stoi(param(info_, "read_timeout_ms", "8"));
    max_missed_ = static_cast<uint64_t>(std::stoul(param(info_, "max_missed", "25")));
    max_step_rad_ = std::stod(param(info_, "max_step_deg", "1.0")) * kDeg;
    // envelope around the RSI start position, the same as the controller's AXISCORR limits
    // (krc_files/kr3_rsi: 5 deg); 0 = off. Beyond it the controller would clamp silently.
    max_corr_rad_ = std::stod(param(info_, "max_correction_deg", "0")) * kDeg;
    activate_timeout_s_ = std::stod(param(info_, "activate_timeout_s", "10"));
    sen_type_ = param(info_, "sen_type", "ImFree");
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (client_port_ <= 0 || client_port_ > 65535 || read_timeout_ms_ <= 0 || max_missed_ == 0 ||
      max_step_rad_ <= 0.0 || max_corr_rad_ < 0.0) {
    RCLCPP_FATAL(logger_, "hardware parameters out of range");
    return CallbackReturn::ERROR;
  }
  if (enforce_controller_ip_ && inet_pton(AF_INET, controller_ip_.c_str(), &controller_addr_) != 1) {
    RCLCPP_FATAL(logger_, "enforce_controller_ip set but controller_ip '%s' is invalid", controller_ip_.c_str());
    return CallbackReturn::ERROR;
  }

  // joint limits from the URDF: one geometric truth
  urdf::Model model;
  if (!model.initString(info_.original_xml)) {
    RCLCPP_FATAL(logger_, "could not parse the URDF for joint limits");
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < kAxes; ++i) {
    auto joint = model.getJoint(info_.joints[i].name);
    if (!joint || !joint->limits) {
      RCLCPP_FATAL(logger_, "no URDF limits for joint '%s'", info_.joints[i].name.c_str());
      return CallbackReturn::ERROR;
    }
    lower_[i] = joint->limits->lower;
    upper_[i] = joint->limits->upper;
  }
  pos_.fill(std::numeric_limits<double>::quiet_NaN());
  vel_.fill(0.0);
  cmd_.fill(std::numeric_limits<double>::quiet_NaN());
  RCLCPP_INFO(logger_, "RSI on %s:%d (controller %s%s), timeout %d ms, max %lu missed, step %.2f deg",
              bind_address_.c_str(), client_port_, controller_ip_.empty() ? "any" : controller_ip_.c_str(),
              enforce_controller_ip_ ? ", enforced" : "", read_timeout_ms_,
              static_cast<unsigned long>(max_missed_), max_step_rad_ / kDeg);
  if (max_corr_rad_ > 0.0) {
    RCLCPP_INFO(logger_, "commands limited to +-%.2f deg around the RSI start position", max_corr_rad_ / kDeg);
  }
  return CallbackReturn::SUCCESS;
}

RsiHardwareInterface::CallbackReturn RsiHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) {
    RCLCPP_FATAL(logger_, "socket: %s", std::system_category().message(errno).c_str());
    return CallbackReturn::ERROR;
  }
  const int one = 1;
  ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  // small receive buffer: we always want the newest packet, never a backlog
  const int rcvbuf = 16 * 1024;
  ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(client_port_));
  if (inet_pton(AF_INET, bind_address_.c_str(), &addr.sin_addr) != 1 ||
      ::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    RCLCPP_FATAL(logger_, "bind %s:%d failed: %s", bind_address_.c_str(), client_port_, std::system_category().message(errno).c_str());
    ::close(fd_);
    fd_ = -1;
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool RsiHardwareInterface::receive(int timeout_ms)
{
  pollfd pfd{fd_, POLLIN, 0};
  if (::poll(&pfd, 1, timeout_ms) <= 0) {
    return false;
  }
  bool got = false;
  // drain: keep only the newest packet so we never answer a stale cycle
  while (true) {
    sockaddr_in from{};
    socklen_t from_len = sizeof(from);
    const ssize_t n = ::recvfrom(fd_, rx_.data(), RSI_MAX_PACKET, MSG_DONTWAIT,
                                 reinterpret_cast<sockaddr *>(&from), &from_len);
    if (n <= 0) {
      break;
    }
    if (enforce_controller_ip_ && from.sin_addr.s_addr != controller_addr_.s_addr) {
      stats_.foreign++;
      last_foreign_ = from.sin_addr;  // reported if no packet from controller_ip ever arrives
      continue;
    }
    rsi_state_t s;
    if (rsi_parse_state(rx_.data(), static_cast<size_t>(n), &s) != RSI_OK) {
      stats_.malformed++;
      continue;
    }
    state_ = s;
    peer_ = from;
    have_peer_ = true;
    got = true;
  }
  return got;
}

RsiHardwareInterface::CallbackReturn RsiHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(logger_, "waiting up to %.1f s for the first RSI packet (start the RSI program on the KR C4)",
              activate_timeout_s_);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(activate_timeout_s_);
  while (!receive(100)) {
    if (std::chrono::steady_clock::now() > deadline) {
      char foreign[INET_ADDRSTRLEN] = "-";
      if (stats_.foreign > 0) inet_ntop(AF_INET, &last_foreign_, foreign, sizeof(foreign));
      RCLCPP_FATAL(logger_,
                   "no RSI packet from %s within %.1f s (%lu packets from other senders, last %s: if that is "
                   "the controller, launch with controller_ip:=%s)",
                   controller_ip_.empty() ? "any sender" : controller_ip_.c_str(), activate_timeout_s_,
                   static_cast<unsigned long>(stats_.foreign), foreign, foreign);
      return CallbackReturn::ERROR;
    }
  }
  for (size_t i = 0; i < kAxes; ++i) {
    start_[i] = state_.aipos[i] * kDeg;
    pos_[i] = start_[i];
    cmd_[i] = start_[i];
    last_sent_[i] = start_[i];
    vel_[i] = 0.0;
  }
  ipoc_ = prev_ipoc_ = state_.ipoc;
  fresh_ = true;
  consecutive_missed_ = 0;
  last_packet_ns_ = mono_ns();
  stats_ = Stats{};
  // answer the first packet right away with zero correction
  write(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
  RCLCPP_INFO(logger_, "RSI connected: start A1..A6 = %.3f %.3f %.3f %.3f %.3f %.3f deg",
              state_.aipos[0], state_.aipos[1], state_.aipos[2], state_.aipos[3], state_.aipos[4], state_.aipos[5]);
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type RsiHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!receive(read_timeout_ms_)) {
    fresh_ = false;
    stats_.missed++;
    consecutive_missed_++;
    stats_.max_consecutive_missed = std::max(stats_.max_consecutive_missed, consecutive_missed_);
    if (consecutive_missed_ >= max_missed_) {
      RCLCPP_ERROR(logger_, "RSI connection lost: %lu consecutive cycles without a packet",
                   static_cast<unsigned long>(consecutive_missed_));
      log_stats("connection lost");
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
  const int64_t now = mono_ns();
  const double period_ms = static_cast<double>(now - last_packet_ns_) / 1e6;
  last_packet_ns_ = now;
  if (stats_.packets > 0) {
    stats_.period_min_ms = std::min(stats_.period_min_ms, period_ms);
    stats_.period_max_ms = std::max(stats_.period_max_ms, period_ms);
    stats_.period_sum_ms += period_ms;
  }
  stats_.packets++;
  consecutive_missed_ = 0;

  prev_ipoc_ = ipoc_;
  ipoc_ = state_.ipoc;
  const double dt = ipoc_ > prev_ipoc_ ? static_cast<double>(ipoc_ - prev_ipoc_) / 1000.0 : 0.004;
  for (size_t i = 0; i < kAxes; ++i) {
    const double p = state_.aipos[i] * kDeg;
    vel_[i] = (p - pos_[i]) / dt;
    pos_[i] = p;
  }
  fresh_ = true;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RsiHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!fresh_ || !have_peer_) {
    return hardware_interface::return_type::OK;  // nothing to answer this iteration
  }
  rsi_command_t c{};
  for (size_t i = 0; i < kAxes; ++i) {
    double target = std::isfinite(cmd_[i]) ? cmd_[i] : last_sent_[i];
    double lim = std::clamp(target, lower_[i], upper_[i]);
    if (max_corr_rad_ > 0.0) lim = std::clamp(lim, start_[i] - max_corr_rad_, start_[i] + max_corr_rad_);
    const double stepped = std::clamp(lim, last_sent_[i] - max_step_rad_, last_sent_[i] + max_step_rad_);
    if (stepped != target) {
      stats_.clamped++;
    }
    last_sent_[i] = stepped;
    c.ak[i] = (stepped - start_[i]) / kDeg;
  }
  c.stop = -1;  // no <Stop> element: the proven ROS-Industrial format; stopping is done by the controller
  c.ipoc = ipoc_;
  const int n = rsi_build_command(tx_.data(), tx_.size(), sen_type_.c_str(), &c);
  if (n > 0) {
    ::sendto(fd_, tx_.data(), static_cast<size_t>(n), 0, reinterpret_cast<const sockaddr *>(&peer_), sizeof(peer_));
  }
  fresh_ = false;
  return hardware_interface::return_type::OK;
}

void RsiHardwareInterface::log_stats(const char * when) const
{
  const double mean = stats_.packets > 1 ? stats_.period_sum_ms / static_cast<double>(stats_.packets - 1) : 0.0;
  RCLCPP_INFO(logger_,
              "RSI stats (%s): packets %lu missed %lu (max consecutive %lu) malformed %lu foreign %lu "
              "clamped %lu period ms min %.3f mean %.3f max %.3f",
              when, static_cast<unsigned long>(stats_.packets), static_cast<unsigned long>(stats_.missed),
              static_cast<unsigned long>(stats_.max_consecutive_missed), static_cast<unsigned long>(stats_.malformed),
              static_cast<unsigned long>(stats_.foreign), static_cast<unsigned long>(stats_.clamped),
              stats_.packets > 1 ? stats_.period_min_ms : 0.0, mean, stats_.period_max_ms);
}

RsiHardwareInterface::CallbackReturn RsiHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  log_stats("deactivate");
  return CallbackReturn::SUCCESS;
}

RsiHardwareInterface::CallbackReturn RsiHardwareInterface::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RsiHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < kAxes; ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_[i]);
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> RsiHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < kAxes; ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &cmd_[i]);
  }
  return out;
}

}  // namespace kr3_rsi

PLUGINLIB_EXPORT_CLASS(kr3_rsi::RsiHardwareInterface, hardware_interface::SystemInterface)
