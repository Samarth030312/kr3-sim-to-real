// ros2_control hardware interface for the KR C4 over KUKA RSI (L2 with kr3_rsi_sim, L3 real).
//
// The controller is the clock: read() blocks on the UDP socket (up to read_timeout_ms) until
// the next RSI state packet arrives, so the controller_manager loop runs packet-driven and
// every packet is answered by write() in the same iteration with the echoed IPOC.
// Safety layer 3: commands are clamped to the URDF joint limits and to a maximum step per
// cycle. After max_missed consecutive cycles without a packet read() returns ERROR, which
// makes the controller_manager deactivate the hardware - joint states stop and the cell
// supervisor's watchdog goes to FAULT.
//
// Hardware parameters (ros2_control tag):
//   client_port (59152)          UDP port the controller sends to (RSI Ethernet XML)
//   bind_address (0.0.0.0)       local address to bind
//   controller_ip ("")           accept packets only from this address if enforce_controller_ip
//   enforce_controller_ip (false)
//   read_timeout_ms (8)          max wait for one packet
//   max_missed (25)              consecutive missed packets before ERROR (100 ms at 4 ms)
//   max_step_deg (1.0)           max commanded change per cycle [deg] (250 deg/s at 4 ms)
//   activate_timeout_s (10)      wait for the first packet in on_activate
//   sen_type (ImFree)            Type attribute of the <Sen> reply
#pragma once

#include <netinet/in.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "kr3_rsi/rsi_protocol.h"

namespace kr3_rsi
{

class RsiHardwareInterface : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  struct Stats
  {
    uint64_t packets{0}, missed{0}, malformed{0}, foreign{0}, clamped{0};
    uint64_t max_consecutive_missed{0};
    double period_min_ms{1e9}, period_max_ms{0.0}, period_sum_ms{0.0};
  };
  const Stats & stats() const { return stats_; }

private:
  static constexpr size_t kAxes = RSI_NUM_AXES;

  // Receive the newest pending packet (drains the socket). Returns true on a valid packet.
  bool receive(int timeout_ms);
  void log_stats(const char * when) const;

  rclcpp::Logger logger_{rclcpp::get_logger("kr3_rsi.RsiHardwareInterface")};

  // parameters
  int client_port_{59152};
  std::string bind_address_{"0.0.0.0"};
  std::string controller_ip_;
  bool enforce_controller_ip_{false};
  int read_timeout_ms_{8};
  uint64_t max_missed_{25};
  double max_step_rad_{0.0};
  double max_corr_rad_{0.0};  // |command - start| limit (AXISCORR envelope), 0 = off
  in_addr last_foreign_{};    // last sender rejected by the controller_ip filter
  double activate_timeout_s_{10.0};
  std::string sen_type_{"ImFree"};

  // joint data (radians)
  std::array<double, kAxes> pos_{}, vel_{}, cmd_{}, last_sent_{}, start_{};
  std::array<double, kAxes> lower_{}, upper_{};

  // socket and current cycle
  int fd_{-1};
  in_addr controller_addr_{};
  sockaddr_in peer_{};
  bool have_peer_{false};
  bool fresh_{false};
  uint64_t ipoc_{0}, prev_ipoc_{0};
  uint64_t consecutive_missed_{0};
  std::array<char, RSI_MAX_PACKET + 1> rx_{};
  std::array<char, RSI_MAX_PACKET + 1> tx_{};
  rsi_state_t state_{};
  Stats stats_{};
  int64_t last_packet_ns_{0};
};

}  // namespace kr3_rsi
