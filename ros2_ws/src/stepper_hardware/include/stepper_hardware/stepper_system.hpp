#ifndef STEPPER_HARDWARE__STEPPER_SYSTEM_HPP_
#define STEPPER_HARDWARE__STEPPER_SYSTEM_HPP_

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#endif

#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace stepper_hardware
{

#ifdef _WIN32
using socket_t = SOCKET;
inline constexpr socket_t kInvalidSocket = INVALID_SOCKET;
#else
using socket_t = int;
inline constexpr socket_t kInvalidSocket = -1;
#endif

// ros2_control SystemInterface for one stepper joint reached over WiFi/UDP.
// The firmware sends "S <pos_deg> <target_deg> <moving 0|1>" datagrams to our
// listen port; we reply "C <target_deg>" to wherever the last state came from,
// so the (possibly NAT-ed) device never needs an inbound port.
// Builds on POSIX (macOS/Linux) and Windows (Winsock2).
class StepperSystem : public hardware_interface::SystemInterface
{
public:
  ~StepperSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  rclcpp::Logger logger() const;
  void close_socket();

  int listen_port_ = 8899;
  socket_t socket_fd_ = kInvalidSocket;
  sockaddr_in device_addr_{};
  bool is_device_known_ = false;
  bool is_link_stale_ = false;
  bool send_error_logged_ = false;
  std::chrono::steady_clock::time_point last_packet_time_{};
  std::string joint_name_;
  double position_state_ = 0.0;
  double position_command_ = 0.0;
};

}  // namespace stepper_hardware

#endif  // STEPPER_HARDWARE__STEPPER_SYSTEM_HPP_
