#include "stepper_hardware/stepper_system.hpp"

#ifndef _WIN32
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#endif

#include <cstdio>
#include <cstring>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace stepper_hardware
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr auto kStaleAfter = std::chrono::seconds(2);

// Winsock needs one-time global init; POSIX needs nothing.
bool ensure_sockets_ready()
{
#ifdef _WIN32
  static const bool initialized = [] {
    WSADATA data;
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  return initialized;
#else
  return true;
#endif
}

bool make_nonblocking(socket_t fd)
{
#ifdef _WIN32
  u_long mode = 1;
  return ::ioctlsocket(fd, FIONBIO, &mode) == 0;
#else
  const int flags = ::fcntl(fd, F_GETFL, 0);
  return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) >= 0;
#endif
}

void close_native(socket_t fd)
{
#ifdef _WIN32
  ::closesocket(fd);
#else
  ::close(fd);
#endif
}

bool last_error_was_would_block()
{
#ifdef _WIN32
  return ::WSAGetLastError() == WSAEWOULDBLOCK;
#else
  return errno == EAGAIN || errno == EWOULDBLOCK;
#endif
}

std::string last_socket_error()
{
#ifdef _WIN32
  return "winsock error " + std::to_string(::WSAGetLastError());
#else
  return std::strerror(errno);
#endif
}
}  // namespace

StepperSystem::~StepperSystem() { close_socket(); }

rclcpp::Logger StepperSystem::logger() const
{
  return rclcpp::get_logger("StepperSystem");
}

void StepperSystem::close_socket()
{
  if (socket_fd_ != kInvalidSocket) {
    close_native(socket_fd_);
    socket_fd_ = kInvalidSocket;
  }
}

hardware_interface::CallbackReturn StepperSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(logger(), "expected exactly 1 joint, got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  joint_name_ = info_.joints[0].name;

  const auto port_param = info_.hardware_parameters.find("listen_port");
  if (port_param != info_.hardware_parameters.end()) {
    try {
      listen_port_ = std::stoi(port_param->second);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger(), "invalid listen_port '%s': %s",
                   port_param->second.c_str(), e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn StepperSystem::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!ensure_sockets_ready()) {
    RCLCPP_ERROR(logger(), "socket subsystem init failed (WSAStartup)");
    return hardware_interface::CallbackReturn::ERROR;
  }

  close_socket();
  socket_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_fd_ == kInvalidSocket) {
    RCLCPP_ERROR(logger(), "socket() failed: %s", last_socket_error().c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  const int reuse = 1;
  ::setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char *>(&reuse), sizeof(reuse));

  if (!make_nonblocking(socket_fd_)) {
    RCLCPP_ERROR(logger(), "non-blocking mode failed: %s", last_socket_error().c_str());
    close_socket();
    return hardware_interface::CallbackReturn::ERROR;
  }

  sockaddr_in bind_addr{};
  bind_addr.sin_family = AF_INET;
  bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  bind_addr.sin_port = htons(static_cast<uint16_t>(listen_port_));
  if (::bind(socket_fd_, reinterpret_cast<sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
    RCLCPP_ERROR(logger(), "bind(:%d) failed: %s", listen_port_, last_socket_error().c_str());
    close_socket();
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger(), "listening for stepper state on UDP :%d", listen_port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn StepperSystem::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  close_socket();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn StepperSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger(), "activated — command seeds from the first state packet");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn StepperSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> StepperSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.emplace_back(
    joint_name_, hardware_interface::HW_IF_POSITION, &position_state_);
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> StepperSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.emplace_back(
    joint_name_, hardware_interface::HW_IF_POSITION, &position_command_);
  return interfaces;
}

hardware_interface::return_type StepperSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  char buffer[128];
  sockaddr_in sender{};
  socklen_t sender_len = sizeof(sender);
  bool received = false;

  while (true) {
    const auto n = ::recvfrom(socket_fd_, buffer, static_cast<int>(sizeof(buffer) - 1), 0,
                              reinterpret_cast<sockaddr *>(&sender), &sender_len);
    if (n < 0) {
      if (last_error_was_would_block()) {
        break;
      }
      RCLCPP_ERROR(logger(), "recvfrom failed: %s", last_socket_error().c_str());
      return hardware_interface::return_type::ERROR;
    }
    buffer[n] = '\0';

    double pos_deg = 0.0;
    double target_deg = 0.0;
    int is_moving = 0;
    if (std::sscanf(buffer, "S %lf %lf %d", &pos_deg, &target_deg, &is_moving) >= 1) {
      if (!is_device_known_) {
        is_device_known_ = true;
        // Seed the command with the device's actual position so nothing jumps.
        position_command_ = pos_deg * kDegToRad;
        char addr_text[INET_ADDRSTRLEN] = {0};
        ::inet_ntop(AF_INET, &sender.sin_addr, addr_text, sizeof(addr_text));
        RCLCPP_INFO(logger(), "stepper connected from %s:%d",
                    addr_text, ntohs(sender.sin_port));
      }
      device_addr_ = sender;  // follow firmware reboots / port changes
      position_state_ = pos_deg * kDegToRad;
      received = true;
    }
    sender_len = sizeof(sender);
  }

  const auto now = std::chrono::steady_clock::now();
  if (received) {
    last_packet_time_ = now;
    if (is_link_stale_) {
      is_link_stale_ = false;
      RCLCPP_INFO(logger(), "stepper link recovered");
    }
  } else if (is_device_known_ && !is_link_stale_ && now - last_packet_time_ > kStaleAfter) {
    is_link_stale_ = true;
    RCLCPP_WARN(logger(), "no state from the stepper for >2s — is the Wokwi sim running?");
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type StepperSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!is_device_known_) {
    return hardware_interface::return_type::OK;
  }

  char message[48];
  const int len = std::snprintf(message, sizeof(message), "C %.4f",
                                position_command_ * kRadToDeg);
  const auto sent = ::sendto(socket_fd_, message, len, 0,
                             reinterpret_cast<const sockaddr *>(&device_addr_),
                             sizeof(device_addr_));
  if (sent < 0) {
    if (!send_error_logged_) {
      send_error_logged_ = true;
      RCLCPP_WARN(logger(), "sendto failed: %s", last_socket_error().c_str());
    }
  } else {
    send_error_logged_ = false;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace stepper_hardware

PLUGINLIB_EXPORT_CLASS(stepper_hardware::StepperSystem, hardware_interface::SystemInterface)
