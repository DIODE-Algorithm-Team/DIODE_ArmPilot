#pragma once
#include <chrono>
#include <limits>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include "diode_arm_hardware/protocol.hpp"

namespace diode_arm_hardware
{
class SerialSystem : public hardware_interface::SystemInterface
{
public:
  ~SerialSystem() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Clock = std::chrono::steady_clock;
  bool send(uint8_t type, const std::vector<uint8_t> & payload = {});
  bool receive();
  void closePort();
  hardware_interface::return_type fault(const char * reason);
  int fd_{-1}, baud_{460800};
  bool enable_{false}, active_{false}, failed_{false}, ack_{false}, have_state_{false};
  bool have_sent_{false}, have_accepted_{false};
  uint32_t session_{0}, tx_seq_{0}, rx_seq_{0}, sent_seq_{0}, accepted_seq_{0};
  uint16_t flags_{0}, fault_code_{0};
  std::string port_;
  wire::Parser parser_;
  std::array<double, wire::JOINTS> position_{}, velocity_{}, command_{}, last_command_{};
  std::array<double, wire::JOINTS> lower_{}, upper_{}, max_velocity_{};
  Clock::time_point last_state_{}, last_write_{}, first_command_{}, last_accept_{};
};
}
