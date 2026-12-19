#include "diode_arm_hardware/serial_system.hpp"
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <poll.h>
#include <random>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <pluginlib/class_list_macros.hpp>

namespace diode_arm_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
SerialSystem::~SerialSystem() {closePort();}
CallbackReturn SerialSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  try {
    port_ = info.hardware_parameters.at("port");
    baud_ = std::stoi(info.hardware_parameters.at("baud"));
    const auto enabled = info.hardware_parameters.at("enable_commands");
    if (enabled != "true" && enabled != "false") {throw std::runtime_error("invalid enable_commands");}
    enable_ = enabled == "true";
    if (info.joints.size() != wire::JOINTS || port_.empty()) {throw std::runtime_error("invalid joints/port");}
    const auto expected = wire::names();
    for (std::size_t i = 0; i < wire::JOINTS; ++i) {
      const auto & joint = info.joints[i];
      if (joint.name != expected[i] || joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != "position" || joint.state_interfaces.size() != 2 ||
        joint.state_interfaces[0].name != "position" || joint.state_interfaces[1].name != "velocity")
      {throw std::runtime_error("joint/interface order mismatch");}
      lower_[i] = std::stod(joint.parameters.at("min_position"));
      upper_[i] = std::stod(joint.parameters.at("max_position"));
      max_velocity_[i] = std::stod(joint.parameters.at("max_velocity"));
      if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i] ||
        !std::isfinite(max_velocity_[i]) || max_velocity_[i] <= 0)
      {throw std::runtime_error("invalid joint bounds");}
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Serial configuration: %s", e.what()); return CallbackReturn::ERROR;
  }
  position_.fill(std::numeric_limits<double>::quiet_NaN());
  velocity_ = command_ = last_command_ = position_;
  return CallbackReturn::SUCCESS;
}
std::vector<hardware_interface::StateInterface> SerialSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out; const auto names = wire::names();
  for (std::size_t i = 0; i < wire::JOINTS; ++i) {
    out.emplace_back(names[i], "position", &position_[i]);
    out.emplace_back(names[i], "velocity", &velocity_[i]);
  }
  return out;
}
std::vector<hardware_interface::CommandInterface> SerialSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out; const auto names = wire::names();
  for (std::size_t i = 0; i < wire::JOINTS; ++i) {out.emplace_back(names[i], "position", &command_[i]);}
  return out;
}
CallbackReturn SerialSystem::on_configure(const rclcpp_lifecycle::State &)
{
  closePort();
  speed_t speed;
  switch (baud_) {
    case 115200: speed = B115200; break;
    case 230400: speed = B230400; break;
    case 460800: speed = B460800; break;
    case 921600: speed = B921600; break;
    default: RCLCPP_ERROR(get_logger(), "Unsupported baud"); return CallbackReturn::ERROR;
  }
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) != 0) {closePort(); return CallbackReturn::ERROR;}
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {closePort(); return CallbackReturn::ERROR;}
  cfmakeraw(&tty); cfsetispeed(&tty, speed); cfsetospeed(&tty, speed);
  tty.c_cflag |= CLOCAL | CREAD; tty.c_cflag &= ~(CRTSCTS | PARENB | CSTOPB);
  tty.c_cc[VMIN] = 0; tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0 || tcflush(fd_, TCIOFLUSH) != 0) {
    closePort(); return CallbackReturn::ERROR;
  }
  parser_ = wire::Parser{}; failed_ = ack_ = have_state_ = have_sent_ = have_accepted_ = false;
  flags_ = fault_code_ = 0; tx_seq_ = rx_seq_ = 0;
  std::random_device random; do {session_ = random();} while (session_ == 0);
  if (!send(wire::HELLO)) {closePort(); return CallbackReturn::ERROR;}
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  while (Clock::now() < deadline && !(ack_ && have_state_)) {
    if (!receive()) {closePort(); return CallbackReturn::ERROR;}
    pollfd pfd{fd_, POLLIN, 0}; ::poll(&pfd, 1, 10);
  }
  if (!ack_ || !have_state_ || fault_code_ || (flags_ & wire::ESTOP) || !(flags_ & wire::READY) ||
    (flags_ & wire::ENABLED))
  {RCLCPP_ERROR(get_logger(), "Handshake failed or MCU not safely stopped/ready"); closePort(); return CallbackReturn::ERROR;}
  command_ = last_command_ = position_;
  RCLCPP_INFO(get_logger(), "Serial feedback ready; commands %s", enable_ ? "explicitly enabled" : "DISABLED (read-only)");
  return CallbackReturn::SUCCESS;
}
bool SerialSystem::send(uint8_t type, const std::vector<uint8_t> & payload)
{
  if (fd_ < 0) {return false;}
  const auto bytes = wire::encode({type, session_, ++tx_seq_, payload});
  const auto count = ::write(fd_, bytes.data(), bytes.size());
  // Never queue a new command behind a partial write. Fault and let MCU watchdog stop.
  return count == static_cast<ssize_t>(bytes.size());
}
bool SerialSystem::receive()
{
  uint8_t bytes[2048];
  // Bound each update even if the device floods the port.
  for (int pass = 0; pass < 8; ++pass) {
    const auto size = ::read(fd_, bytes, sizeof(bytes));
    if (size < 0 && errno == EINTR) {continue;}
    if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {return true;}
    if (size < 0) {return false;}
    if (size == 0) {return true;}
    for (const auto & f : parser_.feed(bytes, size)) {
      if (f.session != session_) {continue;}
      if (f.type == wire::HELLO_ACK && f.payload.size() == 3 && f.payload[0] == wire::JOINTS &&
        wire::u16(f.payload.data() + 1) == 100 && !ack_)
      {ack_ = true; rx_seq_ = f.sequence; continue;}
      if (!ack_ || f.type != wire::STATE || !wire::newer(f.sequence, rx_seq_) ||
        f.payload.size() != 12 + wire::JOINTS * 8) {continue;}
      auto pos = position_, vel = velocity_;
      const auto * p = f.payload.data();
      const auto flags = wire::u16(p + 8), error = wire::u16(p + 10);
      if (flags & ~uint16_t(15)) {return false;}
      for (std::size_t i = 0; i < wire::JOINTS; ++i) {
        pos[i] = wire::f32(p + 12 + i*8);
        vel[i] = wire::f32(p + 16 + i*8);
        if (!std::isfinite(pos[i]) || pos[i] < lower_[i] - 1e-6 || pos[i] > upper_[i] + 1e-6 ||
          ((flags & wire::VELOCITY_VALID) && (!std::isfinite(vel[i]) || std::abs(vel[i]) > max_velocity_[i] * 1.2)))
        {return false;}
        if (!(flags & wire::VELOCITY_VALID)) {vel[i] = std::numeric_limits<double>::quiet_NaN();}
      }
      const uint32_t accepted = wire::u32(p + 4);
      if (have_sent_ && (!have_accepted_ || wire::newer(accepted, accepted_seq_)) &&
        !wire::newer(accepted, sent_seq_) && (accepted == sent_seq_ || wire::newer(accepted, accepted_seq_)))
      {accepted_seq_ = accepted; have_accepted_ = true; last_accept_ = Clock::now();}
      position_ = pos; velocity_ = vel; flags_ = flags; fault_code_ = error;
      rx_seq_ = f.sequence; last_state_ = Clock::now(); have_state_ = true;
    }
  }
  return true;
}
CallbackReturn SerialSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (fd_ < 0 || failed_ || !receive() || !have_state_ ||
    Clock::now() - last_state_ > std::chrono::milliseconds(100) || fault_code_ ||
    (flags_ & wire::ESTOP) || !(flags_ & wire::READY)) {return CallbackReturn::ERROR;}
  command_ = last_command_ = position_;
  if (enable_) {
    if (!send(wire::ENABLE)) {return CallbackReturn::ERROR;}
    const auto end = Clock::now() + std::chrono::milliseconds(300);
    while (Clock::now() < end && !(flags_ & wire::ENABLED)) {
      if (!receive()) {return CallbackReturn::ERROR;}
      pollfd pfd{fd_, POLLIN, 0}; ::poll(&pfd, 1, 5);
    }
    if (!(flags_ & wire::ENABLED) || fault_code_ || (flags_ & wire::ESTOP)) {
      send(wire::STOP); return CallbackReturn::ERROR;
    }
  }
  active_ = true; last_write_ = Clock::now(); return CallbackReturn::SUCCESS;
}
hardware_interface::return_type SerialSystem::fault(const char * reason)
{
  if (!failed_) {RCLCPP_ERROR(get_logger(), "Serial motion stopped: %s; manual reactivation required", reason);}
  failed_ = true; active_ = false; send(wire::STOP); return return_type::ERROR;
}
return_type SerialSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (failed_ || fd_ < 0) {return return_type::ERROR;}
  if (!receive()) {return fault("I/O or invalid feedback");}
  if (!have_state_ || Clock::now() - last_state_ > std::chrono::milliseconds(100)) {
    return fault("feedback timeout");
  }
  if (fault_code_ || (flags_ & wire::ESTOP) || !(flags_ & wire::READY) ||
    (active_ && enable_ && !(flags_ & wire::ENABLED))) {return fault("MCU not ready, stopped or faulted");}
  if (have_sent_ && Clock::now() - (have_accepted_ ? last_accept_ : first_command_) >
    std::chrono::milliseconds(100)) {return fault("command acknowledgement timeout");}
  return return_type::OK;
}
return_type SerialSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (failed_) {return return_type::ERROR;}
  if (!active_ || !enable_) {return return_type::OK;}
  const auto now = Clock::now();
  if (now - last_state_ > std::chrono::milliseconds(100) ||
    now - last_write_ > std::chrono::milliseconds(100)) {return fault("missed update deadline");}
  const double dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0 || dt > .1) {return fault("invalid update period");}
  std::vector<uint8_t> payload; wire::put16(payload, 100); wire::put16(payload, 0);
  for (std::size_t i = 0; i < wire::JOINTS; ++i) {
    if (!std::isfinite(command_[i]) || command_[i] < lower_[i] || command_[i] > upper_[i] ||
      std::abs(command_[i] - last_command_[i]) > max_velocity_[i] * std::min(dt, .05) + 1e-5 ||
      std::abs(command_[i] - position_[i]) > (i < 15 ? .20 : .005))
    {return fault("position, speed or tracking limit");}
    wire::putFloat(payload, command_[i]);
    wire::putFloat(payload, 0.f);  // Optional velocity feed-forward not used by position controllers.
  }
  if (!send(wire::COMMAND, payload)) {return fault("command transmit incomplete");}
  sent_seq_ = tx_seq_;
  if (!have_sent_) {first_command_ = now; have_sent_ = true;}
  last_write_ = now; last_command_ = command_; return return_type::OK;
}
CallbackReturn SerialSystem::on_deactivate(const rclcpp_lifecycle::State &)
{active_ = false; const bool ok = send(wire::STOP); return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;}
void SerialSystem::closePort()
{
  if (fd_ >= 0) {if (active_) {send(wire::STOP);} ::close(fd_); fd_ = -1;}
  active_ = false;
}
CallbackReturn SerialSystem::on_cleanup(const rclcpp_lifecycle::State &)
{closePort(); return CallbackReturn::SUCCESS;}
CallbackReturn SerialSystem::on_error(const rclcpp_lifecycle::State &)
{send(wire::STOP); closePort(); return CallbackReturn::SUCCESS;}
}
PLUGINLIB_EXPORT_CLASS(diode_arm_hardware::SerialSystem, hardware_interface::SystemInterface)
