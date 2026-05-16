#include "esp32_hardware_interface/esp32_hardware_interface.hpp"

#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <termios.h>
#include <unistd.h>

#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <pluginlib/class_list_macros.hpp>

// Register this class as a ros2_control plugin
PLUGINLIB_EXPORT_CLASS(
  esp32_hardware_interface::ESP32HardwareInterface,
  hardware_interface::SystemInterface)

namespace esp32_hardware_interface
{

// ── Helpers ─────────────────────────────────────────────────────────────────

/** Map a baud-rate integer to a POSIX speed_t constant. */
static speed_t toBaudConstant(int baud)
{
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:     return B115200;
  }
}

/** Read a named parameter from the URDF hardware tag, with a default. */
static std::string param(
  const hardware_interface::HardwareInfo & info,
  const std::string & key,
  const std::string & fallback)
{
  auto it = info.hardware_parameters.find(key);
  return (it != info.hardware_parameters.end()) ? it->second : fallback;
}

// ── Lifecycle ────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn
ESP32HardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ── Validate joint count ───────────────────────────────────────────────
  if (info.joints.size() != NUM_WHEELS) {
    RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
      "Expected %zu joints, got %zu. Check your URDF <ros2_control> tag.",
      NUM_WHEELS, info.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ── Validate each joint has the right interfaces ───────────────────────
  for (const auto & joint : info.joints) {
    // Command: velocity only
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
        "Joint '%s': expected exactly one 'velocity' command interface.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    // State: position + velocity
    bool has_pos = false, has_vel = false;
    for (const auto & si : joint.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION) has_pos = true;
      if (si.name == hardware_interface::HW_IF_VELOCITY)  has_vel = true;
    }
    if (!has_pos || !has_vel) {
      RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
        "Joint '%s': must export both 'position' and 'velocity' state interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // ── Read hardware parameters ───────────────────────────────────────────
  serial_port_      = param(info, "serial_port",     "/dev/ttyUSB0");
  baud_rate_        = std::stoi(param(info, "baud_rate",      "115200"));
  counts_per_rev_   = std::stod(param(info, "counts_per_rev", "748.0"));
  max_wheel_rad_s_  = std::stod(param(info, "max_wheel_rad_s","15.0"));

  // ── Wheel signs — set -1.0 for any wheel whose encoder is physically inverted
  wheel_signs_[0] = std::stod(param(info, "sign_front_left",  "1.0"));
  wheel_signs_[1] = std::stod(param(info, "sign_back_left",   "1.0"));
  wheel_signs_[2] = std::stod(param(info, "sign_front_right", "1.0"));
  wheel_signs_[3] = std::stod(param(info, "sign_back_right",  "1.0"));

  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"),
    "Wheel signs — FL:%.0f  BL:%.0f  FR:%.0f  BR:%.0f",
    wheel_signs_[0], wheel_signs_[1], wheel_signs_[2], wheel_signs_[3]);
  // ── Encoder signs — defaults to wheel_signs_; override independently if encoder is inverted
  encoder_signs_[0] = std::stod(param(info, "enc_sign_front_left",  std::to_string(wheel_signs_[0])));
  encoder_signs_[1] = std::stod(param(info, "enc_sign_back_left",   std::to_string(wheel_signs_[1])));
  encoder_signs_[2] = std::stod(param(info, "enc_sign_front_right", std::to_string(wheel_signs_[2])));
  encoder_signs_[3] = std::stod(param(info, "enc_sign_back_right",  std::to_string(wheel_signs_[3])));
  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"),
    "Encoder signs — FL:%.0f  BL:%.0f  FR:%.0f  BR:%.0f",
    encoder_signs_[0], encoder_signs_[1], encoder_signs_[2], encoder_signs_[3]);




  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"),
    "Initialised — port: %s  baud: %d  counts/rev: %.0f  max_rad_s: %.2f",
    serial_port_.c_str(), baud_rate_, counts_per_rev_, max_wheel_rad_s_);

  // Initialise arrays to zero
  positions_.fill(0.0);
  velocities_.fill(0.0);
  commands_.fill(0.0);
  encoder_counts_.fill(0);
  prev_counts_.fill(0);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
ESP32HardwareInterface::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!openSerial()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"),
    "Serial port %s opened at %d baud.", serial_port_.c_str(), baud_rate_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
ESP32HardwareInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Reset all state
  positions_.fill(0.0);
  velocities_.fill(0.0);
  commands_.fill(0.0);
  encoder_counts_.fill(0);
  prev_counts_.fill(0);
  new_enc_data_ = false;

  // Start the background reader thread
  reader_running_ = true;
  reader_thread_  = std::thread(&ESP32HardwareInterface::serialReaderThread, this);

  // Tell the ESP32 to reset its encoder counters
  writeLine("RESET\n");
  rclcpp::sleep_for(std::chrono::milliseconds(100));

  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"), "Activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
ESP32HardwareInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{

  writeLine("VEL:+00.000,+00.000,+00.000,+00.000\n");
  ::fsync(serial_fd_);

  reader_running_ = false;
  if (reader_thread_.joinable()) {
    reader_thread_.join();
  }

  RCLCPP_INFO(rclcpp::get_logger("ESP32HardwareInterface"), "Deactivated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
ESP32HardwareInterface::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  closeSerial();
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── Interface exports ────────────────────────────────────────────────────────

std::vector<hardware_interface::StateInterface>
ESP32HardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.reserve(NUM_WHEELS * 2);

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &positions_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,  &velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
ESP32HardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.reserve(NUM_WHEELS);

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    command_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &commands_[i]);
  }
  return command_interfaces;
}

// ── Control loop ─────────────────────────────────────────────────────────────

hardware_interface::return_type
ESP32HardwareInterface::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  std::array<int32_t, NUM_WHEELS> counts;
  bool fresh = false;

  {
    std::lock_guard<std::mutex> lock(enc_mutex_);
    if (new_enc_data_) {
      counts       = encoder_counts_;
      new_enc_data_ = false;
      fresh        = true;
    }
  }

  if (!fresh) {
    // No new data this cycle — velocities decay toward zero gracefully
    return hardware_interface::return_type::OK;
  }

  const double dt = period.seconds();
  if (dt <= 0.0) {
    return hardware_interface::return_type::OK;
  }

  const double rads_per_count = (2.0 * M_PI) / counts_per_rev_;

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    const int32_t delta = counts[i] - prev_counts_[i];
    const double  delta_rad = encoder_signs_[i] * delta * rads_per_count;

    positions_[i] += delta_rad;
    velocities_[i] = delta_rad / dt;
    prev_counts_[i] = counts[i];
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
ESP32HardwareInterface::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Clamp commands and format as:  VEL:+01.234,-00.567,+00.891,-01.234\n
  char buf[64];
  std::array<double, NUM_WHEELS> clamped;

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    clamped[i] = wheel_signs_[i] *                                       // ← sign applied
                 std::clamp(commands_[i], -max_wheel_rad_s_, max_wheel_rad_s_);
  }

  std::snprintf(buf, sizeof(buf),
    "VEL:%+07.3f,%+07.3f,%+07.3f,%+07.3f\n",
    clamped[0], clamped[1], clamped[2], clamped[3]);



  if (!writeLine(buf)) {
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("ESP32HardwareInterface"),
      *rclcpp::Clock::make_shared(), 2000, "Serial write failed.");
  }
  return hardware_interface::return_type::OK;
}

// ── Serial implementation ────────────────────────────────────────────────────

bool ESP32HardwareInterface::openSerial()
{
  serial_fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
      "Cannot open %s: %s", serial_port_.c_str(), std::strerror(errno));
    return false;
  }

  termios tty{};
  if (::tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
      "tcgetattr failed: %s", std::strerror(errno));
    closeSerial();
    return false;
  }

  speed_t speed = toBaudConstant(baud_rate_);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  // 8N1, no flow control, raw mode
  ::cfmakeraw(&tty);
  tty.c_cc[VMIN]  = 0;   // non-blocking read
  tty.c_cc[VTIME] = 1;   // 0.1 s timeout

  if (::tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(rclcpp::get_logger("ESP32HardwareInterface"),
      "tcsetattr failed: %s", std::strerror(errno));
    closeSerial();
    return false;
  }

  ::tcflush(serial_fd_, TCIOFLUSH);
  return true;
}

void ESP32HardwareInterface::closeSerial()
{
  if (serial_fd_ >= 0) {
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool ESP32HardwareInterface::writeLine(const std::string & line)
{
  if (serial_fd_ < 0) return false;
  ssize_t n = ::write(serial_fd_, line.c_str(), line.size());
  return n == static_cast<ssize_t>(line.size());
}

/**
 * @brief Background thread: reads bytes from serial, assembles lines,
 *        parses ENC:… messages and updates encoder_counts_ under mutex.
 *
 * Message format:  ENC:+0001234,+0002345,-0003456,+0004567\n
 */
void ESP32HardwareInterface::serialReaderThread()
{
  char buf[256];

  while (reader_running_) {
    if (serial_fd_ < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    ssize_t n = ::read(serial_fd_, buf, sizeof(buf) - 1);
    if (n <= 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    buf[n] = '\0';
    read_buffer_ += buf;

    // Extract complete lines
    std::size_t pos;
    while ((pos = read_buffer_.find('\n')) != std::string::npos) {

      std::string line = read_buffer_.substr(0, pos);
      if (!line.empty() && line.back() == '\r') line.pop_back();

      read_buffer_.erase(0, pos + 1);

      // Only process ENC lines
      if (line.rfind("ENC:", 0) != 0) continue;

      // Parse: ENC:+0001234,+0002345,-0003456,+0004567
      int32_t c[NUM_WHEELS];
      int parsed = std::sscanf(
        line.c_str() + 4,       // skip "ENC:"
        "%d,%d,%d,%d",
        &c[0], &c[1], &c[2], &c[3]);

      if (parsed == static_cast<int>(NUM_WHEELS)) {
        std::lock_guard<std::mutex> lock(enc_mutex_);
        for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
          encoder_counts_[i] = c[i];
        }
        new_enc_data_ = true;
      } else {
        RCLCPP_WARN(rclcpp::get_logger("ESP32HardwareInterface"),
          "Malformed ENC line: '%s'", line.c_str());
      }
    }
  }
}

}  // namespace esp32_hardware_interface
