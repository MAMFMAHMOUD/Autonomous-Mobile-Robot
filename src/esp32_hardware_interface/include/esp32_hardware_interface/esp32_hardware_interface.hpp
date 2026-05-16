#pragma once

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace esp32_hardware_interface
{

/**
 * @brief ros2_control SystemInterface for an ESP32 connected over USB serial.
 *
 * Protocol (newline-terminated ASCII):
 *   ESP32 → Pi  :  ENC:+0001234,+0002345,-0003456,+0004567\n   (cumulative counts)
 *   Pi   → ESP32:  VEL:+01.234,-00.567,+00.891,-01.234\n       (rad/s per wheel)
 *
 * Joint order (matches mecanum_drive_controller convention):
 *   0 = front_left   1 = front_right
 *   2 = rear_left    3 = rear_right
 *
 * Parameters (set in URDF <ros2_control> hardware tag):
 *   serial_port      – e.g. /dev/ttyUSB0
 *   baud_rate        – default 115200
 *   counts_per_rev   – encoder counts per full wheel-shaft revolution
 *                      = PPR × gear_ratio × 2  (half-quad) = 11×34×2 = 748
 *   max_wheel_rad_s  – safety clamp for outgoing commands (default 15.0)
 *   loop_rate_hz     – serial reader thread rate (default 100)
 */
class ESP32HardwareInterface : public hardware_interface::SystemInterface
{
public:
  static constexpr std::size_t NUM_WHEELS = 4;

  // ── Lifecycle ──────────────────────────────────────────────────────────────
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  // ── ros2_control interface exports ─────────────────────────────────────────
  std::vector<hardware_interface::StateInterface>   export_state_interfaces()   override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  // ── Control loop ───────────────────────────────────────────────────────────
  hardware_interface::return_type
  read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type
  write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // ── Serial I/O ─────────────────────────────────────────────────────────────
  bool openSerial();
  void closeSerial();
  bool writeLine(const std::string & line);

  /** Background thread: continuously reads lines from serial, updates
   *  encoder_counts_ under the mutex. */
  void serialReaderThread();

  int         serial_fd_   = -1;
  std::string serial_port_;
  int         baud_rate_   = 115200;

  // Reader thread
  std::thread         reader_thread_;
  std::atomic<bool>   reader_running_{false};
  std::string         read_buffer_;           ///< partial-line accumulator

  // ── Shared encoder state (reader thread → read()) ─────────────────────────
  std::mutex                       enc_mutex_;
  std::array<int32_t, NUM_WHEELS>  encoder_counts_{};   ///< cumulative counts
  bool                             new_enc_data_ = false;

  // ── Joint state visible to ros2_control ───────────────────────────────────
  std::array<double, NUM_WHEELS> positions_{};   ///< rad, integrated
  std::array<double, NUM_WHEELS> velocities_{};  ///< rad/s
  std::array<double, NUM_WHEELS> commands_{};    ///< rad/s  (written by controller)

  // Previous encoder counts used for delta computation in read()
  std::array<int32_t, NUM_WHEELS> prev_counts_{};

  // ── Robot parameters ──────────────────────────────────────────────────────
  double counts_per_rev_   = 748.0;   ///< 11 PPR × 34 gear × 2 (half-quad)
  double max_wheel_rad_s_  = 15.0;    ///< safety clamp

  std::array<double, NUM_WHEELS> wheel_signs_{1.0, 1.0, 1.0, 1.0};
  std::array<double, NUM_WHEELS> encoder_signs_{1.0, 1.0, 1.0, 1.0};

};

}  // namespace esp32_hardware_interface
