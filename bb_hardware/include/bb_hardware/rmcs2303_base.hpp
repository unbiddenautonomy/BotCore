// ros2_control system for the two-wheel base on two RMCS-2303 drives sharing one serial line.
//
// The serial line is slow (9600 baud by default, about 35 ms per transaction), so a worker
// thread does all the talking and read()/write() only swap values with it. The worker sends
// zero speed when write() has not been called for command_timeout seconds, brakes both
// wheels when it stops, and read() returns ERROR after max_failures failed transactions in
// a row. The safety controller's relays remain the real stop.
#ifndef BB_HARDWARE__RMCS2303_BASE_HPP_
#define BB_HARDWARE__RMCS2303_BASE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "bb_hardware/rmcs2303.hpp"
#include "bb_hardware/serial_port.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace bb_hardware
{

struct BaseConfig
{
  std::string serial_port{"/dev/ttyUSB0"};
  int baud{9600};
  std::array<uint8_t, 2> slave_ids{7, 8};      // left, right
  std::array<int, 2> signs{1, -1};             // the right wheel is mounted mirrored
  double speed_units_per_rad_s{60.0 / (2.0 * 3.14159265358979)};  // output-shaft RPM
  double counts_per_rev{2000.0};
  double command_timeout{0.15};
  std::chrono::milliseconds reply_timeout{50};
  int max_failures{5};
  int acceleration{0};                          // 0 leaves the drive's own setting
  double refresh_period{0.25};                  // resend an unchanged speed this often
};

class Rmcs2303Base : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Rmcs2303Base)
  ~Rmcs2303Base() override;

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

  const BaseConfig & config() const {return config_;}

private:
  void start_worker();
  void stop_worker();
  void work();

  BaseConfig config_;
  std::array<std::string, 2> joints_;
  std::array<double, 2> position_{0.0, 0.0};
  std::array<double, 2> velocity_{0.0, 0.0};
  std::array<double, 2> command_{0.0, 0.0};

  SerialPort port_;
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::mutex mutex_;
  // Shared with the worker, under mutex_.
  std::array<double, 2> shared_command_{0.0, 0.0};
  std::chrono::steady_clock::time_point command_stamp_{};
  std::array<double, 2> shared_position_{0.0, 0.0};
  std::array<double, 2> shared_velocity_{0.0, 0.0};
  int failures_{0};
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
};

// Reads the hardware parameters; throws std::invalid_argument naming a bad one.
BaseConfig parse_config(const std::unordered_map<std::string, std::string> & parameters);

}  // namespace bb_hardware

#endif  // BB_HARDWARE__RMCS2303_BASE_HPP_
