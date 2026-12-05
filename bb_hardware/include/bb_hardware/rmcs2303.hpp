// One RMCS-2303 drive on a shared serial line, in its digital speed mode.
//
// Register map, from Rhino's own Arduino library (RMCS2303drive), to be confirmed on the
// bench in phase 2:
//   2      control: 257 run forward, 265 run reverse, 256/264 stop, 260/268 brake
//   12     acceleration
//   14     speed setpoint, unsigned, in the drive's speed unit
//   20-21  encoder position, 32-bit signed, low word first
//   24     measured speed, 16-bit signed
#ifndef BB_HARDWARE__RMCS2303_HPP_
#define BB_HARDWARE__RMCS2303_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "bb_hardware/serial_port.hpp"

namespace bb_hardware
{

namespace rmcs2303
{
constexpr uint16_t kControlRegister = 2;
constexpr uint16_t kAccelerationRegister = 12;
constexpr uint16_t kSpeedRegister = 14;
constexpr uint16_t kPositionRegister = 20;
constexpr uint16_t kSpeedFeedbackRegister = 24;
constexpr uint16_t kRunForward = 257;
constexpr uint16_t kRunReverse = 265;
constexpr uint16_t kBrakeForward = 260;
constexpr uint16_t kBrakeReverse = 268;
}  // namespace rmcs2303

class Rmcs2303
{
public:
  Rmcs2303(SerialPort & port, uint8_t slave, std::chrono::milliseconds reply_timeout);

  // A signed speed in drive units. Changes the run direction only when the sign changes.
  bool set_speed(int32_t speed);
  // Speed zero, then the brake, in the last direction.
  bool brake();
  bool set_acceleration(uint16_t value);
  std::optional<int32_t> position();
  std::optional<int16_t> measured_speed();

private:
  bool write_register(uint16_t address, uint16_t value);
  std::optional<std::vector<uint16_t>> read_registers(uint16_t address, uint16_t count);

  SerialPort & port_;
  uint8_t slave_;
  std::chrono::milliseconds reply_timeout_;
  int direction_{0};  // 0 until the first run command, then +1 or -1.
};

}  // namespace bb_hardware

#endif  // BB_HARDWARE__RMCS2303_HPP_
