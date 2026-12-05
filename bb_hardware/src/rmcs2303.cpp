#include "bb_hardware/rmcs2303.hpp"

#include <cstdlib>
#include <string>
#include <vector>

#include "bb_hardware/modbus_ascii.hpp"

namespace bb_hardware
{

namespace mb = modbus_ascii;

Rmcs2303::Rmcs2303(SerialPort & port, uint8_t slave, std::chrono::milliseconds reply_timeout)
: port_(port), slave_(slave), reply_timeout_(reply_timeout)
{
}

bool Rmcs2303::write_register(uint16_t address, uint16_t value)
{
  const std::string request = mb::encode(slave_, mb::kWriteSingleRegister, address, value);
  port_.discard_input();
  if (!port_.write(request)) {
    return false;
  }
  // A write is answered by an echo of the request.
  const auto line = port_.read_line(reply_timeout_);
  if (!line) {
    return false;
  }
  const auto reply = mb::decode(*line);
  const auto sent = mb::decode(request);
  return reply && sent && reply->slave == slave_ &&
         reply->function == mb::kWriteSingleRegister && reply->data == sent->data;
}

std::optional<std::vector<uint16_t>> Rmcs2303::read_registers(uint16_t address, uint16_t count)
{
  port_.discard_input();
  if (!port_.write(mb::encode(slave_, mb::kReadHoldingRegisters, address, count))) {
    return std::nullopt;
  }
  const auto line = port_.read_line(reply_timeout_);
  if (!line) {
    return std::nullopt;
  }
  const auto reply = mb::decode(*line);
  if (!reply || reply->slave != slave_) {
    return std::nullopt;
  }
  return mb::registers(*reply, count);
}

bool Rmcs2303::set_speed(int32_t speed)
{
  const int direction = speed > 0 ? 1 : (speed < 0 ? -1 : direction_);
  if (direction != 0 && direction != direction_) {
    if (!write_register(
        rmcs2303::kControlRegister,
        direction > 0 ? rmcs2303::kRunForward : rmcs2303::kRunReverse))
    {
      return false;
    }
    direction_ = direction;
  }
  const uint32_t magnitude = static_cast<uint32_t>(std::abs(speed));
  return write_register(
    rmcs2303::kSpeedRegister, static_cast<uint16_t>(magnitude > 0xFFFF ? 0xFFFF : magnitude));
}

bool Rmcs2303::brake()
{
  const bool stopped = write_register(rmcs2303::kSpeedRegister, 0);
  const bool braked = write_register(
    rmcs2303::kControlRegister,
    direction_ < 0 ? rmcs2303::kBrakeReverse : rmcs2303::kBrakeForward);
  // The next run command must set the direction again.
  direction_ = 0;
  return stopped && braked;
}

bool Rmcs2303::set_acceleration(uint16_t value)
{
  return write_register(rmcs2303::kAccelerationRegister, value);
}

std::optional<int32_t> Rmcs2303::position()
{
  const auto words = read_registers(rmcs2303::kPositionRegister, 2);
  if (!words) {
    return std::nullopt;
  }
  const uint32_t raw = (static_cast<uint32_t>((*words)[1]) << 16) | (*words)[0];
  return static_cast<int32_t>(raw);
}

std::optional<int16_t> Rmcs2303::measured_speed()
{
  const auto words = read_registers(rmcs2303::kSpeedFeedbackRegister, 1);
  if (!words) {
    return std::nullopt;
  }
  return static_cast<int16_t>((*words)[0]);
}

}  // namespace bb_hardware
