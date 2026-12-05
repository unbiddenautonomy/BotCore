// Modbus ASCII framing: ':' then hex pairs (slave, function, data..., LRC), then CR LF.
// The RMCS-2303 speaks this variant, which libmodbus does not, so it lives here.
#ifndef BB_HARDWARE__MODBUS_ASCII_HPP_
#define BB_HARDWARE__MODBUS_ASCII_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace bb_hardware::modbus_ascii
{

constexpr uint8_t kReadHoldingRegisters = 0x03;
constexpr uint8_t kWriteSingleRegister = 0x06;

struct Frame
{
  uint8_t slave{0};
  uint8_t function{0};
  std::vector<uint8_t> data;
};

// Longitudinal redundancy check: the two's complement of the byte sum.
uint8_t lrc(const std::vector<uint8_t> & bytes);

// A request with two 16-bit fields: (address, value) to write, or (address, count) to read.
std::string encode(uint8_t slave, uint8_t function, uint16_t first, uint16_t second);

// Parses one line, with or without the trailing CR LF. Empty on bad characters or a bad LRC.
std::optional<Frame> decode(const std::string & line);

// The registers in a read reply, or empty if the reply is malformed or an exception.
std::optional<std::vector<uint16_t>> registers(const Frame & reply, uint16_t count);

}  // namespace bb_hardware::modbus_ascii

#endif  // BB_HARDWARE__MODBUS_ASCII_HPP_
