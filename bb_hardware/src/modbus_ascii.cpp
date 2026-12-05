#include "bb_hardware/modbus_ascii.hpp"

#include <cstdio>

namespace bb_hardware::modbus_ascii
{
namespace
{

int nibble(char c)
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
  if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
  return -1;
}

void append_hex(std::string & out, uint8_t byte)
{
  static const char * digits = "0123456789ABCDEF";
  out.push_back(digits[byte >> 4]);
  out.push_back(digits[byte & 0x0F]);
}

}  // namespace

uint8_t lrc(const std::vector<uint8_t> & bytes)
{
  uint8_t sum = 0;
  for (uint8_t byte : bytes) {
    sum = static_cast<uint8_t>(sum + byte);
  }
  return static_cast<uint8_t>(-sum);
}

std::string encode(uint8_t slave, uint8_t function, uint16_t first, uint16_t second)
{
  std::vector<uint8_t> bytes{
    slave, function,
    static_cast<uint8_t>(first >> 8), static_cast<uint8_t>(first & 0xFF),
    static_cast<uint8_t>(second >> 8), static_cast<uint8_t>(second & 0xFF)};
  bytes.push_back(lrc(bytes));
  std::string out = ":";
  for (uint8_t byte : bytes) {
    append_hex(out, byte);
  }
  out += "\r\n";
  return out;
}

std::optional<Frame> decode(const std::string & line)
{
  std::string body = line;
  while (!body.empty() && (body.back() == '\r' || body.back() == '\n')) {
    body.pop_back();
  }
  const auto start = body.find(':');
  if (start == std::string::npos) {
    return std::nullopt;
  }
  body = body.substr(start + 1);
  // Slave, function and LRC at least, as whole hex pairs.
  if (body.size() < 6 || body.size() % 2 != 0) {
    return std::nullopt;
  }
  std::vector<uint8_t> bytes;
  for (size_t i = 0; i < body.size(); i += 2) {
    const int high = nibble(body[i]);
    const int low = nibble(body[i + 1]);
    if (high < 0 || low < 0) {
      return std::nullopt;
    }
    bytes.push_back(static_cast<uint8_t>((high << 4) | low));
  }
  const uint8_t check = bytes.back();
  bytes.pop_back();
  if (lrc(bytes) != check) {
    return std::nullopt;
  }
  Frame frame;
  frame.slave = bytes[0];
  frame.function = bytes[1];
  frame.data.assign(bytes.begin() + 2, bytes.end());
  return frame;
}

std::optional<std::vector<uint16_t>> registers(const Frame & reply, uint16_t count)
{
  if (reply.function != kReadHoldingRegisters || reply.data.empty() ||
    reply.data[0] != count * 2 || reply.data.size() != 1u + count * 2u)
  {
    return std::nullopt;
  }
  std::vector<uint16_t> values;
  for (uint16_t i = 0; i < count; ++i) {
    values.push_back(
      static_cast<uint16_t>((reply.data[1 + 2 * i] << 8) | reply.data[2 + 2 * i]));
  }
  return values;
}

}  // namespace bb_hardware::modbus_ascii
