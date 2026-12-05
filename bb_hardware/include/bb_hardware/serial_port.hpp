// A raw 8N1 serial line (POSIX termios), read one text line at a time.
#ifndef BB_HARDWARE__SERIAL_PORT_HPP_
#define BB_HARDWARE__SERIAL_PORT_HPP_

#include <chrono>
#include <optional>
#include <string>

namespace bb_hardware
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Opens the line raw, 8 data bits, no parity, 1 stop bit. False with error() set on failure.
  bool open(const std::string & path, int baud);
  void close();
  bool is_open() const {return fd_ >= 0;}
  const std::string & error() const {return error_;}

  // Drops anything unread, so a late reply cannot be taken for the next one.
  void discard_input();
  bool write(const std::string & text);
  // Bytes up to and including '\n', or empty after the timeout.
  std::optional<std::string> read_line(std::chrono::milliseconds timeout);

private:
  int fd_{-1};
  std::string error_;
  std::string pending_;
};

}  // namespace bb_hardware

#endif  // BB_HARDWARE__SERIAL_PORT_HPP_
