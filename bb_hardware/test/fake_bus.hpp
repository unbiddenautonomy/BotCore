// A pseudo-terminal that answers like RMCS-2303 drives on one line, for tests.
#ifndef FAKE_BUS_HPP_
#define FAKE_BUS_HPP_

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "bb_hardware/modbus_ascii.hpp"

class FakeBus
{
public:
  explicit FakeBus(std::set<uint8_t> slaves)
  : slaves_(std::move(slaves))
  {
    int slave_fd = -1;
    char name[256];
    termios raw{};
    cfmakeraw(&raw);
    if (openpty(&master_, &slave_fd, name, &raw, nullptr) == 0) {
      path_ = name;
      // Keep one slave descriptor open so the master never sees a hang-up between opens.
      keep_slave_ = slave_fd;
      running_ = true;
      thread_ = std::thread([this] {serve();});
    }
  }

  ~FakeBus()
  {
    running_ = false;
    if (thread_.joinable()) {thread_.join();}
    if (master_ >= 0) {::close(master_);}
    if (keep_slave_ >= 0) {::close(keep_slave_);}
  }

  const std::string & path() const {return path_;}

  uint16_t reg(uint8_t slave, uint16_t address)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return registers_[{slave, address}];
  }

  void set_reg(uint8_t slave, uint16_t address, uint16_t value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    registers_[{slave, address}] = value;
  }

  void set_counts(uint8_t slave, int32_t counts)
  {
    const auto raw = static_cast<uint32_t>(counts);
    set_reg(slave, 20, static_cast<uint16_t>(raw & 0xFFFF));
    set_reg(slave, 21, static_cast<uint16_t>(raw >> 16));
  }

  // Every value written to a register of a slave, in order.
  std::vector<uint16_t> writes(uint8_t slave, uint16_t address)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return writes_[{slave, address}];
  }

  void set_silent(bool silent) {silent_ = silent;}

private:
  void serve()
  {
    std::string buffer;
    while (running_) {
      pollfd pfd{master_, POLLIN, 0};
      if (::poll(&pfd, 1, 10) <= 0) {continue;}
      char chunk[256];
      const ssize_t n = ::read(master_, chunk, sizeof(chunk));
      if (n <= 0) {continue;}
      buffer.append(chunk, static_cast<size_t>(n));
      size_t end;
      while ((end = buffer.find('\n')) != std::string::npos) {
        const std::string line = buffer.substr(0, end + 1);
        buffer.erase(0, end + 1);
        answer(line);
      }
    }
  }

  void answer(const std::string & line)
  {
    namespace mb = bb_hardware::modbus_ascii;
    const auto frame = mb::decode(line);
    if (!frame || silent_ || !slaves_.count(frame->slave) || frame->data.size() != 4) {
      return;
    }
    const uint16_t address = static_cast<uint16_t>((frame->data[0] << 8) | frame->data[1]);
    const uint16_t value = static_cast<uint16_t>((frame->data[2] << 8) | frame->data[3]);
    std::string reply;
    if (frame->function == mb::kWriteSingleRegister) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        registers_[{frame->slave, address}] = value;
        writes_[{frame->slave, address}].push_back(value);
      }
      reply = line;  // The drive echoes a write.
    } else if (frame->function == mb::kReadHoldingRegisters) {
      std::vector<uint8_t> bytes{frame->slave, frame->function, static_cast<uint8_t>(value * 2)};
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (uint16_t i = 0; i < value; ++i) {
          const uint16_t word = registers_[{frame->slave, static_cast<uint16_t>(address + i)}];
          bytes.push_back(static_cast<uint8_t>(word >> 8));
          bytes.push_back(static_cast<uint8_t>(word & 0xFF));
        }
      }
      bytes.push_back(mb::lrc(bytes));
      reply = ":";
      static const char * digits = "0123456789ABCDEF";
      for (uint8_t b : bytes) {
        reply.push_back(digits[b >> 4]);
        reply.push_back(digits[b & 0x0F]);
      }
      reply += "\r\n";
    } else {
      return;
    }
    ssize_t ignored = ::write(master_, reply.data(), reply.size());
    (void)ignored;
  }

  std::set<uint8_t> slaves_;
  int master_{-1};
  int keep_slave_{-1};
  std::string path_;
  std::atomic<bool> running_{false};
  std::atomic<bool> silent_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::map<std::pair<uint8_t, uint16_t>, uint16_t> registers_;
  std::map<std::pair<uint8_t, uint16_t>, std::vector<uint16_t>> writes_;
};

#endif  // FAKE_BUS_HPP_
