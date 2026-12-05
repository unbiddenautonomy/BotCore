#include <gtest/gtest.h>

#include <chrono>

#include "bb_hardware/rmcs2303.hpp"
#include "bb_hardware/serial_port.hpp"
#include "fake_bus.hpp"

using bb_hardware::Rmcs2303;
using bb_hardware::SerialPort;
using namespace std::chrono_literals;

TEST(Rmcs2303, SetsDirectionOnlyWhenTheSignChanges)
{
  FakeBus bus({7});
  SerialPort port;
  ASSERT_TRUE(port.open(bus.path(), 9600)) << port.error();
  Rmcs2303 drive(port, 7, 100ms);
  ASSERT_TRUE(drive.set_speed(0));
  EXPECT_TRUE(bus.writes(7, 2).empty());
  ASSERT_TRUE(drive.set_speed(-30));
  ASSERT_TRUE(drive.set_speed(-20));
  ASSERT_TRUE(drive.set_speed(0));
  ASSERT_TRUE(drive.set_speed(12));
  EXPECT_EQ(bus.writes(7, 2), (std::vector<uint16_t>{265, 257}));
  EXPECT_EQ(bus.writes(7, 14), (std::vector<uint16_t>{0, 30, 20, 0, 12}));
}

TEST(Rmcs2303, BrakesInTheLastDirection)
{
  FakeBus bus({7});
  SerialPort port;
  ASSERT_TRUE(port.open(bus.path(), 9600));
  Rmcs2303 drive(port, 7, 100ms);
  ASSERT_TRUE(drive.set_speed(-5));
  ASSERT_TRUE(drive.brake());
  EXPECT_EQ(bus.reg(7, 14), 0);
  EXPECT_EQ(bus.reg(7, 2), 268);
}

TEST(Rmcs2303, ReadsSignedPositionAndSpeed)
{
  FakeBus bus({7});
  SerialPort port;
  ASSERT_TRUE(port.open(bus.path(), 9600));
  Rmcs2303 drive(port, 7, 100ms);
  bus.set_counts(7, -123456);
  bus.set_reg(7, 24, static_cast<uint16_t>(-42));
  EXPECT_EQ(drive.position(), -123456);
  EXPECT_EQ(drive.measured_speed(), -42);
}

TEST(Rmcs2303, ReportsASilentOrMissingDrive)
{
  FakeBus bus({7});
  SerialPort port;
  ASSERT_TRUE(port.open(bus.path(), 9600));
  Rmcs2303 other(port, 9, 50ms);
  EXPECT_FALSE(other.position());
  EXPECT_FALSE(other.set_speed(3));
  Rmcs2303 drive(port, 7, 50ms);
  bus.set_silent(true);
  EXPECT_FALSE(drive.position());
}
