#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "bb_hardware/rmcs2303_base.hpp"
#include "fake_bus.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

using bb_hardware::Rmcs2303Base;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{

hardware_interface::HardwareInfo base_info(const std::string & port)
{
  hardware_interface::HardwareInfo info;
  info.name = "bb_base";
  info.type = "system";
  info.hardware_parameters = {
    {"serial_port", port}, {"baud", "9600"}, {"left_slave_id", "7"},
    {"right_slave_id", "8"}, {"counts_per_rev", "2000"}, {"command_timeout", "0.15"},
    {"reply_timeout", "0.05"}, {"max_failures", "3"}};
  for (const char * name : {"left_wheel_joint", "right_wheel_joint"}) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    joint.type = "joint";
    hardware_interface::InterfaceInfo velocity;
    velocity.name = hardware_interface::HW_IF_VELOCITY;
    hardware_interface::InterfaceInfo position;
    position.name = hardware_interface::HW_IF_POSITION;
    joint.command_interfaces = {velocity};
    joint.state_interfaces = {position, velocity};
    info.joints.push_back(joint);
  }
  return info;
}

// Waits up to a second for a condition the worker thread makes true.
template<typename Condition>
bool eventually(Condition condition)
{
  const auto end = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < end) {
    if (condition()) {return true;}
    std::this_thread::sleep_for(5ms);
  }
  return condition();
}

class BaseTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_FALSE(bus.path().empty());
    ASSERT_EQ(base.on_init(base_info(bus.path())), CallbackReturn::SUCCESS);
    states = base.export_state_interfaces();
    commands = base.export_command_interfaces();
    ASSERT_EQ(states.size(), 4u);
    ASSERT_EQ(commands.size(), 2u);
    ASSERT_EQ(base.on_configure(state), CallbackReturn::SUCCESS);
  }

  void TearDown() override
  {
    base.on_deactivate(state);
    base.on_cleanup(state);
  }

  void command(double left, double right)
  {
    (void)commands[0].set_value(left);
    (void)commands[1].set_value(right);
    ASSERT_EQ(base.write(time, period), return_type::OK);
  }

  double value(size_t i) {return states[i].get_value();}

  FakeBus bus{{7, 8}};
  Rmcs2303Base base;
  rclcpp_lifecycle::State state;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp::Time time{0, 0};
  rclcpp::Duration period{0, 10000000};
};

}  // namespace

TEST(Rmcs2303BaseConfig, ReadsParametersAndRejectsBadOnes)
{
  const auto config = bb_hardware::parse_config(
    {{"left_slave_id", "3"}, {"right_slave_id", "4"}, {"right_reversed", "false"},
      {"speed_units_per_rad_s", "100"}});
  EXPECT_EQ(config.slave_ids[0], 3);
  EXPECT_EQ(config.signs[1], 1);
  EXPECT_DOUBLE_EQ(config.speed_units_per_rad_s, 100.0);
  EXPECT_THROW(
    bb_hardware::parse_config({{"left_slave_id", "5"}, {"right_slave_id", "5"}}),
    std::invalid_argument);
  EXPECT_THROW(bb_hardware::parse_config({{"counts_per_rev", "lots"}}), std::invalid_argument);
  EXPECT_THROW(bb_hardware::parse_config({{"command_timeout", "0"}}), std::invalid_argument);
  EXPECT_THROW(bb_hardware::parse_config({{"left_reversed", "maybe"}}), std::invalid_argument);
}

TEST(Rmcs2303BaseInit, NeedsTwoVelocityWheels)
{
  Rmcs2303Base base;
  auto info = base_info("/dev/null");
  info.joints.pop_back();
  EXPECT_EQ(base.on_init(info), CallbackReturn::ERROR);
  Rmcs2303Base other;
  info = base_info("/dev/null");
  info.joints[0].command_interfaces[0].name = hardware_interface::HW_IF_POSITION;
  EXPECT_EQ(other.on_init(info), CallbackReturn::ERROR);
}

TEST_F(BaseTest, DrivesBothWheelsTheRightWay)
{
  ASSERT_EQ(base.on_activate(state), CallbackReturn::SUCCESS);
  // 2 rad/s is 19.1 output-shaft rpm; the right drive is mounted mirrored.
  ASSERT_TRUE(eventually([&] {
      command(2.0, 2.0);
      return bus.reg(7, 14) == 19 && bus.reg(8, 14) == 19;
    }));
  EXPECT_EQ(bus.reg(7, 2), 257);
  EXPECT_EQ(bus.reg(8, 2), 265);
}

TEST_F(BaseTest, ReportsWheelPositionInRadians)
{
  ASSERT_EQ(base.on_activate(state), CallbackReturn::SUCCESS);
  bus.set_counts(7, 1000);    // half a turn forward
  bus.set_counts(8, 500);     // a quarter turn backward on the mirrored side
  EXPECT_TRUE(eventually([&] {
      base.read(time, period);
      return std::abs(value(0) - M_PI) < 1e-9 && std::abs(value(2) + M_PI / 2.0) < 1e-9;
    }));
}

TEST_F(BaseTest, StopsWhenCommandsStop)
{
  ASSERT_EQ(base.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_TRUE(eventually([&] {
      command(1.0, 1.0);
      return bus.reg(7, 14) > 0 && bus.reg(8, 14) > 0;
    }));
  // No write() for longer than command_timeout (0.15 s): both speeds go to zero.
  const auto silent = std::chrono::steady_clock::now();
  ASSERT_TRUE(eventually([&] {return bus.reg(7, 14) == 0 && bus.reg(8, 14) == 0;}));
  EXPECT_LT(std::chrono::steady_clock::now() - silent, 400ms);
}

TEST_F(BaseTest, BrakesOnDeactivate)
{
  ASSERT_EQ(base.on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_TRUE(eventually([&] {
      command(1.0, 1.0);
      return bus.reg(7, 14) > 0;
    }));
  ASSERT_EQ(base.on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(bus.reg(7, 14), 0);
  EXPECT_EQ(bus.reg(7, 2), 260);
  EXPECT_EQ(bus.reg(8, 2), 268);
}

TEST_F(BaseTest, FailsWhenADriveGoesSilent)
{
  ASSERT_EQ(base.on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(base.read(time, period), return_type::OK);
  bus.set_silent(true);
  EXPECT_TRUE(eventually([&] {return base.read(time, period) == return_type::ERROR;}));
}

TEST(Rmcs2303BaseActivate, RefusesWhenADriveIsMissing)
{
  FakeBus bus({7});  // the right drive (8) is not on the line
  Rmcs2303Base base;
  rclcpp_lifecycle::State state;
  ASSERT_EQ(base.on_init(base_info(bus.path())), CallbackReturn::SUCCESS);
  ASSERT_EQ(base.on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(base.on_activate(state), CallbackReturn::ERROR);
}

TEST(Rmcs2303BaseConfigure, RefusesAMissingPort)
{
  Rmcs2303Base base;
  rclcpp_lifecycle::State state;
  ASSERT_EQ(base.on_init(base_info("/dev/does-not-exist")), CallbackReturn::SUCCESS);
  EXPECT_EQ(base.on_configure(state), CallbackReturn::ERROR);
}
