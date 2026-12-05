#include "bb_hardware/rmcs2303_base.hpp"

#include <cmath>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace bb_hardware
{
namespace
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

rclcpp::Logger logger()
{
  return rclcpp::get_logger("Rmcs2303Base");
}

double number(
  const std::unordered_map<std::string, std::string> & parameters, const std::string & name,
  double fallback)
{
  const auto it = parameters.find(name);
  if (it == parameters.end()) {
    return fallback;
  }
  try {
    size_t used = 0;
    const double value = std::stod(it->second, &used);
    if (used == it->second.size()) {
      return value;
    }
  } catch (const std::exception &) {
  }
  throw std::invalid_argument(name + " is not a number: '" + it->second + "'");
}

bool flag(
  const std::unordered_map<std::string, std::string> & parameters, const std::string & name,
  bool fallback)
{
  const auto it = parameters.find(name);
  if (it == parameters.end()) {
    return fallback;
  }
  if (it->second == "true" || it->second == "True" || it->second == "1") {return true;}
  if (it->second == "false" || it->second == "False" || it->second == "0") {return false;}
  throw std::invalid_argument(name + " is not true or false: '" + it->second + "'");
}

}  // namespace

BaseConfig parse_config(const std::unordered_map<std::string, std::string> & parameters)
{
  BaseConfig config;
  const auto port = parameters.find("serial_port");
  if (port != parameters.end()) {
    config.serial_port = port->second;
  }
  config.baud = static_cast<int>(number(parameters, "baud", config.baud));
  const double left = number(parameters, "left_slave_id", config.slave_ids[0]);
  const double right = number(parameters, "right_slave_id", config.slave_ids[1]);
  if (left < 1 || left > 247 || right < 1 || right > 247 || left == right) {
    throw std::invalid_argument("slave ids must differ and lie in 1..247");
  }
  config.slave_ids = {static_cast<uint8_t>(left), static_cast<uint8_t>(right)};
  config.signs = {
    flag(parameters, "left_reversed", false) ? -1 : 1,
    flag(parameters, "right_reversed", true) ? -1 : 1};
  config.speed_units_per_rad_s =
    number(parameters, "speed_units_per_rad_s", config.speed_units_per_rad_s);
  config.counts_per_rev = number(parameters, "counts_per_rev", config.counts_per_rev);
  config.command_timeout = number(parameters, "command_timeout", config.command_timeout);
  config.reply_timeout = std::chrono::milliseconds(
    static_cast<int>(number(parameters, "reply_timeout", 0.05) * 1000.0));
  config.max_failures = static_cast<int>(number(parameters, "max_failures", config.max_failures));
  config.acceleration = static_cast<int>(number(parameters, "acceleration", config.acceleration));
  config.refresh_period = number(parameters, "refresh_period", config.refresh_period);
  if (config.speed_units_per_rad_s <= 0.0 || config.counts_per_rev <= 0.0 ||
    config.command_timeout <= 0.0 || config.reply_timeout.count() <= 0 ||
    config.max_failures < 1 || config.acceleration < 0 || config.acceleration > 0xFFFF)
  {
    throw std::invalid_argument("a scale, timeout or limit is out of range");
  }
  return config;
}

Rmcs2303Base::~Rmcs2303Base()
{
  stop_worker();
}

CallbackReturn Rmcs2303Base::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    config_ = parse_config(info_.hardware_parameters);
  } catch (const std::invalid_argument & e) {
    RCLCPP_FATAL(logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 2) {
    RCLCPP_FATAL(logger(), "expected two wheel joints, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < 2; ++i) {
    const auto & joint = info_.joints[i];
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY ||
      joint.state_interfaces.size() != 2 ||
      joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
      joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        logger(), "joint '%s' needs a velocity command and position, velocity states",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    joints_[i] = joint.name;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Rmcs2303Base::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < 2; ++i) {
    interfaces.emplace_back(joints_[i], hardware_interface::HW_IF_POSITION, &position_[i]);
    interfaces.emplace_back(joints_[i], hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> Rmcs2303Base::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (size_t i = 0; i < 2; ++i) {
    interfaces.emplace_back(joints_[i], hardware_interface::HW_IF_VELOCITY, &command_[i]);
  }
  return interfaces;
}

CallbackReturn Rmcs2303Base::on_configure(const rclcpp_lifecycle::State &)
{
  if (!port_.open(config_.serial_port, config_.baud)) {
    RCLCPP_ERROR(logger(), "cannot open the drive line: %s", port_.error().c_str());
    return CallbackReturn::ERROR;
  }
  position_ = velocity_ = command_ = {0.0, 0.0};
  return CallbackReturn::SUCCESS;
}

CallbackReturn Rmcs2303Base::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_worker();
  port_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Rmcs2303Base::on_activate(const rclcpp_lifecycle::State &)
{
  if (!port_.is_open()) {
    return CallbackReturn::ERROR;
  }
  // Both drives must answer before the base counts as up.
  for (size_t i = 0; i < 2; ++i) {
    Rmcs2303 drive(port_, config_.slave_ids[i], config_.reply_timeout);
    const auto counts = drive.position();
    if (!counts) {
      RCLCPP_ERROR(
        logger(), "drive %u (%s) does not answer on %s", config_.slave_ids[i],
        joints_[i].c_str(), config_.serial_port.c_str());
      return CallbackReturn::ERROR;
    }
    if (config_.acceleration > 0 &&
      !drive.set_acceleration(static_cast<uint16_t>(config_.acceleration)))
    {
      RCLCPP_ERROR(logger(), "drive %u refused the acceleration", config_.slave_ids[i]);
      return CallbackReturn::ERROR;
    }
  }
  command_ = {0.0, 0.0};
  start_worker();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Rmcs2303Base::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_worker();
  return CallbackReturn::SUCCESS;
}

return_type Rmcs2303Base::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  position_ = shared_position_;
  velocity_ = shared_velocity_;
  if (failures_ >= config_.max_failures) {
    RCLCPP_ERROR_THROTTLE(
      logger(), throttle_clock_, 1000,
      "%d drive transactions failed in a row", failures_);
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type Rmcs2303Base::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  shared_command_ = command_;
  command_stamp_ = std::chrono::steady_clock::now();
  return return_type::OK;
}

void Rmcs2303Base::start_worker()
{
  stop_worker();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    failures_ = 0;
    shared_command_ = {0.0, 0.0};
    command_stamp_ = std::chrono::steady_clock::time_point{};
  }
  running_ = true;
  worker_ = std::thread(&Rmcs2303Base::work, this);
}

void Rmcs2303Base::stop_worker()
{
  running_ = false;
  if (worker_.joinable()) {
    worker_.join();
  }
}

void Rmcs2303Base::work()
{
  using clock = std::chrono::steady_clock;
  std::array<Rmcs2303, 2> drives{
    Rmcs2303(port_, config_.slave_ids[0], config_.reply_timeout),
    Rmcs2303(port_, config_.slave_ids[1], config_.reply_timeout)};
  std::array<int32_t, 2> sent{0, 0};
  std::array<clock::time_point, 2> sent_at{};
  std::array<bool, 2> have_sent{false, false};
  std::array<int32_t, 2> last_counts{0, 0};
  std::array<clock::time_point, 2> last_read{};
  std::array<bool, 2> have_counts{false, false};
  const double radians_per_count = 2.0 * M_PI / config_.counts_per_rev;
  const auto timeout = std::chrono::duration<double>(config_.command_timeout);
  const auto refresh = std::chrono::duration<double>(config_.refresh_period);

  while (running_) {
    std::array<double, 2> command;
    clock::time_point stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command = shared_command_;
      stamp = command_stamp_;
    }
    const bool fresh = clock::now() - stamp < timeout;
    int failed = 0;
    for (size_t i = 0; i < 2 && running_; ++i) {
      const double target = fresh && std::isfinite(command[i]) ? command[i] : 0.0;
      const auto units = static_cast<int32_t>(
        std::lround(config_.signs[i] * target * config_.speed_units_per_rad_s));
      const auto now = clock::now();
      if (!have_sent[i] || units != sent[i] || now - sent_at[i] > refresh) {
        if (drives[i].set_speed(units)) {
          sent[i] = units;
          sent_at[i] = now;
          have_sent[i] = true;
        } else {
          have_sent[i] = false;
          ++failed;
        }
      }
      const auto counts = drives[i].position();
      const auto read_at = clock::now();
      if (!counts) {
        ++failed;
        continue;
      }
      double speed = 0.0;
      if (have_counts[i]) {
        const double dt = std::chrono::duration<double>(read_at - last_read[i]).count();
        if (dt > 0.0) {
          // Wrapping subtraction keeps the step right across the 32-bit counter's wrap.
          const auto step = static_cast<int32_t>(
            static_cast<uint32_t>(*counts) - static_cast<uint32_t>(last_counts[i]));
          speed = config_.signs[i] * step * radians_per_count / dt;
        }
      }
      last_counts[i] = *counts;
      last_read[i] = read_at;
      have_counts[i] = true;
      std::lock_guard<std::mutex> lock(mutex_);
      shared_position_[i] = config_.signs[i] * static_cast<double>(*counts) * radians_per_count;
      shared_velocity_[i] = speed;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    failures_ = failed > 0 ? failures_ + failed : 0;
  }
  for (auto & drive : drives) {
    drive.brake();
  }
}

}  // namespace bb_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(bb_hardware::Rmcs2303Base, hardware_interface::SystemInterface)
