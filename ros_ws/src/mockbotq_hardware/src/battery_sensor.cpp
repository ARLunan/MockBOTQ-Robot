// ros2_control sensor for the MockBOTQ battery.
//
// The INA237 is wired to the MCU, which already sends its readings in /mcu/telemetry. This plugin
// takes voltage and current out of that message and exposes them as state interfaces, so the stock
// battery_state_broadcaster can publish them. It never touches I2C and has no command interfaces.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>

#include "hardware_interface/sensor_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace mockbotq_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

// Layout of /mcu/telemetry: keep in step with fillTelemetry() in sketch.ino and telemetry.py.
constexpr std::size_t kLength = 16;
constexpr std::size_t kVoltage = 13;
constexpr std::size_t kFlags = 14;
constexpr std::size_t kCurrent = 15;
constexpr std::uint32_t kFlagBattValid = 1u << 6;
constexpr std::uint32_t kFlagCurrentOk = 1u << 7;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

class BatterySensor : public hardware_interface::SensorInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SensorInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    const auto & info = get_hardware_info();
    if (info.sensors.size() != 1) {
      RCLCPP_FATAL(get_logger(), "expected exactly one <sensor> in the URDF");
      return CallbackReturn::ERROR;
    }
    prefix_ = info.sensors[0].name + "/";
    try {
      topic_ = info.hardware_parameters.at("telemetry_topic");
      min_v_ = std::stod(info.hardware_parameters.at("minimum_voltage"));
      max_v_ = std::stod(info.hardware_parameters.at("maximum_voltage"));
      timeout_ = std::stod(info.hardware_parameters.at("timeout"));
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "missing or invalid <param> in the URDF: %s", e.what());
      return CallbackReturn::ERROR;
    }
    if (!(max_v_ > min_v_) || !(timeout_ > 0.0)) {
      RCLCPP_FATAL(get_logger(), "need maximum_voltage > minimum_voltage and timeout > 0");
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto node = get_node();
    if (!node) {
      RCLCPP_FATAL(get_logger(), "controller_manager did not provide a hardware node");
      return CallbackReturn::ERROR;
    }
    sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      topic_, rclcpp::QoS(10),
      [this](const std_msgs::msg::Float64MultiArray & msg) {
        if (msg.data.size() != kLength) {
          return;
        }
        const auto flags = static_cast<std::uint32_t>(msg.data[kFlags]);
        std::lock_guard<std::mutex> lock(mutex_);
        voltage_ = (flags & kFlagBattValid) ? msg.data[kVoltage] : kNaN;
        // BatteryState convention: current is negative while discharging.
        current_ = (flags & kFlagCurrentOk) ? -msg.data[kCurrent] : kNaN;
        stamp_ = Clock::now();
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    sub_.reset();
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    double v, i;
    {
      // Never block the control loop: if the callback holds the lock, keep the last values.
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) {
        return return_type::OK;
      }
      const bool fresh = std::chrono::duration<double>(Clock::now() - stamp_).count() < timeout_;
      v = fresh ? voltage_ : kNaN;
      i = fresh ? current_ : kNaN;
    }
    // 0..1, as sensor_msgs/BatteryState defines it.
    const double pct = v == v ? std::clamp((v - min_v_) / (max_v_ - min_v_), 0.0, 1.0) : kNaN;
    set_state(prefix_ + "battery_voltage", v);
    set_state(prefix_ + "battery_current", i);
    set_state(prefix_ + "battery_percentage", pct);
    return return_type::OK;
  }

private:
  std::string prefix_, topic_;
  double min_v_ = 0.0, max_v_ = 0.0, timeout_ = 0.0;
  std::mutex mutex_;
  double voltage_ = kNaN, current_ = kNaN;
  Clock::time_point stamp_{};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
};

}  // namespace mockbotq_hardware

PLUGINLIB_EXPORT_CLASS(mockbotq_hardware::BatterySensor, hardware_interface::SensorInterface)
