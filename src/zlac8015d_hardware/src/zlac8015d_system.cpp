#include "zlac8015d_hardware/zlac8015d_system.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace zlac8015d_hardware
{

hardware_interface::CallbackReturn ZLAC8015DHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Read hardware parameters
  port_name_ = info_.hardware_parameters.at("port_name");
  baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  slave_id_ = std::stoi(info_.hardware_parameters.at("slave_id"));

  // Optional parameters with defaults
  if (info_.hardware_parameters.find("wheel_radius") != info_.hardware_parameters.end()) {
    wheel_radius_ = std::stod(info_.hardware_parameters.at("wheel_radius"));
  } else {
    wheel_radius_ = 0.1;  // Default 10cm radius
  }

  if (info_.hardware_parameters.find("encoder_resolution") != info_.hardware_parameters.end()) {
    encoder_resolution_ = std::stoi(info_.hardware_parameters.at("encoder_resolution"));
  } else {
    encoder_resolution_ = 4096;  // Default encoder resolution
  }

  // Fake mode for testing without hardware
  if (info_.hardware_parameters.find("fake_mode") != info_.hardware_parameters.end()) {
    std::string fake_mode_str = info_.hardware_parameters.at("fake_mode");
    fake_mode_ = (fake_mode_str == "true" || fake_mode_str == "1");
  } else {
    fake_mode_ = false;
  }

  // Initialize storage for joints
  hw_commands_velocity_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_position_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_velocity_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

  // Store joint names
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    joint_names_.push_back(joint.name);
  }

  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Successfully initialized!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ZLAC8015DHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Configuring...");

  // Create driver instance
  driver_ = std::make_unique<ZLAC8015DDriver>();

  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Successfully configured!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ZLAC8015DHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string joint_name = joint_names_[i];

    // Export position state interface
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      joint_name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]));

    // Export velocity state interface
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      joint_name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocity_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ZLAC8015DHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string joint_name = joint_names_[i];

    // Export velocity command interface
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      joint_name, hardware_interface::HW_IF_VELOCITY, &hw_commands_velocity_[i]));
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn ZLAC8015DHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Activating...");

  if (fake_mode_) {
    RCLCPP_WARN(
      rclcpp::get_logger("ZLAC8015DHardware"),
      "Running in FAKE MODE - no hardware connection will be made");
  } else {
    // Connect to the driver
    if (!driver_->connect(port_name_, baud_rate_, slave_id_)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZLAC8015DHardware"),
        "Failed to connect to motor driver on port: %s", port_name_.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Set control mode to velocity mode
    if (!driver_->setVelocityMode()) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZLAC8015DHardware"),
        "Failed to set velocity mode");
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Enable motor (global enable, not per-channel)
    if (!driver_->enableMotor()) {
      RCLCPP_ERROR(
        rclcpp::get_logger("ZLAC8015DHardware"),
        "Failed to enable motor");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Initialize state values
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    hw_states_position_[i] = 0.0;
    hw_states_velocity_[i] = 0.0;
    hw_commands_velocity_[i] = 0.0;
  }

  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ZLAC8015DHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Deactivating...");

  // Disable motor (global disable, not per-channel)
  driver_->disableMotor();

  // Disconnect from driver
  driver_->disconnect();

  RCLCPP_INFO(rclcpp::get_logger("ZLAC8015DHardware"), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ZLAC8015DHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (fake_mode_) {
    // Fake mode: simulate feedback based on commands
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      // Simulate velocity feedback (with some delay)
      hw_states_velocity_[i] = hw_commands_velocity_[i] * 0.95;  // 95% of command
      
      // Integrate velocity to get position
      hw_states_position_[i] += hw_states_velocity_[i] * period.seconds();
    }
  } else {
    // Read feedback from all motors
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      double rpm = 0.0;
      int32_t encoder_ticks = 0;

      if (driver_->getFeedback(static_cast<int>(i), rpm, encoder_ticks)) {
        // Convert RPM to rad/s
        // Formula: rad/s = (RPM × 2π) / 60
        hw_states_velocity_[i] = rpm * RPM_TO_RAD;

        // Convert encoder ticks to position in radians
        // Formula: rad = (ticks / encoder_resolution) × 2π
        static constexpr double PI = 3.14159265358979323846;
        hw_states_position_[i] = (static_cast<double>(encoder_ticks) / encoder_resolution_) *
          2.0 * PI;
      } else {
        static rclcpp::Clock clock;
        RCLCPP_WARN_THROTTLE(
          rclcpp::get_logger("ZLAC8015DHardware"),
          clock,
          1000,
          "Failed to read feedback from channel %zu", i);
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ZLAC8015DHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (fake_mode_) {
    // Fake mode: commands are already stored in hw_commands_velocity_
    // No need to write to hardware
    return hardware_interface::return_type::OK;
  }

  // Convert rad/s to RPM for all joints
  // Formula: RPM = (rad/s × 60) / (2π)
  std::vector<double> rpm_values;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    rpm_values.push_back(hw_commands_velocity_[i] * RAD_TO_RPM);
  }

  // Use synchronous write if we have exactly 2 joints (left and right)
  // This prevents drift when moving straight
  static rclcpp::Clock clock;
  if (joint_names_.size() == 2) {
    if (!driver_->setSyncVelocity(rpm_values[0], rpm_values[1])) {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("ZLAC8015DHardware"),
        clock,
        1000,
        "Failed to write sync velocity command");
    }
  } else {
    // Fall back to individual writes for other configurations
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      if (!driver_->setVelocity(static_cast<int>(i), rpm_values[i])) {
        RCLCPP_WARN_THROTTLE(
          rclcpp::get_logger("ZLAC8015DHardware"),
          clock,
          1000,
          "Failed to write velocity command to channel %zu", i);
      }
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace zlac8015d_hardware

PLUGINLIB_EXPORT_CLASS(
  zlac8015d_hardware::ZLAC8015DHardware,
  hardware_interface::SystemInterface)
