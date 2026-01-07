#ifndef ZLAC8015D_HARDWARE__ZLAC8015D_SYSTEM_HPP_
#define ZLAC8015D_HARDWARE__ZLAC8015D_SYSTEM_HPP_

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "zlac8015d_hardware/zlac8015d_driver.hpp"

namespace zlac8015d_hardware
{

class ZLAC8015DHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ZLAC8015DHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Driver instance
  std::unique_ptr<ZLAC8015DDriver> driver_;

  // Hardware parameters
  std::string port_name_;
  int baud_rate_;
  int slave_id_;
  double wheel_radius_;  // Wheel radius in meters (for position calculation)
  int encoder_resolution_;  // Total encoder resolution (ticks per revolution)
  bool fake_mode_;  // Fake mode for testing without hardware

  // Storage for joint states and commands
  std::vector<double> hw_commands_velocity_;
  std::vector<double> hw_states_position_;
  std::vector<double> hw_states_velocity_;

  // Joint names
  std::vector<std::string> joint_names_;

  // Conversion constants
  static constexpr double RAD_TO_RPM = 60.0 / (2.0 * 3.14159265358979323846);  // rad/s -> RPM
  static constexpr double RPM_TO_RAD = (2.0 * 3.14159265358979323846) / 60.0;  // RPM -> rad/s
};

}  // namespace zlac8015d_hardware

#endif  // ZLAC8015D_HARDWARE__ZLAC8015D_SYSTEM_HPP_

