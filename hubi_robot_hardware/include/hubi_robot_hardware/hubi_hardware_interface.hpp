#ifndef HUBI_ROBOT_HARDWARE__HUBI_HARDWARE_INTERFACE_HPP_
#define HUBI_ROBOT_HARDWARE__HUBI_HARDWARE_INTERFACE_HPP_

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"

namespace hubi_robot_hardware
{
class HubiHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(HubiHardwareInterface)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Parameter
  std::string serial_port_;
  int baud_rate_;
  int serial_fd_; // File Descriptor für den Serial Port

  // Konstanten für den Motor
  const double PULSES_PER_REV = 330.0;

  // Arrays für ROS 2 Control (Index 0 = Links, Index 1 = Rechts)
  std::vector<double> hw_commands_vel_; // Soll-Geschwindigkeit in rad/s
  std::vector<double> hw_states_pos_;   // Ist-Position in rad
  std::vector<double> hw_states_vel_;   // Ist-Geschwindigkeit in rad/s

  // Hilfsspeicher für das Auslesen der seriellen Daten
  std::string serial_buffer_;

  rclcpp::Time last_msg_time_;
  bool first_msg_received_ = false;
};
}

#endif // HUBI_ROBOT_HARDWARE__HUBI_HARDWARE_INTERFACE_HPP_