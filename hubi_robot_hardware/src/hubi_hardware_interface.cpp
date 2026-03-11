#include "hubi_robot_hardware/hubi_hardware_interface.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

// Linux Serial Includes
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>

namespace hubi_robot_hardware
{
hardware_interface::CallbackReturn HubiHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // Parameter aus der URDF laden
  serial_port_ = info_.hardware_parameters.at("device");
  
  // Speicher für 2 Gelenke (Links und Rechts) reservieren
  hw_commands_vel_.resize(info_.joints.size(), 0.0);
  hw_states_pos_.resize(info_.joints.size(), 0.0);
  hw_states_vel_.resize(info_.joints.size(), 0.0);

  // --- Seriellen Port öffnen (Linux POSIX) ---
  serial_fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("HubiHardwareInterface"), "Fehler beim Öffnen des Ports %s", serial_port_.c_str());
    return CallbackReturn::ERROR;
  }

  // Serial Port konfigurieren (115200 Baud, 8N1)
  struct termios tty;
  tcgetattr(serial_fd_, &tty);
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);
  tty.c_cflag |= (CLOCAL | CREAD);    // Ignore modem controls, enable reading
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;                 // 8-bit characters
  tty.c_cflag &= ~PARENB;             // No parity bit
  tty.c_cflag &= ~CSTOPB;             // Only need 1 stop bit
  tty.c_cflag &= ~CRTSCTS;            // No hardware flow control
  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // Raw input
  tty.c_oflag &= ~OPOST;              // Raw output
  tcsetattr(serial_fd_, TCSANOW, &tty);

  RCLCPP_INFO(rclcpp::get_logger("HubiHardwareInterface"), "Hardware Interface erfolgreich initialisiert an %s", serial_port_.c_str());
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HubiHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_pos_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_vel_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> HubiHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_vel_[i]));
  }
  return command_interfaces;
}

hardware_interface::return_type HubiHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (serial_fd_ < 0) return hardware_interface::return_type::ERROR;

  char buf[256];
  int n = ::read(serial_fd_, buf, sizeof(buf) - 1);
  
  if (n > 0) {
    buf[n] = '\0';
    serial_buffer_ += buf;

    size_t pos;
    while ((pos = serial_buffer_.find('\n')) != std::string::npos) {
      std::string line = serial_buffer_.substr(0, pos);
      serial_buffer_.erase(0, pos + 1);

      if (line.length() > 0 && line[0] == 'E') {
        long ticks_left = 0, ticks_right = 0;
        
        if (sscanf(line.c_str(), "E %ld %ld", &ticks_left, &ticks_right) == 2) {
          // 1. Ticks in Radiant umrechnen (Unbedingt 330.0 als Kommazahl nutzen!)
          double new_pos_left = (ticks_left / 330.0) * 2.0 * M_PI;
          double new_pos_right = (ticks_right / 330.0) * 2.0 * M_PI;

          // Beim allerersten Signal nur die Startposition setzen, um Sprünge zu vermeiden
          if (!first_msg_received_) {
            hw_states_pos_[0] = new_pos_left;
            hw_states_pos_[1] = new_pos_right;
            last_msg_time_ = time;
            first_msg_received_ = true;
            continue; 
          }

          // 2. Echte verstrichene Zeit seit dem letzten Arduino-Signal berechnen
          double dt = (time - last_msg_time_).seconds();

          // 3. Geschwindigkeit mit dem echten dt berechnen
          if (dt > 0.0) {
            hw_states_vel_[0] = (new_pos_left - hw_states_pos_[0]) / dt;
            hw_states_vel_[1] = (new_pos_right - hw_states_pos_[1]) / dt;
            last_msg_time_ = time; // Stoppuhr zurücksetzen
          }

          // 4. Position aktualisieren
          hw_states_pos_[0] = new_pos_left;
          hw_states_pos_[1] = new_pos_right;
        }
      }
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type HubiHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (serial_fd_ < 0) return hardware_interface::return_type::ERROR;

  // Umrechnung: rad/s (ROS) zu RPM (Arduino)
  // Formel: RPM = (rad/s * 60) / (2 * Pi)
  double rpm_left = (hw_commands_vel_[0] * 60.0) / (2.0 * M_PI);
  double rpm_right = (hw_commands_vel_[1] * 60.0) / (2.0 * M_PI);

  // String formatieren: "L<rpm> R<rpm>\n"
  char cmd_buffer[64];
  snprintf(cmd_buffer, sizeof(cmd_buffer), "L%.2f R%.2f\n", rpm_left, rpm_right);

  // An Arduino senden
  ::write(serial_fd_, cmd_buffer, strlen(cmd_buffer));

  return hardware_interface::return_type::OK;
}
} // namespace hubi_robot_hardware

// Pluginlib Export
PLUGINLIB_EXPORT_CLASS(hubi_robot_hardware::HubiHardwareInterface, hardware_interface::SystemInterface)