// mecanum_system.hpp - ros2_control SystemInterface cho de mecanum dung ESP32.
//
// Giao dien xuat ra cho controller:
//   4 khop banh: command "velocity" [rad/s]; state "position" [rad], "velocity" [rad/s]
//   1 cam bien IMU: orientation.{x,y,z,w}, angular_velocity.{x,y,z}, linear_acceleration.{x,y,z}
//
// Tham so <hardware> trong URDF (xem c3_bringup/urdf/mecanum.ros2_control.xacro):
//   port, baud, counts_per_rev, startup_delay_s, state_timeout_s,
//   pid_kp, pid_ki, pid_kd, pid_kff, pid_max_duty   (bo trong = dung gia tri trong firmware)
// Tham so moi <joint>: index = vi tri trong mang giao thuc (0 FL, 1 FR, 2 RL, 3 RR)
#pragma once

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "c3_hardware/mecanum_protocol.h"
#include "c3_hardware/serial_port.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace c3_hardware {

class MecanumSystemHardware : public hardware_interface::SystemInterface {
 public:
  RCLCPP_SHARED_PTR_DEFINITIONS(MecanumSystemHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  bool send(uint8_t type, const void* payload, uint8_t len);
  void pump();  // doc het byte dang cho, tach frame, cap nhat trang thai
  bool sendPid();
  rclcpp::Logger logger_ = rclcpp::get_logger("MecanumSystemHardware");

  // tham so
  std::string port_ = "/dev/ttyUSB0";
  int baud_ = 921600;
  double counts_per_rev_ = 0.0;  // 0 = lay tu ESP32 (InfoMsg)
  double startup_delay_s_ = 1.5;
  double state_timeout_s_ = 0.5;
  bool pid_override_ = false;
  mproto::CmdSetPid pid_{};

  // khop: chi so khop trong info_.joints -> chi so trong giao thuc
  std::vector<int> joint_to_wheel_;
  std::array<double, 4> cmd_{}, pos_{}, vel_{};
  // IMU
  bool has_imu_ = false;
  std::string imu_name_;
  std::array<double, 4> imu_q_{{0, 0, 0, 1}};  // x y z w (thu tu ROS)
  std::array<double, 3> imu_gyro_{}, imu_acc_{};

  SerialPort serial_;
  mproto::Parser parser_;
  bool got_info_ = false;
  mproto::InfoMsg info_msg_{};
  std::chrono::steady_clock::time_point last_state_{}, last_warn_{};
  bool have_state_ = false;
  uint8_t last_seq_ = 0;
  uint32_t lost_frames_ = 0;
  uint8_t last_flags_ = 0;
};

}  // namespace c3_hardware
