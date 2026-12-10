#include "c3_hardware/mecanum_system.hpp"

#include <cmath>
#include <limits>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace c3_hardware {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {
double paramD(const std::unordered_map<std::string, std::string>& m, const std::string& k, double def) {
  auto it = m.find(k);
  if (it == m.end() || it->second.empty()) return def;
  return std::stod(it->second);
}
bool hasParam(const std::unordered_map<std::string, std::string>& m, const std::string& k) {
  auto it = m.find(k);
  return it != m.end() && !it->second.empty();
}
}  // namespace

CallbackReturn MecanumSystemHardware::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;

  const auto& hp = info_.hardware_parameters;
  if (hasParam(hp, "port")) port_ = hp.at("port");
  baud_ = static_cast<int>(paramD(hp, "baud", baud_));
  counts_per_rev_ = paramD(hp, "counts_per_rev", 0.0);
  startup_delay_s_ = paramD(hp, "startup_delay_s", startup_delay_s_);
  state_timeout_s_ = paramD(hp, "state_timeout_s", state_timeout_s_);
  pid_override_ = hasParam(hp, "pid_kp");
  if (pid_override_) {
    pid_.kp = static_cast<float>(paramD(hp, "pid_kp", 0.02));
    pid_.ki = static_cast<float>(paramD(hp, "pid_ki", 0.15));
    pid_.kd = static_cast<float>(paramD(hp, "pid_kd", 0.0));
    pid_.kff = static_cast<float>(paramD(hp, "pid_kff", 0.045));
    pid_.max_duty = static_cast<float>(paramD(hp, "pid_max_duty", 0.57));
  }

  if (info_.joints.size() != 4) {
    RCLCPP_FATAL(logger_, "Can dung 4 khop banh, co %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  joint_to_wheel_.assign(4, -1);
  std::array<bool, 4> used{};
  for (size_t j = 0; j < 4; ++j) {
    const auto& joint = info_.joints[j];
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(logger_, "Khop '%s' phai co dung 1 command interface 'velocity'", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    int idx = static_cast<int>(paramD(joint.parameters, "index", static_cast<double>(j)));
    if (idx < 0 || idx > 3 || used[idx]) {
      RCLCPP_FATAL(logger_, "Khop '%s': index %d sai hoac bi trung", joint.name.c_str(), idx);
      return CallbackReturn::ERROR;
    }
    used[idx] = true;
    joint_to_wheel_[j] = idx;
  }

  for (const auto& s : info_.sensors) {
    if (s.state_interfaces.size() == 10) {
      has_imu_ = true;
      imu_name_ = s.name;
    }
  }
  if (!has_imu_) RCLCPP_WARN(logger_, "Khong co <sensor> IMU (10 state interface) trong URDF -> bo qua IMU");

  RCLCPP_INFO(logger_, "port=%s baud=%d imu=%s", port_.c_str(), baud_, has_imu_ ? imu_name_.c_str() : "-");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MecanumSystemHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    int w = joint_to_wheel_[j];
    s.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_POSITION, &pos_[w]);
    s.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &vel_[w]);
  }
  if (has_imu_) {
    // Ten phai khop voi imu_sensor_broadcaster / semantic_components::IMUSensor
    s.emplace_back(imu_name_, "orientation.x", &imu_q_[0]);
    s.emplace_back(imu_name_, "orientation.y", &imu_q_[1]);
    s.emplace_back(imu_name_, "orientation.z", &imu_q_[2]);
    s.emplace_back(imu_name_, "orientation.w", &imu_q_[3]);
    s.emplace_back(imu_name_, "angular_velocity.x", &imu_gyro_[0]);
    s.emplace_back(imu_name_, "angular_velocity.y", &imu_gyro_[1]);
    s.emplace_back(imu_name_, "angular_velocity.z", &imu_gyro_[2]);
    s.emplace_back(imu_name_, "linear_acceleration.x", &imu_acc_[0]);
    s.emplace_back(imu_name_, "linear_acceleration.y", &imu_acc_[1]);
    s.emplace_back(imu_name_, "linear_acceleration.z", &imu_acc_[2]);
  }
  return s;
}

std::vector<hardware_interface::CommandInterface> MecanumSystemHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> c;
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    c.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &cmd_[joint_to_wheel_[j]]);
  }
  return c;
}

bool MecanumSystemHardware::send(uint8_t type, const void* payload, uint8_t len) {
  uint8_t buf[mproto::MAX_PAYLOAD + 6];
  uint32_t n = mproto::encode(type, payload, len, buf, sizeof(buf));
  return n && serial_.write(buf, n);
}

bool MecanumSystemHardware::sendPid() {
  if (!pid_override_) return true;
  RCLCPP_INFO(logger_, "Gui PID kp=%.3f ki=%.3f kd=%.3f kff=%.3f max_duty=%.2f", pid_.kp, pid_.ki, pid_.kd,
              pid_.kff, pid_.max_duty);
  return send(mproto::CMD_SET_PID, &pid_, sizeof(pid_));
}

CallbackReturn MecanumSystemHardware::on_configure(const rclcpp_lifecycle::State&) {
  std::string err;
  if (!serial_.open(port_, baud_, err)) {
    RCLCPP_FATAL(logger_, "Khong mo duoc cong serial: %s", err.c_str());
    return CallbackReturn::ERROR;
  }
  // Mo cong co the lam ESP32 reset (mach auto-reset DTR/RTS): doi no khoi dong xong.
  std::this_thread::sleep_for(std::chrono::duration<double>(startup_delay_s_));
  serial_.flushInput();
  parser_ = mproto::Parser();
  got_info_ = false;

  mproto::CmdPing ping{0xC0FFEE};
  auto t0 = std::chrono::steady_clock::now();
  auto last_ping = t0 - std::chrono::seconds(1);
  while (!got_info_ && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(3)) {
    if (std::chrono::steady_clock::now() - last_ping > std::chrono::milliseconds(300)) {
      send(mproto::CMD_PING, &ping, sizeof(ping));
      last_ping = std::chrono::steady_clock::now();
    }
    pump();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!got_info_) {
    RCLCPP_FATAL(logger_, "ESP32 khong tra loi PING tren %s (sai cong? sai baud? chua nap firmware?)",
                 port_.c_str());
    serial_.close();
    return CallbackReturn::ERROR;
  }
  if (info_msg_.protocol_version != mproto::PROTOCOL_VERSION) {
    RCLCPP_FATAL(logger_, "Phien ban giao thuc khac nhau: ESP32=%u, PC=%u", info_msg_.protocol_version,
                 mproto::PROTOCOL_VERSION);
    serial_.close();
    return CallbackReturn::ERROR;
  }
  if (counts_per_rev_ <= 0.0) counts_per_rev_ = info_msg_.counts_per_rev;
  RCLCPP_INFO(logger_, "ESP32 OK: fw build %u, %.1f xung/vong", info_msg_.fw_build, counts_per_rev_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn MecanumSystemHardware::on_cleanup(const rclcpp_lifecycle::State&) {
  serial_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MecanumSystemHardware::on_activate(const rclcpp_lifecycle::State&) {
  cmd_.fill(0.0);
  mproto::CmdWheelVel zero{{0.f, 0.f, 0.f, 0.f}};
  mproto::CmdEnable en{1};
  if (!sendPid() || !send(mproto::CMD_WHEEL_VEL, &zero, sizeof(zero)) || !send(mproto::CMD_ENABLE, &en, sizeof(en))) {
    RCLCPP_ERROR(logger_, "Gui lenh kich hoat that bai");
    return CallbackReturn::ERROR;
  }
  have_state_ = false;
  RCLCPP_INFO(logger_, "Da bat driver dong co");
  return CallbackReturn::SUCCESS;
}

CallbackReturn MecanumSystemHardware::on_deactivate(const rclcpp_lifecycle::State&) {
  cmd_.fill(0.0);
  mproto::CmdWheelVel zero{{0.f, 0.f, 0.f, 0.f}};
  mproto::CmdEnable en{0};
  send(mproto::CMD_WHEEL_VEL, &zero, sizeof(zero));
  send(mproto::CMD_ENABLE, &en, sizeof(en));
  RCLCPP_INFO(logger_, "Da tat driver dong co");
  return CallbackReturn::SUCCESS;
}

void MecanumSystemHardware::pump() {
  uint8_t buf[1024];
  for (int loops = 0; loops < 16; ++loops) {
    long n = serial_.read(buf, sizeof(buf));
    if (n <= 0) break;
    for (long i = 0; i < n; ++i) {
      if (!parser_.feed(buf[i])) continue;
      switch (parser_.type()) {
        case mproto::MSG_STATE: {
          mproto::StateMsg s;
          if (!parser_.get(s)) break;
          if (have_state_ && static_cast<uint8_t>(s.seq - last_seq_) != 1) {
            lost_frames_ += static_cast<uint8_t>(s.seq - last_seq_ - 1);
          }
          last_seq_ = s.seq;
          const double k = (counts_per_rev_ > 0.0) ? 2.0 * M_PI / counts_per_rev_ : 0.0;
          for (int w = 0; w < 4; ++w) {
            pos_[w] = s.enc[w] * k;
            vel_[w] = s.vel[w];
          }
          if ((s.flags ^ last_flags_) & (mproto::FLAG_STALL | mproto::FLAG_IMU_OK | mproto::FLAG_ENABLED)) {
            RCLCPP_INFO(logger_, "ESP32 flags: EN=%d WDOG=%d IMU=%d SAT=%d STALL=%d", !!(s.flags & 1),
                        !!(s.flags & 2), !!(s.flags & 4), !!(s.flags & 8), !!(s.flags & 16));
          }
          last_flags_ = s.flags;
          have_state_ = true;
          last_state_ = std::chrono::steady_clock::now();
          break;
        }
        case mproto::MSG_IMU: {
          mproto::ImuMsg m;
          if (!parser_.get(m)) break;
          imu_q_ = {m.q[1], m.q[2], m.q[3], m.q[0]};  // w,x,y,z -> x,y,z,w
          for (int i = 0; i < 3; ++i) {
            imu_gyro_[i] = m.gyro[i];
            imu_acc_[i] = m.acc[i];
          }
          break;
        }
        case mproto::MSG_INFO: {
          if (parser_.get(info_msg_)) got_info_ = true;
          break;
        }
        default:
          break;
      }
    }
  }
}

return_type MecanumSystemHardware::read(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!serial_.isOpen()) return return_type::ERROR;
  pump();
  auto now = std::chrono::steady_clock::now();
  bool stale = !have_state_ || std::chrono::duration<double>(now - last_state_).count() > state_timeout_s_;
  if (stale && now - last_warn_ > std::chrono::seconds(2)) {
    RCLCPP_WARN(logger_, "Khong nhan duoc trang thai tu ESP32 > %.1f s (CRC loi: %u, mat goi: %u)",
                state_timeout_s_, parser_.errors(), lost_frames_);
    last_warn_ = now;
  }
  if (stale) vel_.fill(0.0);  // tranh odometry chay troi khi mat lien lac
  return return_type::OK;
}

return_type MecanumSystemHardware::write(const rclcpp::Time&, const rclcpp::Duration&) {
  mproto::CmdWheelVel c;
  for (int w = 0; w < 4; ++w) {
    double v = cmd_[w];
    c.w[w] = std::isfinite(v) ? static_cast<float>(v) : 0.f;
  }
  if (!send(mproto::CMD_WHEEL_VEL, &c, sizeof(c))) {
    RCLCPP_ERROR(logger_, "Ghi serial that bai (rut cap USB?)");
    return return_type::ERROR;
  }
  return return_type::OK;
}

}  // namespace c3_hardware

PLUGINLIB_EXPORT_CLASS(c3_hardware::MecanumSystemHardware, hardware_interface::SystemInterface)
