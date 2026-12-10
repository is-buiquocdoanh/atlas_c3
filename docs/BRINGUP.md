# Các bước chạy thử (bring-up)

Làm theo thứ tự. **Kê robot lên cho 4 bánh hở khỏi sàn** ở các bước 2 đến 5.

## 0. Không cần mạch: chạy giả lập trên PC

```bash
cd firmware/test/host && make && ./test_core      # unit test logic firmware
./sim_esp32 /tmp/ttyMEC &                          # "ESP32 ảo" có mô hình động cơ
python3 ../../../tools/base_cli.py --port /tmp/ttyMEC twist 0.2 0 0
# hoặc với ROS:
ros2 launch c3_bringup bringup.launch.py port:=/tmp/ttyMEC
```

## 1. Nạp firmware

VS Code → mở thư mục `firmware` (extension PlatformIO IDE) → Upload. Sau đó:

```bash
pip install pyserial
python3 tools/base_cli.py --port /dev/ttyUSB0 ping
# {'token': 1234, 'proto': 1, 'build': 1, 'cpr': 2059.2}
python3 tools/base_cli.py --port /dev/ttyUSB0 monitor
```

Nếu `ping` không trả lời: kiểm tra baud 921600, quyền cổng (`sudo usermod -aG dialout $USER`, rồi đăng xuất và đăng nhập lại), hoặc xem ESP32 có boot loop do GPIO12 không (`docs/PINOUT.md`).

## 2. Encoder: chiều và số xung

Chạy `monitor`, **quay tay** từng bánh theo chiều làm robot đi **tiến**:
- Đúng bánh đó (`enc[i]`) thay đổi → nếu bánh khác thay đổi thì sửa `WHEEL_MOTOR[]`.
- `enc` **tăng** → nếu giảm thì đảo `ENC_INVERT[i]`.
- Quay đúng 10 vòng: `enc` phải thay đổi ≈ 10 × 2059 = 20 592. Sai nhiều thì sửa `COUNTS_PER_REV` (tỷ số truyền thực có thể khác 46,8).

## 3. Động cơ: chiều quay

```bash
python3 tools/base_cli.py --port /dev/ttyUSB0 wheel 0 2.0   # FL, 2 rad/s, 3 s
python3 tools/base_cli.py --port /dev/ttyUSB0 wheel 1 2.0   # FR ...
```

- Bánh phải quay **tiến**. Nếu quay lùi thì đảo `MOTOR_INVERT[i]`.
- Nếu bánh **lao hết tốc** rồi cờ `SAT`/`STALL` bật: motor và encoder đang ngược chiều nhau (hồi tiếp dương). Đảo **một** trong hai cờ.
- `vel` đọc được phải ≈ 2,0.

## 4. Chỉnh PID

```bash
python3 tools/base_cli.py --port /dev/ttyUSB0 --time 2 step 8 --csv step.csv
```

Vẽ `step.csv` (cột t_us và vFL..vRR). Trình tự:
1. Đặt `kp = ki = 0`, chỉ dùng `kff`: tăng `kff` đến khi vận tốc xác lập ≈ 90–100 % đặt.
   `python3 tools/base_cli.py pid 0 0 0 0.045 0.57`
2. Tăng `ki` cho hết sai số xác lập (0,1 → 0,5).
3. Thêm `kp` cho đáp ứng nhanh hơn; nếu dao động thì giảm. `kd` thường để 0 vì nhiễu lượng tử encoder.
4. Ghi giá trị tốt vào `config.h` (`PID_*`) **và** vào URDF (`pid_*` trong `mecanum.ros2_control.xacro`).

## 5. ROS 2

```bash
cd atlas_c3
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
ros2 launch c3_bringup bringup.launch.py port:=/dev/ttyUSB0
```

Terminal khác:

```bash
ros2 control list_hardware_interfaces          # 4 khớp + imu_sensor đều [claimed]/[available]
ros2 topic hz /joint_states                    # ~50 Hz
ros2 topic echo /imu_sensor_broadcaster/imu --once
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # i: tiến, J/L (shift): đi ngang
```

## 6. Hiệu chỉnh hình học (robot trên sàn)

- **Bán kính bánh:** cho chạy thẳng 2 m bằng `twist 0.2 0 0 --time 10`, đo quãng đường thật d. `R_mới = R · d / 2.0`.
- **lx + ly:** cho xoay tại chỗ 5 vòng (`twist 0 0 1.0`), đo góc thật bằng IMU yaw. `k_mới = k · góc_lệnh / góc_thật`.
- Sửa ở 3 chỗ: `controllers.yaml` (kinematics), `mecanum.urdf.xacro` (lx, ly, wheel_radius), `tools/base_cli.py` (WHEEL_R, LX_PLUS_LY).
- So `/mecanum_drive_controller/odometry` với `/odometry/filtered` trong RViz.

## 7. IMU WT901C

Mặc định xuất xưởng: 9600 baud, 10 Hz, không có quaternion. Firmware tự dò baud nên đọc được ngay, nhưng 10 Hz là quá chậm cho EKF. Chạy một lần (robot đứng yên):

```bash
python3 tools/base_cli.py --port /dev/ttyUSB0 imu-setup
```

Lệnh này đặt WT901C sang 115200 baud, 100 Hz, xuất gia tốc, con quay, góc và quaternion, rồi lưu vào IMU. Kiểm tra bằng `monitor`: cột `rpy` phải đổi khi nghiêng robot, và cờ `IMU` phải bật. Nếu IMU đời mới không nhận lệnh, cấu hình bằng phần mềm WitMotion trên Windows (USB-TTL) với cùng các thông số.

Trục IMU phải trùng trục robot (x tiến, y trái, z lên). Lắp lệch thì sửa `rpy` của `imu_joint` trong URDF.
