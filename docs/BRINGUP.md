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

> Trên robot đã cài web, dịch vụ `atlas-web` tự bật đế khi khởi động. Muốn chạy các lệnh `ros2 launch` dưới đây bằng tay, tắt web trước (`sudo systemctl stop atlas-web`), vì hai bên sẽ tranh cổng ESP32/lidar. Chạy xong: `sudo systemctl start atlas-web`.

```bash
cd atlas_c3
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
ros2 launch c3_bringup bringup.launch.py          # mặc định port:=/dev/esp32
```

Terminal khác:

```bash
ros2 control list_hardware_interfaces          # 4 khớp + imu_sensor đều [claimed]/[available]
ros2 topic hz /joint_states                    # ~50 Hz
ros2 topic echo /imu_sensor_broadcaster/imu --once
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # i: tiến, J/L (shift): đi ngang
```

## 6. Hiệu chỉnh hình học (robot trên sàn)

Dùng `tools/odom_floor_test.py` (cần bringup đang chạy, robot trên sàn, có khoảng trống):

```bash
python3 tools/odom_floor_test.py straight --dist 1.0 --speed 0.15   # đo quãng đường thật -> wheels_radius mới
python3 tools/odom_floor_test.py rotate --turns 2 --wz 0.6          # so odom với gyro IMU -> lx+ly mới (không cần đo)
python3 tools/odom_floor_test.py strafe --dist 0.5 --speed 0.1      # đo quãng đường thật -> mức trượt khi đi ngang
```

- **Bán kính bánh:** `R_mới = R · d_thật / d_odom`.
- **lx + ly (hiệu dụng):** `k_mới = k · góc_odom / góc_gyro`. Giá trị này gồm cả phần trượt của con lăn khi xoay, nên khác lx+ly hình học trong URDF (giữ nguyên lx, ly trong URDF).
- Sửa ở các chỗ: `controllers.yaml` (kinematics), `mecanum.urdf.xacro` (wheel_radius), `tools/base_cli.py`, `tools/ros_drive_test.py`, `tools/odom_floor_test.py`. Nếu chạy bằng web, sửa thêm trong tab **Cài đặt → Robot** (web dùng bản sao trong `~/atlas_data/generated/`).

Kết quả đo 2026-12-11:

| Bài | Odom | Thực tế / gyro | Kết luận |
|---|---|---|---|
| Thẳng 1 m | 1,016 m | ~0,99 m | `wheels_radius` 0,034 → **0,0331** |
| Xoay 2 vòng | 739,0° | 724,3° (gyro) | lx+ly 0,271 → **0,2765** (đo lại: odom/gyro = 1,0003) |
| Ngang 0,5 m | 0,510 m | 0,50 m | Giữ nguyên; lệch hướng ±0,9°, đối xứng hai chiều |

Gyro WT901C trôi khoảng 0,3°/phút khi đứng yên, đủ tốt để làm chuẩn góc. EKF (`/odometry/filtered`) khớp gyro.

## 7. IMU WT901C

Mặc định xuất xưởng: 9600 baud, 10 Hz, không có quaternion. Firmware tự dò baud nên đọc được ngay, nhưng 10 Hz là quá chậm cho EKF. Chạy một lần (robot đứng yên):

```bash
python3 tools/base_cli.py --port /dev/ttyUSB0 imu-setup
```

Lệnh này đặt WT901C sang 115200 baud, 100 Hz, xuất gia tốc, con quay, góc và quaternion, rồi lưu vào IMU. Kiểm tra bằng `monitor`: cột `rpy` phải đổi khi nghiêng robot, và cờ `IMU` phải bật. Nếu IMU đời mới không nhận lệnh, cấu hình bằng phần mềm WitMotion trên Windows (USB-TTL) với cùng các thông số.

Trục IMU phải trùng trục robot (x tiến, y trái, z lên). Lắp lệch thì sửa `rpy` của `imu_joint` trong URDF.

## 8. Lidar YDLIDAR X3 Pro và cổng USB

- ESP32 và lidar đều dùng chip **CP2102 cùng serial "0001"**, nên không phân biệt được bằng idVendor/serial. `udev/99-mecanum-base.rules` phân biệt theo **cổng USB vật lý** qua `ENV{ID_PATH}`: `…usb-0:1.2:1.0` → `/dev/esp32`, `…usb-0:1.3:1.0` → `/dev/ydlidar`.
  - Không dùng `KERNELS=="1-1.2"`, vì số bus USB đổi sau khi reboot (usb1 → usb2).
  - **Không đổi chỗ hai dây.** Đổi cổng thì xem `udevadm info -q property -n /dev/ttyUSBx | grep ID_PATH` rồi sửa rule.
  - Cài: `sudo cp src/c3_bringup/udev/99-mecanum-base.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger`
- Driver: YDLidar-SDK (cài vào hệ thống) và `src/ydlidar_ros2_driver` (nhánh `humble`, không nằm trong git, đã gitignore).
- Cấu hình `config/ydlidar_x3pro.yaml`: 115200 baud, đơn kênh. **`inverted: true`** khác với file `X3.yaml` chính hãng; để `false` thì ảnh quét bị lật gương và bản đồ trôi theo robot. Kiểm tra: robot xoay +30° thì ảnh quét cũng phải dịch +30°.
- URDF `laser_joint`: lidar ở tâm robot, **yaw = π** (hướng 0° của lidar chỉ về phía sau robot).

## 9. Mapping và Navigation

Cách thông thường là dùng web (`docs/VAN_HANH.md`). Chạy tay (sau khi tắt web):

```bash
ros2 launch c3_bringup mapping.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/atlas_data/maps/ten --free 0.196 --occ 0.65
ros2 launch c3_bringup navigation.launch.py map:=$HOME/atlas_data/maps/ten.yaml
rviz2 -d ~/atlas_c3/install/c3_bringup/share/c3_bringup/rviz/navigation.rviz
```

- `free_thresh` trong yaml bản đồ phải là **0,196**. Với 0,25 (mặc định của map_saver), ô chưa biết bị đọc thành ô trống.
- Nav2 dùng DWB holonomic (`config/nav2_params.yaml`), AMCL `OmniMotionModel`, footprint 0,40 × 0,30 m.
- MPPI không chạy được trên CPU i5-3210M (thiếu AVX2/FMA, controller_server chết với SIGILL).
