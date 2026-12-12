# ATLAS C3: robot mecanum (ROS 2 Humble)

Đế 4 bánh mecanum (ESP32 + DRV8874, encoder, IMU WT901C), lidar YDLIDAR X3 Pro, máy tính Ubuntu 22.04 chạy ROS 2 Humble: ros2_control, EKF, slam_toolbox, Nav2. Điều khiển qua web nội bộ.

**Dùng robot:** mở **http://<ip-robot>:8080** (hiện tại là http://192.168.5.100:8080). Xem [docs/VAN_HANH.md](docs/VAN_HANH.md).

## Tài liệu

| Tài liệu | Dành cho |
|---|---|
| [docs/HUONG_DAN_NGUOI_DUNG.md](docs/HUONG_DAN_NGUOI_DUNG.md) | **Người mua robot** (không cần biết kỹ thuật): kết nối Wi-Fi AtlasC3_01, bật/tắt, lái, vẽ bản đồ, tự đi, sự cố thường gặp |
| [docs/VAN_HANH.md](docs/VAN_HANH.md) | Người vận hành: lái tay, vẽ bản đồ, dẫn đường, lộ trình, cài đặt, xử lý sự cố, bảo trì |
| [docs/TU_KHOI_DONG.md](docs/TU_KHOI_DONG.md) | Web tự chạy khi bật máy: trình tự khởi động, kiểm tra, bật/tắt tự chạy, cài lại từ đầu |
| [docs/WEB.md](docs/WEB.md) | Phát triển web: kiến trúc, API, WebSocket, dịch vụ systemd, cơ chế an toàn |
| [docs/BRINGUP.md](docs/BRINGUP.md) | Lắp ráp và chạy thử: firmware, encoder, PID, IMU, hiệu chỉnh odometry, lidar, mapping/nav bằng tay |
| [docs/ODOMETRY.md](docs/ODOMETRY.md) | Vì sao tính odometry trên PC; động học mecanum; EKF |
| [docs/PROTOCOL.md](docs/PROTOCOL.md) | Giao thức serial ESP32 ↔ PC |
| [docs/PINOUT.md](docs/PINOUT.md) | Sơ đồ chân ESP32 |

## Mã nguồn

```
src/firmware/        ESP32 (PlatformIO): PID 200 Hz/banh, encoder PCNT, IMU, giao thuc serial
src/c3_hardware/     plugin ros2_control (serial toi ESP32)
src/c3_bringup/      URDF, controllers.yaml, EKF, lidar, slam_toolbox, Nav2, launch, ban do mau, rviz, udev
src/c3_web/          web dieu khien (aiohttp + rclpy), dich vu systemd atlas-web
src/ydlidar_ros2_driver/  driver lidar (clone rieng nhanh humble, khong nam trong git)
tools/               base_cli.py (thu de qua serial), ros_drive_test.py, odom_floor_test.py
```

## Build

```bash
cd ~/atlas_c3
source /opt/ros/humble/setup.bash
colcon build --symlink-install
sudo systemctl restart atlas-web
```

Phụ thuộc ngoài ROS cài từ apt: `ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization python3-aiohttp`. Ngoài ra cần YDLidar-SDK (build từ mã nguồn, `sudo make install`).

## Lưu ý quan trọng trên máy robot

- `ROS_DOMAIN_ID=76` (trong `~/.bashrc` và trong dịch vụ `atlas-web`).
- `/dev/esp32` và `/dev/ydlidar` được gán theo cổng USB vật lý: không đổi chỗ hai dây.
- Đã tắt cập nhật tự động của Ubuntu (`/etc/apt/apt.conf.d/20auto-upgrades`). Cập nhật bằng tay khi robot không chạy.
- Khi web đang chạy, không chạy `ros2 launch c3_bringup …` bằng tay (`sudo systemctl stop atlas-web` trước).
