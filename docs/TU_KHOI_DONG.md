# Tự khởi động web khi bật robot

**Có: bật máy tính robot là web tự chạy, không cần đăng nhập hay gõ lệnh.** Web do dịch vụ systemd `atlas-web` chạy. Dịch vụ này đã được cài và bật tự chạy (`enabled`).

## Trình tự khi bật máy

```
Bật nguồn đế (ESP32 + động cơ + lidar)
   │
Bật máy tính robot
   │  systemd (multi-user.target, KHÔNG cần đăng nhập Ubuntu)
   │  chờ mạng sẵn sàng (network-online.target)
   ▼
atlas-web.service ──► web chạy ở cổng 8080          (~30–60 s sau khi bật máy)
   │
   │  nếu Cài đặt → Hệ thống → "Tự bật đế khi khởi động" = bật (mặc định)
   ▼
robot.launch.py: đế + lidar ──► chế độ Lái tay        (thêm ~10–20 s)
```

Khi chấm **ESP32** và **Lidar** trên web chuyển xanh, robot đã sẵn sàng lái.

**Thứ tự bật nguồn:** bật nguồn đế trước hoặc cùng lúc với máy tính. Nếu ESP32 chưa có điện khi web bật đế, web sẽ báo "Hết thời gian chờ /joint_states". Khi đó bật nguồn đế, rồi bấm **Lái tay** trên web để thử lại.

## Kiểm tra web có đang chạy

- Mở **http://<ip-robot>:8080** (hiện tại http://192.168.5.100:8080).
- Trên máy robot (hoặc qua SSH):

```bash
systemctl is-enabled atlas-web    # enabled  = tự chạy khi bật máy
systemctl status atlas-web        # active (running) = đang chạy
journalctl -u atlas-web -b        # log từ lần bật máy này
journalctl -u atlas-web -f        # xem log trực tiếp
```

Không biết IP robot: trên máy robot chạy `hostname -I`, hoặc xem danh sách thiết bị trong trang quản trị router.

## Tự phục hồi

| Tình huống | Hành vi |
|---|---|
| Web bị crash | systemd tự chạy lại sau 5 s (`Restart=on-failure`) |
| Đế vẫn phát dữ liệu nhưng web 10 s không nhận được | Web tự tắt gọn rồi thoát; systemd chạy lại |
| ESP32 / lidar mất kết nối | Web báo lỗi trên giao diện, **không** tự khởi động lại liên tục; cắm lại rồi bấm "Khởi động lại đế + lidar" |
| Tắt máy / `systemctl stop` | Web dừng robot, tắt Nav2/SLAM, rồi tắt đế theo thứ tự |

## Thay đổi hành vi

| Muốn | Cách làm |
|---|---|
| Web vẫn tự chạy nhưng **không** tự bật đế | Web → Cài đặt → Hệ thống → bỏ chọn "Tự bật đế khi khởi động" → Lưu. Lần sau bấm Lái tay để bật đế. |
| Tạm dừng web (để chạy `ros2 launch` bằng tay) | `sudo systemctl stop atlas-web`; xong thì `sudo systemctl start atlas-web` |
| Tắt hẳn tự chạy khi bật máy | `sudo systemctl disable --now atlas-web` |
| Bật lại tự chạy | `sudo systemctl enable --now atlas-web` |
| Khởi động lại web (sau khi sửa code) | `sudo systemctl restart atlas-web` |
| Đổi cổng web | Sửa `Environment=ATLAS_WEB_PORT=8080` trong file dịch vụ (xem mục dưới) |
| Đổi ROS_DOMAIN_ID | Sửa `Environment=ROS_DOMAIN_ID=76` trong file dịch vụ, **và** trong `~/.bashrc`, cho khớp nhau |

Sửa file dịch vụ: sửa bản trong repo (`src/c3_web/systemd/atlas-web.service`), rồi cài lại:

```bash
sudo cp ~/atlas_c3/src/c3_web/systemd/atlas-web.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl restart atlas-web
```

## Cài lại từ đầu (máy mới / cài lại Ubuntu)

Đã có ROS 2 Humble và repo ở `~/atlas_c3`:

```bash
# 1. Phu thuoc
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
                 ros-humble-robot-localization python3-aiohttp
#    + YDLidar-SDK (build tu ma nguon, sudo make install)
#    + git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git ~/atlas_c3/src/ydlidar_ros2_driver

# 2. Build
cd ~/atlas_c3 && source /opt/ros/humble/setup.bash && colcon build --symlink-install

# 3. Ten co dinh cho cong USB (/dev/esp32, /dev/ydlidar)
sudo cp src/c3_bringup/udev/99-mecanum-base.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger

# 4. Dich vu web tu chay
sudo cp src/c3_web/systemd/atlas-web.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now atlas-web

# 5. (Khuyen nghi) Tat cap nhat tu dong cua Ubuntu
printf 'APT::Periodic::Update-Package-Lists "0";\nAPT::Periodic::Unattended-Upgrade "0";\n' \
  | sudo tee /etc/apt/apt.conf.d/20auto-upgrades
```

Lưu ý khi cài lại:
- File dịch vụ ghi cứng người dùng `atlasc3` và đường dẫn `/home/atlasc3/atlas_c3`. Nếu tên người dùng hoặc thư mục khác, sửa `User=`, `Group=` và `ExecStart=` trong file dịch vụ.
- Bản đồ, lộ trình và cài đặt nằm trong `~/atlas_data`. Chép thư mục này từ máy cũ sang để giữ dữ liệu.
- Nếu cổng USB trên máy mới khác, sửa `ID_PATH` trong rule udev (xem `BRINGUP.md`, mục 8).

## Gỡ bỏ

```bash
sudo systemctl disable --now atlas-web
sudo rm /etc/systemd/system/atlas-web.service
sudo systemctl daemon-reload
```

Chi tiết kỹ thuật của dịch vụ (KillMode, watchdog, biến môi trường): [WEB.md](WEB.md), mục "Dịch vụ systemd".
