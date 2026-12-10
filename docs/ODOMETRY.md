# Nên tính odometry ở ESP32 hay ở PC?

**Khuyến nghị: ESP32 gửi dữ liệu bánh (số xung + vận tốc từng bánh) và IMU lên PC. PC tính odometry bằng `mecanum_drive_controller`, rồi `robot_localization` (EKF) hợp nhất với IMU.** Workspace này đã làm theo cách đó.

## Vì sao

| Tiêu chí | Tính trên ESP32 | Gửi dữ liệu bánh lên PC (chọn) |
|---|---|---|
| Đúng chuẩn ros2_control | Phải tự viết node phát `/odom`, bỏ qua controller có sẵn | `mecanum_drive_controller` có sẵn: IK, FK, `/odometry`, TF |
| Đổi thông số (bán kính bánh, lx+ly) | Sửa code, nạp lại firmware | Sửa YAML, khởi động lại launch |
| Hiệu chỉnh UMBmark, ghi rosbag | Chỉ có pose cuối, mất dữ liệu gốc | Có `/joint_states` gốc, phân tích lại thoải mái |
| Hợp nhất IMU | Phải tự viết bộ lọc trên ESP32 | `robot_localization` có sẵn, chỉnh covariance bằng YAML |
| Độ chính xác số học | float 32 bit tích phân lâu dễ trôi | double trên PC; số xung là số nguyên nên không mất mát |
| Mất gói serial | Mất một đoạn pose | Số xung là **tích lũy**, mất gói không mất quãng đường |
| Tải ESP32 | Thêm việc | Chỉ PID + đọc cảm biến |

Lý do mạnh nhất để tính trên ESP32 là khi đường truyền chậm hoặc không ổn định (ví dụ Wi-Fi). USB 921600 baud dư sức (dùng khoảng 13 %), nên lý do đó không áp dụng ở đây.

## Phân tầng

```
Nav2 / teleop ──/cmd_vel (Twist)──► mecanum_drive_controller (PC, 50 Hz)
                                     │  IK: vx, vy, wz → ω_FL, ω_FR, ω_RL, ω_RR
                                     ▼
                           MecanumSystemHardware::write()  ──CMD_WHEEL_VEL──► ESP32
                                                                               │ PID 200 Hz / bánh
                                                                               ▼
                                                                         DRV8874 → động cơ
ESP32 ──MSG_STATE (xung, ω đo)──► read() ──► joint states ──► FK ──► /mecanum_drive_controller/odometry
ESP32 ──MSG_IMU──────────────────► read() ──► imu_sensor_broadcaster ──► /imu_sensor_broadcaster/imu
                                         odometry + imu ──► ekf_node ──► /odometry/filtered + TF odom→base_footprint
```

## Động học (khớp với mã nguồn mecanum_drive_controller nhánh humble)

Con lăn xếp hình chữ **X khi nhìn từ trên xuống** (nhìn từ dưới lên là chữ O). k = lx + ly, R = bán kính bánh.

```
ω_FL = (vx − vy − k·wz) / R
ω_FR = (vx + vy + k·wz) / R
ω_RL = (vx + vy − k·wz) / R
ω_RR = (vx − vy + k·wz) / R
```

Nếu lắp con lăn ngược (chữ O nhìn từ trên), robot sẽ đi ngang sai chiều và xoay sai. Khi đó đổi vị trí bánh trái/phải chứ đừng sửa phần mềm.

## Về EKF

- Từ odometry bánh: dùng **vx, vy**. Bánh mecanum trượt khá nhiều khi xoay, nên **wz lấy chủ yếu từ con quay IMU**. Cấu hình `ekf.yaml` đang lấy vyaw từ cả hai nhưng covariance của bánh lớn hơn.
- Yaw tuyệt đối của WT901C dùng từ kế, trong nhà gần động cơ và khung sắt thường bị nhiễu. Mặc định chỉ dùng tốc độ góc. Thử bật yaw sau khi đã hiệu chỉnh từ trường bằng phần mềm WitMotion.
- Khi chạy SLAM/AMCL, TF `map→odom` do SLAM/AMCL phát, còn `odom→base_footprint` do EKF phát (vì vậy `enable_odom_tf: false` trong controller).
