# Giao thức serial PC ↔ ESP32

Nguồn chuẩn: `firmware/lib/mecanum_protocol/mecanum_protocol.h` (bản sao giống hệt nằm ở `atlas_c3/src/c3_hardware/include/c3_hardware/`). Chạy `tools/check_protocol_sync.sh` sau khi sửa để chắc hai bản còn giống nhau.

- Cổng: USB-UART, **921600 baud, 8N1**, không bắt tay.
- Nhị phân, little endian, `float` là IEEE-754 32 bit.

## Khung

```
0xAA 0x55 | type (1 B) | len (1 B) | payload (len B) | crc16 (2 B, LE)
```

`crc16` là CRC-16/CCITT-FALSE (đa thức 0x1021, khởi tạo 0xFFFF), tính trên `type, len, payload`. Giá trị kiểm tra: `crc16("123456789") = 0x29B1`. Payload tối đa 96 byte. Sai CRC thì bỏ khung và dò lại `0xAA 0x55`.

Thứ tự bánh trong mọi mảng `[4]`: **0 = FL, 1 = FR, 2 = RL, 3 = RR**. Chiều dương = bánh lăn làm robot đi **tiến**.

## PC → ESP32

| type | Tên | Payload | Ý nghĩa |
|---|---|---|---|
| 0x01 | CMD_WHEEL_VEL | `float w[4]` (16 B) | Vận tốc góc đặt [rad/s]. Gửi đều (ROS gửi 50 Hz). Bị kẹp ở ±13 rad/s |
| 0x02 | CMD_ENABLE | `u8 enable` | 1: nSLEEP=1, bật driver. 0: tắt, bánh thả trôi |
| 0x03 | CMD_SET_PID | `float kp, ki, kd, kff, max_duty` (20 B) | Đổi PID cho cả 4 bánh (chỉ lưu RAM) |
| 0x04 | CMD_RESET_ENC | (trống) | Đưa bộ đếm encoder về 0 |
| 0x05 | CMD_IMU_SETUP | (trống) | Cấu hình WT901C: 115200 baud, 100 Hz, có quaternion, lưu flash IMU |
| 0x06 | CMD_PING | `u32 token` | ESP32 trả về MSG_INFO với cùng token |

**Watchdog:** nếu quá 300 ms (`CMD_TIMEOUT_MS`) không có CMD_WHEEL_VEL thì setpoint bị ép về 0 (bánh dừng có kiểm soát), cờ `WATCHDOG` bật. Driver vẫn bật.

## ESP32 → PC

### 0x81 MSG_STATE: 100 Hz, 56 B

| Trường | Kiểu | Ý nghĩa |
|---|---|---|
| t_us | u32 | `micros()` lúc lấy mẫu (tràn sau ~71 phút, tính hiệu là được) |
| enc[4] | i32 | Số xung tích lũy x4, đã đảo chiều theo config. Vị trí bánh = enc · 2π / counts_per_rev |
| vel[4] | f32 | Vận tốc bánh đo được [rad/s], cửa sổ 20 ms + lọc EMA |
| duty[4] | f32 | Duty đang xuất, −1..1 |
| flags | u8 | bit0 ENABLED, bit1 WATCHDOG, bit2 IMU_OK, bit3 SATURATED, bit4 STALL |
| seq | u8 | Tăng 1 mỗi gói, để phát hiện mất gói |
| cmd_age_ms | u16 | Thời gian từ lệnh vận tốc cuối |

### 0x82 MSG_IMU: tối đa 100 Hz, 56 B

| Trường | Kiểu | Ý nghĩa |
|---|---|---|
| t_us | u32 | |
| q[4] | f32 | Quaternion **w, x, y, z** (PC đổi sang x, y, z, w của ROS). Nếu IMU chưa xuất gói quaternion 0x59 thì tính từ góc Euler |
| gyro[3] | f32 | rad/s |
| acc[3] | f32 | m/s² (có trọng trường) |
| rpy[3] | f32 | rad: roll, pitch, yaw do WT901C tính |

### 0x83 MSG_INFO: 16 B

`u32 token, u32 protocol_version, u32 fw_build, f32 counts_per_rev`. Gửi một lần khi khởi động (token = 0) và mỗi khi nhận PING. Hardware interface dùng gói này để kiểm tra phiên bản và lấy counts_per_rev.

## Băng thông

STATE 62 B + IMU 62 B, mỗi loại 100 Hz → ~12,4 kB/s, khoảng 13 % dung lượng 921600 baud. Lệnh 22 B × 50 Hz ≈ 1,1 kB/s.

## Thêm một loại gói

1. Thêm `type` + `struct` vào `mecanum_protocol.h` (cả hai bản), tăng `PROTOCOL_VERSION`.
2. Firmware: xử lý trong `handleFrame()` (main.cpp).
3. PC: xử lý trong `MecanumSystemHardware::pump()` và `tools/base_cli.py`.
