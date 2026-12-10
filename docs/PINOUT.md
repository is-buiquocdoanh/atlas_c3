# Sơ đồ chân ESP32

Lấy từ bảng chân trên mạch của bạn, cộng thêm UART2 cho IMU (chọn từ các chân còn trống).
Tất cả nằm trong `firmware/include/config.h`.

## Động cơ (DRV8874, chế độ PH/EN)

| Động cơ | PWM (EN) | DIR (PH) | nSLEEP | Kênh LEDC |
|---|---|---|---|---|
| M1 | GPIO16 | GPIO17 | GPIO12 (chung) | 0 |
| M2 | GPIO5  | GPIO18 | GPIO12 (chung) | 1 |
| M3 | GPIO32 | GPIO33 | GPIO12 (chung) | 2 |
| M4 | GPIO27 | GPIO14 | GPIO12 (chung) | 3 |

PWM 20 kHz, 10 bit. Chân PMODE của DRV8874 phải nối GND (chế độ PH/EN). Nếu mạch đang để PMODE ở chế độ IN1/IN2 thì cần sửa `motor_drv8874.cpp`.

## Encoder (đếm x4 bằng PCNT phần cứng)

| Động cơ | A | B | Đơn vị PCNT | Ghi chú |
|---|---|---|---|---|
| M1 | GPIO34 | GPIO35 | 0 | input-only, **không có pull-up nội** |
| M2 | GPIO36 (VP) | GPIO39 (VN) | 1 | input-only, **không có pull-up nội** |
| M3 | GPIO26 | GPIO25 | 2 | |
| M4 | GPIO13 | GPIO15 | 3 | GPIO15 là chân strapping (xem dưới) |

## IMU WT901C (bản TTL) trên UART2: chân mới chọn

| WT901C | ESP32 | Ghi chú |
|---|---|---|
| TX | **GPIO19** (RX2) | |
| RX | **GPIO23** (TX2) | chỉ cần khi gửi lệnh cấu hình (`imu-setup`) |
| VCC | 5 V (hoặc 3.3 V) | |
| GND | GND | |

GPIO21/22 để dành cho I2C sau này, GPIO4 vẫn còn trống. GPIO2 dùng làm LED trạng thái (LED trên board dev).

Firmware tự dò baud: thử 115200, nếu 1 giây không có gói hợp lệ thì chuyển sang 9600 (mặc định xuất xưởng), và cứ luân phiên như vậy.

## PC: USB Type-C → chip USB-UART → UART0 (GPIO1/GPIO3), 921600 baud

UART0 dành riêng cho giao thức nhị phân, nên firmware tắt log của core (`CORE_DEBUG_LEVEL=0`). Đừng dùng `Serial.print` để debug khi đang chạy với ROS.

## ⚠️ Những điểm cần kiểm tra trên mạch

1. **GPIO12 (nSLEEP) là chân strapping chọn điện áp flash.** Nếu lúc reset GPIO12 bị kéo lên mức 1, ESP32 đặt flash 1,8 V và **không khởi động được** (lỗi `flash read err` hoặc boot loop). DRV8874 có điện trở kéo xuống nội ở nSLEEP nên thường không sao, nhưng **đừng gắn điện trở pull-up** vào đường SLEEP. Nếu lỡ thiết kế có pull-up, có thể đốt eFuse cố định flash 3,3 V: `espefuse.py --port /dev/ttyUSB0 set_flash_voltage 3.3V` (không đảo ngược được, chỉ đúng với module WROOM-32 flash 3,3 V).
2. **GPIO16/17 không dùng được trên module ESP32-WROVER** (bị PSRAM chiếm). Phải là ESP32-WROOM-32.
3. **Chân 34, 35, 36, 39 không có pull-up nội.** Board encoder của JGA25 thường đã có trở kéo lên; nếu không có, hàn trở 4,7–10 kΩ lên 3,3 V. Encoder cấp 5 V thì ngõ ra có thể lên 5 V: ESP32 không chịu 5 V, cần chia áp hoặc cấp encoder 3,3 V.
4. **GPIO15** là strapping (tắt log lúc boot) và **GPIO5/14** phát xung ngắn lúc boot. Không ảnh hưởng vì nSLEEP=0 trong lúc boot nên động cơ không chạy.
5. **Mức logic TX của WT901C**: đo bằng đồng hồ chân TX lúc rảnh. Nếu ~3,3 V thì nối thẳng; nếu ~5 V thì thêm cầu chia (ví dụ 1 kΩ / 2 kΩ) vào GPIO19.
6. Động cơ 12 V lấy thẳng từ pin 5S (18–21 V) → firmware giới hạn duty 0,57 (`PID_MAX_DUTY`). Nếu sau này cấp động cơ qua buck 12 V thì đặt 1,0 và tăng `PID_KFF`.
