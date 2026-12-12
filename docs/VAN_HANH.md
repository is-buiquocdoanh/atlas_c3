# Hướng dẫn vận hành robot ATLAS C3

Dành cho người dùng robot hằng ngày. Mọi thao tác đều làm trên trình duyệt, không cần gõ lệnh.

## 1. An toàn trước khi chạy

- Nút **DỪNG** màu đỏ ở góc phải trên (hoặc phím **Space**) dừng robot ngay lập tức và hủy mọi mục tiêu đang chạy.
- Robot tự dừng trong khoảng 0,35 giây nếu bạn thả cần lái, đóng tab hoặc mất Wi-Fi.
- Khi chạy dẫn đường hoặc lộ trình lần đầu ở chỗ mới: đứng gần robot và để tay sẵn trên nút DỪNG.
- Trước khi gửi đích, luôn kiểm tra **chấm đỏ (tia lidar) trùng với tường trên bản đồ**. Nếu không trùng, robot đang hiểu sai vị trí của nó.
- Web không có mật khẩu. Ai cùng mạng LAN cũng điều khiển được robot, nên chỉ dùng trong mạng tin cậy.

## 2. Bật và tắt

| Việc | Cách làm |
|---|---|
| Bật | Bật nguồn đế (ESP32, động cơ), rồi bật máy tính robot. Khoảng 1 phút sau web sẵn sàng và tự bật chế độ **Lái tay**. |
| Mở web | Trên máy tính hoặc điện thoại cùng mạng: **http://192.168.5.100:8080** (thay bằng IP của robot nếu khác) |
| Tắt động cơ | Bấm **Tắt** trên thanh chế độ. Đế và lidar dừng, web vẫn chạy. |
| Tắt hẳn | Bấm **Tắt**, sau đó tắt máy tính robot như bình thường, rồi tắt nguồn đế. |

Không đổi chỗ hai dây USB (ESP32 và lidar). Hệ thống nhận ra từng thiết bị theo cổng cắm.

Web tự chạy khi bật máy, không cần đăng nhập. Chi tiết, cách kiểm tra và cách tắt tự chạy: [TU_KHOI_DONG.md](TU_KHOI_DONG.md).

## 3. Màn hình web

```
┌────────────────────────────────────────────────────────────────────────┐
│ ATLAS C3 [Lái tay|Vẽ bản đồ|Dẫn đường|Tắt]   ●Web ●ESP32 ●Lidar  [DỪNG] │
├───────────────────────────────────────────────┬────────────────────────┤
│ [✋Xem][📍Đặt vị trí][🎯Đặt đích][➕Điểm]   ◎ │ Điều khiển | Bản đồ |   │
│                                           ⤢ │ Lộ trình | Trạng thái | │
│            BẢN ĐỒ                         ＋ │ Cài đặt | Nhật ký       │
│   (tường trắng, tia lidar đỏ, robot xanh, －  │                        │
│    đường đi xanh dương, lộ trình vàng)      │   nội dung từng tab     │
│                                             │                        │
│ x 1.20  y -0.35 m                           │                        │
└───────────────────────────────────────────────┴────────────────────────┘
```

- **Chấm trạng thái** (Web, ESP32, Lidar, Định vị): xanh là tốt, vàng là đang chờ, đỏ là lỗi.
- **Bản đồ:** kéo để di chuyển, cuộn chuột hoặc chụm 2 ngón để phóng to. ◎ là bám theo robot, ⤢ là xem toàn bộ bản đồ.
- Trên điện thoại, bảng điều khiển nằm phía dưới bản đồ.

## 4. Lái tay

1. Chọn chế độ **Lái tay** (hoặc dùng được luôn ở chế độ Vẽ bản đồ và Dẫn đường).
2. Tab **Điều khiển**:
   - Kéo cần tròn: lên là tiến, xuống là lùi, trái/phải là **đi ngang** (bánh mecanum).
   - Giữ ⟲ / ⟳ để xoay tại chỗ.
   - Thanh **Tốc độ** chỉnh từ 10 % đến 100 % của tốc độ tối đa (đặt trong Cài đặt).
3. Bàn phím: **W/S** tiến lùi, **A/D** đi ngang, **Q/E** xoay, **Space** dừng.

Nếu robot đang tự chạy theo dẫn đường mà bạn lái tay, mục tiêu dẫn đường sẽ bị hủy.

## 5. Vẽ bản đồ

1. Chọn chế độ **Vẽ bản đồ**. Đợi khoảng 10 giây đến khi bản đồ bắt đầu hiện.
2. Lái **chậm** (tốc độ 30–50 %) dọc theo tường và quanh các phòng. Xoay chậm.
3. Đi hết khu vực, rồi **quay về đúng chỗ xuất phát** để bản đồ tự khớp vòng.
4. Tab **Bản đồ**, mục "Lưu bản đồ đang vẽ": nhập tên (chữ không dấu, số, `_`, `-`), rồi bấm **Lưu**.

Rời chế độ Vẽ bản đồ mà chưa lưu thì bản đồ đang vẽ sẽ mất (web sẽ hỏi lại trước khi rời).

Mẹo để bản đồ đẹp:
- Tránh để người đi lại trước lidar.
- Gương và kính lidar nhìn không chính xác, nên đi gần những chỗ đó chậm hơn.
- Nếu bản đồ bị "nhòe" hoặc tường bị nhân đôi, vẽ lại và lái chậm hơn.

## 6. Dẫn đường (robot tự đi)

1. Tab **Bản đồ**: bấm **Dẫn đường** ở bản đồ muốn dùng. Hoặc bấm chế độ **Dẫn đường** để dùng bản đồ mặc định.
2. Đợi khoảng 20 giây. Thanh vàng "Robot chưa biết vị trí" sẽ hiện.
3. **Đặt vị trí ban đầu:** chọn **📍 Đặt vị trí**, bấm vào chỗ robot đang đứng trên bản đồ, **giữ và kéo** theo hướng đầu robot, rồi thả.
4. Kiểm tra chấm đỏ trùng tường. Nếu lệch nhiều, đặt lại. Lái tay một đoạn ngắn cũng giúp robot tự chỉnh vị trí chính xác hơn.
5. **Gửi đích:** chọn **🎯 Đặt đích**, bấm vào điểm đến, kéo để chọn hướng robot khi tới nơi, rồi thả. Đường đi màu xanh dương sẽ hiện.
6. Thẻ **Dẫn đường** ở tab Điều khiển cho biết trạng thái và quãng đường còn lại. Bấm **Hủy mục tiêu** để dừng.

Robot tự né vật cản mới xuất hiện (người, ghế…) trong tầm lidar. Nếu bị kẹt, robot thử xoay hoặc lùi; không được thì báo **Thất bại**.

## 7. Lộ trình (đi tuần qua nhiều điểm)

Lộ trình gắn với từng bản đồ và dùng ở chế độ **Dẫn đường** (robot phải đã định vị).

**Tạo lộ trình:**
1. Tab **Lộ trình**, bấm **Lộ trình mới**. Công cụ ➕ sẽ tự được chọn.
2. Trên bản đồ, lần lượt **bấm và kéo** tại từng điểm (kéo để chọn hướng). Các điểm được đánh số 1, 2, 3…
   - Hoặc lái robot tới chỗ cần, rồi bấm **Thêm vị trí robot**.
3. Sắp xếp bằng ↑ ↓, xóa bằng ✕.
4. Tùy chọn:
   - **Chạy lặp lại**: đi hết rồi quay lại điểm 1, chạy mãi cho tới khi bấm Hủy hoặc DỪNG.
   - **Dừng mỗi điểm**: số giây robot đứng lại ở mỗi điểm.
5. Nhập tên, rồi bấm **Lưu** (hoặc **Lưu & chạy**).

**Chạy lộ trình:** ở danh sách lộ trình, bấm **Chạy**. Điểm đang tới được tô xanh lá. Điểm nào không tới được sẽ bị bỏ qua và được báo khi xong.

## 8. Quản lý bản đồ

Tab **Bản đồ** liệt kê mọi bản đồ, kèm ảnh xem trước, kích thước và số lộ trình.
- **Dẫn đường**: bật chế độ dẫn đường với bản đồ này.
- **Mặc định**: bản đồ dùng khi bấm nút chế độ Dẫn đường.
- **Đổi tên** / **Xóa**: xóa bản đồ thì xóa luôn các lộ trình của nó. Không xóa hoặc đổi tên được bản đồ đang dùng.

## 9. Cài đặt

| Nhóm | Thông số | Khi nào có hiệu lực |
|---|---|---|
| Lái tay | Tốc độ tối đa, tốc độ xoay tối đa | Ngay |
| Dẫn đường | Tốc độ tiến, đi ngang, xoay | Ngay (nếu đang dẫn đường) |
| Dẫn đường | Vùng đệm quanh vật cản, sai số vị trí/hướng đích | Khi bật lại chế độ Dẫn đường |
| Robot | Bán kính bánh, lx+ly, cổng ESP32, cổng lidar | Sau khi bấm **Khởi động lại đế + lidar** (tab Trạng thái) |
| Hệ thống | Bản đồ mặc định, tự bật đế khi khởi động | Ngay / lần khởi động sau |
| Hệ thống | Tự đặt vị trí cuối khi dẫn đường | Lần bật Dẫn đường sau |

- **Vùng đệm quanh vật cản** lớn thì robot đi xa tường hơn nhưng khó qua chỗ hẹp. Mặc định 0,35 m.
- **Bán kính bánh** và **lx+ly** đã được hiệu chỉnh (0,0331 và 0,2765). Chỉ sửa khi thay bánh hoặc đổi khung.
- **Tự đặt vị trí cuối** mặc định **tắt**. Chỉ bật nếu robot không bao giờ bị khiêng đi khi tắt. Nếu robot bị dời mà tính năng này bật, robot sẽ tin vào vị trí cũ (sai).

## 10. Trạng thái và Nhật ký

- **Trạng thái:** vị trí, vận tốc, tốc độ 4 bánh, IMU, tần số dữ liệu, CPU, RAM, nhiệt độ. Giá trị bình thường:
  - `/joint_states`, IMU, EKF khoảng **50 Hz**
  - `/scan` khoảng **10–11 Hz**
- **Nhật ký:** log của đế + lidar và của SLAM/Nav2. Xem khi có lỗi, hoặc gửi cho người kỹ thuật.

## 11. Xử lý sự cố

| Hiện tượng | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| Không mở được web | Sai IP, khác mạng, máy chưa khởi động xong | Đợi 1–2 phút; kiểm tra IP robot; dùng cùng Wi-Fi |
| Chấm **Web** đỏ "Mất kết nối" | Wi-Fi chập chờn | Web tự kết nối lại; robot đã tự dừng |
| Chấm **ESP32** đỏ "không thấy cổng" | Tuột dây USB ESP32 | Cắm lại **đúng cổng cũ**, bấm **Khởi động lại đế + lidar** |
| Chấm **ESP32** vàng, 0 Hz | Chưa bật nguồn đế, ESP32 treo | Bật nguồn đế, nhấn reset ESP32, rồi bấm Khởi động lại đế |
| Chấm **Lidar** vàng/đỏ | Tuột dây lidar, lidar không quay | Cắm lại đúng cổng, bấm Khởi động lại đế |
| Báo "Hết thời gian chờ /joint_states" | ESP32 không gửi dữ liệu | Như dòng ESP32 ở trên; xem tab Nhật ký |
| Báo "web tự khởi động lại" | Web mất dữ liệu dù đế vẫn chạy | Đợi khoảng 30 giây, tải lại trang (F5) |
| Bản đồ trôi hoặc xé khi vẽ | Lái/xoay quá nhanh | Giảm tốc độ xuống 30 %, vẽ lại |
| Robot đi sai chỗ khi dẫn đường | Vị trí ban đầu sai | Bấm DỪNG, đặt lại vị trí sao cho chấm đỏ trùng tường |
| Dẫn đường "Thất bại" | Đích nằm trong vật cản hoặc chỗ quá hẹp | Chọn đích thoáng hơn; giảm vùng đệm vật cản |
| Robot không đi qua cửa hẹp | Vùng đệm quá lớn | Giảm "Vùng đệm quanh vật cản" (ví dụ 0,28 m), bật lại Dẫn đường |

Nếu vẫn không được: bấm **Tắt**, đợi 5 giây, rồi bấm **Lái tay**. Nếu vẫn lỗi, khởi động lại máy tính robot.

## 12. Bảo trì

- **Sao lưu:** toàn bộ bản đồ, lộ trình và cài đặt nằm trong thư mục `~/atlas_data` trên máy robot. Chép thư mục này ra ngoài định kỳ.
- **Cập nhật Ubuntu:** đã **tắt cập nhật tự động**, vì Ubuntu từng tự thay thư viện hệ thống lúc robot đang chạy và làm web mất dữ liệu. Thỉnh thoảng (ví dụ mỗi tháng) cập nhật bằng tay khi robot không chạy:
  ```bash
  sudo systemctl stop atlas-web
  sudo apt update && sudo apt upgrade
  sudo reboot
  ```
- **Pin và cơ khí:** kiểm tra ốc bánh mecanum và con lăn. Con lăn mòn làm robot đi lệch, khi đó cần hiệu chỉnh lại odometry (xem `BRINGUP.md`, mục 6).

Tài liệu kỹ thuật cho người phát triển: [WEB.md](WEB.md) (kiến trúc web, API, dịch vụ), [BRINGUP.md](BRINGUP.md) (lắp ráp, hiệu chỉnh), [ODOMETRY.md](ODOMETRY.md), [PROTOCOL.md](PROTOCOL.md), [PINOUT.md](PINOUT.md).
