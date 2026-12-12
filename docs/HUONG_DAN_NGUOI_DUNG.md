# HƯỚNG DẪN SỬ DỤNG ROBOT ATLAS C3

Cảm ơn bạn đã chọn robot Atlas C3. Tài liệu này dành cho người dùng **không cần biết về kỹ thuật**:
mọi thao tác đều làm trên **điện thoại hoặc máy tính bảng**, qua trình duyệt web. Bạn không cần cài
thêm phần mềm nào.

---

## 1. Robot làm được gì?

| Chức năng | Ý nghĩa |
|---|---|
| **Lái tay** | Điều khiển robot bằng cần lái ảo trên điện thoại, như xe điều khiển từ xa. Robot đi được tiến, lùi, **đi ngang** sang trái/phải và xoay tại chỗ. |
| **Vẽ bản đồ** | Bạn lái robot đi một vòng quanh phòng, robot tự vẽ bản đồ của căn phòng. |
| **Dẫn đường** | Bấm vào một điểm trên bản đồ, robot **tự đi** tới đó và tự tránh vật cản. |
| **Lộ trình** | Lưu sẵn một chuỗi điểm (ví dụ: cửa → bàn 1 → bàn 2 → về chỗ cũ). Robot tự đi lần lượt qua từng điểm, có thể lặp lại liên tục. |

---

## 2. An toàn – vui lòng đọc trước

- Dùng robot **trong nhà, trên sàn phẳng, khô ráo**. Không chạy gần cầu thang, mép bậc, nước.
- Robot có thể **không nhìn thấy** vật thấp hơn khoảng 15 cm (dây điện, chân ghế mảnh, đồ chơi nhỏ),
  kính trong suốt và gương. Hãy dọn đường đi trước khi cho robot tự chạy.
- **Luôn trông robot** khi nó đang tự đi. Không để trẻ nhỏ, vật nuôi đùa nghịch gần robot.
- Không đặt vật nặng lên robot, không che mắt quét lidar (tháp tròn nhỏ ở giữa nóc robot).
- **Dừng khẩn cấp:** bấm nút đỏ **DỪNG** trên màn hình (luôn ở góc trên). Nếu mất kết nối điện thoại,
  robot cũng **tự dừng sau chưa tới nửa giây** khi bạn đang lái tay. Trong trường hợp xấu nhất,
  **tắt công tắc nguồn của đế robot**.

---

## 3. Bật robot

1. Đặt robot trên sàn, chỗ thoáng.
2. **Bật công tắc nguồn của đế robot** (phần có bánh xe) trước.
3. **Bật máy tính trên robot** (nhấn nút nguồn).
4. Chờ khoảng **2 phút**. Robot tự khởi động hết, bạn không cần làm gì thêm.
   Tháp lidar trên nóc sẽ quay khi robot sẵn sàng.

> Nếu bật máy tính trước rồi mới bật đế, cũng không sao: vào web và bấm **Lái tay** (xem mục 5).

---

## 4. Kết nối điện thoại với robot

### Bước 1 – Kết nối Wi-Fi của robot

Robot phát ra một mạng Wi-Fi riêng:

| | |
|---|---|
| **Tên Wi-Fi** | `AtlasC3_01` |
| **Mật khẩu** | `12345678` |

Trên điện thoại: mở **Cài đặt → Wi-Fi**, chọn **AtlasC3_01**, nhập mật khẩu **12345678**.

> Điện thoại có thể báo *"Wi-Fi không có Internet"*. Đây là bình thường vì robot không dùng
> Internet. Hãy chọn **"Vẫn kết nối"** / **"Giữ kết nối"**. Nếu điện thoại tự nhảy sang Wi-Fi khác
> hoặc dùng 4G, hãy **tắt dữ liệu di động** trong lúc điều khiển robot.

### Bước 2 – Mở trang điều khiển

Mở trình duyệt (Chrome, Safari...) và gõ vào **thanh địa chỉ**:

```
http://192.168.5.100:8080
```

(Trên iPhone/iPad hoặc máy tính, có thể gõ cách dễ nhớ hơn: `http://atlasc3.local:8080`)

Trang **ATLAS C3** hiện ra là thành công.

> **Mẹo:** bấm *"Thêm vào màn hình chính"* (Add to Home screen) trong menu trình duyệt để lần sau
> chỉ cần chạm vào biểu tượng là vào được.

---

## 5. Làm quen với màn hình

Đây là màn hình thật trên điện thoại (robot đang ở chế độ **Dẫn đường**):

<p align="center"><img src="images/huong_dan/01_man_hinh_chinh.jpg" width="380" alt="Màn hình chính trên điện thoại"></p>

| Số | Thành phần | Dùng để |
|---|---|---|
| ① | **Các chế độ**: Lái tay · Vẽ bản đồ · Dẫn đường · Tắt | Chọn robot đang làm gì. Nút đang chọn có màu xanh ngọc. |
| ② | Nút đỏ **DỪNG** | Dừng robot ngay lập tức, bất cứ lúc nào. |
| ③ | **Đèn trạng thái** | Chấm xanh = tốt, đỏ/xám = có vấn đề (xem bảng dưới). |
| ④ | **Công cụ trên bản đồ**: ✋ Xem · 📍 Đặt vị trí · 🎯 Đặt đích · ➕ Điểm lộ trình | Chọn việc sẽ làm khi chạm vào bản đồ. 3 nút sau chỉ hiện ở chế độ Dẫn đường. |
| ⑤ | **Nút bản đồ**: ◎ đưa robot vào giữa · ⤢ xem toàn bộ bản đồ · ＋ ／ － phóng to, thu nhỏ | Xem bản đồ cho dễ. Cũng có thể kéo bằng 1 ngón, chụm/mở 2 ngón. |
| ⑥ | **Robot** (khung xanh ngọc, mũi tên chỉ đầu robot) | Vị trí hiện tại của robot. |
| ⑦ | **Các thẻ**: Điều khiển · Bản đồ · Lộ trình · Trạng thái · Cài đặt · Nhật ký | Mở các bảng chức năng, nằm **phía dưới bản đồ** (vuốt màn hình lên để xem). |

**Đèn trạng thái:**

| Đèn | Ý nghĩa khi xanh |
|---|---|
| Web | Điện thoại đang kết nối với robot |
| ESP32 | Bộ điều khiển bánh xe đang hoạt động |
| Lidar | Mắt quét đang hoạt động |
| Đã định vị | Robot biết mình đang ở đâu trên bản đồ (chỉ cần khi Dẫn đường) |

**Cách đọc bản đồ:**

- **Viền trắng** = tường, đồ vật cố định.
- **Vùng xám xanh** = chỗ trống, robot đi được.
- **Nền đen có lưới** = chỗ robot chưa khám phá.
- **Chấm đỏ** = những gì mắt quét (lidar) **đang nhìn thấy lúc này**. Khi robot đã định vị đúng,
  chấm đỏ nằm **trùng lên viền trắng**.

Trên **máy tính hoặc máy tính bảng nằm ngang**, các thẻ nằm bên phải bản đồ:

![Màn hình trên máy tính](images/huong_dan/00_tong_quan_may_tinh.jpg)

---

## 6. Lái tay

1. Bấm nút **Lái tay** ở trên cùng. Chờ vài giây đến khi đèn **ESP32** và **Lidar** xanh.
2. Mở thẻ **Điều khiển**:

   <p align="center"><img src="images/huong_dan/02_the_dieu_khien.jpg" width="380" alt="Thẻ Điều khiển"></p>

3. **Cần lái tròn:** kéo lên = tiến, kéo xuống = lùi, kéo sang trái/phải = **đi ngang**.
   Thả tay ra là robot dừng.
4. **Nút xoay ⟲ ⟳:** giữ để robot xoay tại chỗ.
5. **Thanh Tốc độ:** người mới nên để khoảng **30–50%**.

Trên máy tính có thể dùng bàn phím: **W/S** tiến/lùi, **A/D** đi ngang, **Q/E** xoay,
**phím cách (Space)** để dừng.

---

## 7. Vẽ bản đồ (làm 1 lần cho mỗi căn phòng)

Robot cần có bản đồ thì mới tự đi được. Mỗi nơi chỉ cần vẽ **một lần**.

1. Dọn bớt đồ vật hay di chuyển (ghế, thùng...) và mời người ra khỏi khu vực nếu được.
2. Bấm **Vẽ bản đồ** ở trên cùng. Chờ vài giây.
3. Mở thẻ **Điều khiển**, lái robot **chậm** (tốc độ 30–40%) đi dọc theo các bức tường,
   đi vào từng góc, từng lối đi. Bạn sẽ thấy bản đồ dần hiện ra trên màn hình.
   - Xoay chậm, không giật cục.
   - Nên cho robot **quay về chỗ xuất phát** ở cuối để bản đồ khép kín, đẹp hơn.
4. Khi bản đồ đã đầy đủ: mở thẻ **Bản đồ**, mục **Lưu bản đồ đang vẽ**, đặt tên
   (**không dấu, không khoảng trắng**, ví dụ `phongkhach`, `kho_1`) rồi bấm **Lưu**.
5. Thấy thông báo **"Đã lưu bản đồ..."** là xong.

> ⚠️ Nếu bấm sang chế độ khác **trước khi lưu**, bản đồ đang vẽ sẽ mất.

---

## 8. Dẫn đường – cho robot tự đi

### 8.1. Bật dẫn đường

1. Mở thẻ **Bản đồ**, trong danh sách **Các bản đồ**, bấm nút xanh **Dẫn đường** ở bản đồ của căn
   phòng robot đang đứng. Chờ khoảng **15–30 giây**.

   <p align="center"><img src="images/huong_dan/03_the_ban_do.jpg" width="380" alt="Thẻ Bản đồ"></p>

   Nhãn **mặc định** = bản đồ dùng thường xuyên; nhãn **đang dùng** = bản đồ robot đang chạy.

### 8.2. Cho robot biết nó đang đứng ở đâu (bắt buộc mỗi lần bật)

Màn hình sẽ nhắc: *"Robot chưa biết vị trí..."*.

1. Bấm công cụ **📍 Đặt vị trí**.
2. Trên bản đồ, **đặt ngón tay vào đúng chỗ robot đang đứng**, rồi **kéo** về phía **đầu robot
   đang hướng tới**, thả tay.
3. Kiểm tra: các **chấm đỏ** (lidar) phải **nằm trùng lên viền trắng** (tường) của bản đồ.
   - Trùng khớp → đèn **Đã định vị** xanh, sẵn sàng.
   - Lệch → làm lại bước 1–2 cho chính xác hơn. Lái tay nhích robot một chút cũng giúp robot
     tự khớp lại.

> Đừng gửi điểm đến khi chấm đỏ chưa khớp tường: robot có thể đi sai hướng.

### 8.3. Gửi điểm đến

1. Bấm **🎯 Đặt đích**.
2. Đặt ngón tay vào điểm muốn tới, kéo theo hướng muốn robot quay mặt khi tới nơi, thả tay.
3. Robot sẽ vẽ đường đi và tự chạy tới. Muốn hủy: bấm **Hủy mục tiêu** (thẻ Điều khiển) hoặc **DỪNG**.
4. Theo dõi ở thẻ **Điều khiển**, mục **Dẫn đường**: *Trạng thái*, *Chi tiết* và quãng đường
   *Còn lại*. Khi tới nơi sẽ hiện **Hoàn thành – Đã tới đích**.

---

## 9. Lộ trình – robot tự đi nhiều điểm

Cần đang ở chế độ **Dẫn đường** và robot đã **định vị** (mục 8).

**Tạo lộ trình:**

<p align="center"><img src="images/huong_dan/04_the_lo_trinh.jpg" width="380" alt="Thẻ Lộ trình"></p>

1. Mở thẻ **Lộ trình**, bấm **Lộ trình mới**, đặt tên (không dấu).
2. Thêm điểm bằng một trong hai cách:
   - Bấm **➕ Thêm trên bản đồ**, rồi chạm và kéo trên bản đồ (kéo để chọn hướng). Lặp lại cho mỗi điểm.
   - Hoặc lái tay robot tới chỗ cần, bấm **Thêm vị trí robot**.
3. Tuỳ chọn:
   - **Chạy lặp lại**: robot đi hết vòng rồi quay lại điểm đầu, chạy mãi đến khi bạn dừng.
   - **Dừng mỗi điểm … s**: số giây robot đứng chờ tại mỗi điểm.
4. Bấm **Lưu** (hoặc **Lưu & chạy** để chạy ngay).

**Chạy lại lộ trình đã lưu:** thẻ **Lộ trình** → bấm **Chạy** ở lộ trình muốn dùng.
**Dừng:** bấm **DỪNG** hoặc **Hủy mục tiêu**.

---

## 10. Quản lý bản đồ

Trong thẻ **Bản đồ**, mỗi bản đồ có các nút:

| Nút | Tác dụng |
|---|---|
| **Dẫn đường** | Bật chế độ tự đi với bản đồ này |
| **Mặc định** | Chọn làm bản đồ dùng thường xuyên |
| **Đổi tên** | Đổi tên bản đồ |
| **Xóa** | Xóa bản đồ **và toàn bộ lộ trình của nó** (không lấy lại được) |

Nếu bạn **chuyển robot sang nơi khác** hoặc **sắp xếp lại đồ đạc nhiều**, hãy vẽ bản đồ mới (mục 7).

---

## 11. Tắt robot

1. Trên web, bấm **Tắt** ở trên cùng, xác nhận. Tháp lidar ngừng quay.
2. **Tắt máy tính trên robot**: nhấn nút nguồn **một lần, nhả ra** và chờ máy tắt hẳn
   (khoảng 30 giây). **Không giữ nút nguồn** để tắt cưỡng bức trừ khi máy bị treo.
3. **Tắt công tắc nguồn của đế robot.**

---

## 12. Gặp sự cố thì làm gì?

| Hiện tượng | Cách xử lý |
|---|---|
| Không thấy Wi-Fi **AtlasC3_01** | Chờ thêm 1–2 phút sau khi bật. Kiểm tra robot đã bật nguồn. Đứng gần robot hơn. |
| Gõ địa chỉ nhưng trang không mở | Kiểm tra điện thoại **đang kết nối AtlasC3_01** (không phải Wi-Fi khác), **tắt 4G**, gõ đúng `http://192.168.5.100:8080` (có `:8080`). Chờ thêm 1 phút rồi tải lại trang. |
| Thông báo **"Mất kết nối tới robot"** | Điện thoại bị rớt Wi-Fi. Kết nối lại AtlasC3_01 và tải lại trang. |
| Đèn **ESP32** đỏ, robot không chạy | Kiểm tra **công tắc nguồn đế** đã bật, pin còn. Vào thẻ **Trạng thái** → **Khởi động lại đế + lidar** (nút ở cuối thẻ, xem ảnh dưới). |
| Đèn **Lidar** đỏ, tháp không quay | Vào thẻ **Trạng thái** → **Khởi động lại đế + lidar**. |
| Robot chỉ quay vòng / đi sai hướng khi tự đi | Bấm **DỪNG**, làm lại **📍 Đặt vị trí** (mục 8.2) cho chấm đỏ khớp tường. |
| Robot dừng giữa đường, báo không tới được đích | Đường bị chặn hoặc điểm đến quá sát tường/vật. Dọn đường hoặc chọn điểm đến thoáng hơn. |
| Robot chạy yếu, giật | Sạc pin đế robot. |
| Mọi cách đều không được | Tắt hết (mục 11), chờ 10 giây, bật lại (mục 3). Phần lớn lỗi sẽ hết. |

**Thẻ Trạng thái** – khi robot chạy bình thường, mục *Tiến trình* hiện chữ xanh **chạy**, mục *Hệ thống*
hiện `/dev/esp32: có` và `/dev/ydlidar: có`. Nếu gọi hỗ trợ, hãy chụp màn hình thẻ này gửi kèm.

<p align="center"><img src="images/huong_dan/05_the_trang_thai.jpg" width="380" alt="Thẻ Trạng thái"></p>

> **Không đổi các thông số trong thẻ Cài đặt** nếu không được hướng dẫn. Nếu lỡ đổi và robot chạy lạ,
> vào **Cài đặt** → **Về mặc định** → **Lưu cài đặt**.

---

## 13. Bảo quản và sạc

- Sạc pin đế robot khi robot chạy yếu hoặc sau mỗi ngày sử dụng; sạc máy tính trên robot như laptop
  bình thường. Rút sạc khi đã đầy, không sạc qua đêm ở nơi không có người.
- Lau nhẹ **mắt lidar** (tháp quay trên nóc) bằng khăn mềm khô khi bám bụi.
- Thỉnh thoảng gỡ tóc, sợi vải quấn vào **bánh xe**.
- Không để robot ngoài nắng, nơi ẩm ướt; không để nước dính vào robot.
- **Không rút hay cắm lại các dây cáp USB** bên trong robot: các cổng đã được gán cố định,
  cắm nhầm cổng robot sẽ không chạy.
- Robot **không cần Internet** và đã **tắt tự cập nhật** để luôn chạy ổn định. Không cần cập nhật
  phần mềm.

---

## 14. Thông tin nhanh (cắt ra dán lên robot)

```
┌─────────────────────────────────────┐
│           ROBOT ATLAS C3            │
│  Wi-Fi:     AtlasC3_01              │
│  Mật khẩu:  12345678                │
│  Trang web: http://192.168.5.100:8080│
│                                     │
│  Bật:  đế robot → máy tính → chờ 2'  │
│  Tắt:  nút Tắt trên web → máy tính  │
│        → đế robot                   │
│  Khẩn cấp: nút DỪNG / tắt nguồn đế  │
└─────────────────────────────────────┘
```

**Hỗ trợ kỹ thuật:** ______________________ (người bán điền số điện thoại / Zalo)
