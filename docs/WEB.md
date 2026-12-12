# Web điều khiển (c3_web): tài liệu kỹ thuật

Dành cho người phát triển. Hướng dẫn cho người dùng nằm ở [VAN_HANH.md](VAN_HANH.md).

## Kiến trúc

```
Trình duyệt (HTML/JS thuần, canvas)
   │  HTTP REST  /api/...      lệnh: chế độ, đích, lộ trình, bản đồ, cài đặt
   │  WebSocket  /ws           đẩy dữ liệu: state 10 Hz, scan 5 Hz, plan, map, status 1 Hz
   │                           nhận: lệnh lái tay {"t":"cmd",vx,vy,wz} ~10 Hz
   ▼
c3_web/server.py  (aiohttp, asyncio, luồng chính)
   ├── store.py      ~/atlas_data: settings, maps, routes, file cấu hình sinh ra
   ├── procman.py    bật/tắt `ros2 launch` (mỗi cái là 1 process group, tắt bằng SIGINT → SIGTERM → SIGKILL)
   └── ros_bridge.py node rclpy "atlas_web" (MultiThreadedExecutor, luồng riêng)
          pub  /cmd_vel, /initialpose
          sub  /map /scan /plan /odometry/filtered /joint_states /imu_sensor_broadcaster/imu, TF
          act  navigate_to_pose, follow_waypoints
          srv  <node>/set_parameters (đổi tốc độ Nav2 khi đang chạy)
```

Chế độ và các launch do web quản lý:

| Chế độ | Tiến trình `robot` | Tiến trình `stack` |
|---|---|---|
| off | – | – |
| manual | `robot.launch.py` (bringup + lidar) | – |
| mapping | như trên | `slam.launch.py` |
| navigation | như trên | `nav2.launch.py map:=… params_file:=…` |

Khi đổi chế độ, web hủy goal, tắt `stack`, xóa bộ đệm TF, rồi bật cái mới. Đế chỉ khởi động lại khi bấm "Khởi động lại đế + lidar" hoặc khi chuyển sang off.

Các launch trong `c3_bringup` vẫn chạy tay được: `mapping.launch.py` và `navigation.launch.py` là ghép của `robot` + `slam`/`nav2`.

## Cơ chế an toàn

- **Deadman lái tay:** server chỉ phát `/cmd_vel` khi lệnh từ web mới hơn 0,35 s. Quá hạn thì gửi một lệnh 0 rồi im lặng, để không đè lệnh của Nav2. Trình duyệt gửi lệnh 0 ngay khi thả tay, khi mất focus hoặc khi ẩn tab.
- **DỪNG:** hủy mọi goal và phát vận tốc 0 trong 1 s.
- **Định vị:** chỉ tính là đã định vị khi TF `map→odom` **mới hơn 1,5 s**. AMCL và slam_toolbox phát lại TF này liên tục; TF cũ còn trong bộ đệm (ví dụ của SLAM sau khi đổi sang Nav2) không được tính. `/api/goal` và chạy lộ trình bị từ chối nếu chưa định vị.
  - Đã từng xảy ra: thiếu kiểm tra này khiến robot nhận đích khi chưa định vị và tự chạy khoảng 0,5 m.
- **Tự đặt vị trí cuối** (`system.auto_initial_pose`): mặc định tắt. Khi bật, web lưu vị trí 2 s/lần lúc đã định vị, và khi bật dẫn đường cùng bản đồ thì gửi lại `/initialpose`.
- **Watchdog DDS:** nếu đế đã chạy hơn 30 s, đồ thị ROS có publisher `/joint_states`, mà web 10 s không nhận được gì, web tắt gọn các launch và thoát với mã 3, để systemd khởi động lại (DDS participant mới).
  - Lỗi này từng xảy ra trong lúc `unattended-upgrades` nâng cấp thư viện hệ thống; nay đã tắt cập nhật tự động.
  - Nếu không có publisher thì đó là lỗi phần cứng: web báo lỗi, không tự khởi động lại.

## Dữ liệu (`~/atlas_data`, đổi bằng biến `ATLAS_DATA`)

```
settings.json               cai dat (gop voi DEFAULT_SETTINGS trong store.py, kiem tra gioi han LIMITS)
maps/<ten>.yaml|.pgm        ban do; lan dau chay chep tu c3_bringup/maps
routes/<ban_do>/<ten>.json  {"waypoints":[{x,y,yaw}], "loop": bool, "pause_s": so}
last_pose.json              vi tri cuoi (chi dung khi auto_initial_pose bat)
generated/controllers.yaml  ban sao controllers.yaml voi wheels_radius, lx+ly tu cai dat
generated/nav2_params.yaml  ban sao nav2_params.yaml voi toc do, vung dem, sai so dich tu cai dat
```

Bản đồ được lưu bằng `map_saver_cli --free 0.196 --occ 0.65`. Với `free_thresh` mặc định 0,25, ô "chưa biết" (205) bị đọc lại thành "trống".

## REST API

Mọi phản hồi có dạng `{"ok": true, ...}` hoặc `{"ok": false, "error": "..."}` (HTTP 400).

| Phương thức | Đường dẫn | Thân / ghi chú |
|---|---|---|
| GET | `/api/settings` | `settings`, `defaults`, `limits` |
| POST | `/api/settings` | Một phần settings; trả `notes` (cái nào đã/chưa áp dụng) |
| POST | `/api/mode` | `{"mode": "off\|manual\|mapping\|navigation", "map": "ten"}`; chạy nền, theo dõi qua `state.busy` |
| POST | `/api/robot/restart` | Khởi động lại đế + lidar, giữ chế độ |
| POST | `/api/initialpose` | `{"x","y","yaw"}` (khung map) |
| POST | `/api/goal` | `{"x","y","yaw"}`; cần đã định vị |
| POST | `/api/cancel`, `/api/estop` | |
| GET | `/api/maps` | Danh sách, `default`, `current` |
| GET | `/api/maps/{ten}/image.png` | Ảnh xem trước |
| POST | `/api/maps/save` | `{"name", "overwrite"}`; chỉ ở mapping |
| POST | `/api/maps/{ten}/rename` | `{"new"}` |
| POST | `/api/maps/{ten}/default` | |
| DELETE | `/api/maps/{ten}` | Xóa cả lộ trình |
| GET | `/api/routes/{map}` | Danh sách lộ trình |
| GET / PUT / DELETE | `/api/routes/{map}/{ten}` | PUT: `{"waypoints","loop","pause_s"}` |
| POST | `/api/routes/{map}/{ten}/run` | Cần chế độ navigation với đúng map và đã định vị |
| GET | `/api/logs?proc=robot\|stack&n=200` | Log của launch |

## WebSocket `/ws`

Server gửi:

| `t` | Tần số | Nội dung |
|---|---|---|
| `state` | 10 Hz | `mode, busy, mode_msg, map, frame, pose[x,y,yaw], localized, nav{status,kind,detail,target,route,waypoint,total,distance,loop_count}, twist, procs, teleop` |
| `scan` | 5 Hz | `frame, pts[x0,y0,x1,y1,…]` (đã chuyển sang khung map/odom, tối đa 360 điểm) |
| `plan` | Khi đổi | `pts[…]` |
| `map` | Khi đổi (kiểm tra 1 Hz) | `w, h, res, ox, oy, png` (base64 RGBA: chưa biết thì trong suốt) |
| `map_clear` | Khi đổi chế độ | |
| `status` | 1 Hz | `rates, wheels, odom_twist, imu, sys, devices, procs` |
| `toast` | Khi có lỗi | `level, text` |

Client gửi: `{"t":"cmd","vx":…, "vy":…, "wz":…}` (server giới hạn theo `teleop.max_*`).

## Dịch vụ systemd

File `src/c3_web/systemd/atlas-web.service`, cài vào `/etc/systemd/system/`:
- `User=atlasc3`
- `Environment=ROS_DOMAIN_ID=76` (phải trùng `~/.bashrc`, nếu không RViz/CLI không thấy robot)
- `ExecStart` chạy thẳng file `server` (không qua `ros2 run`)
- `KillSignal=SIGINT`, `KillMode=mixed`: chỉ web nhận SIGINT, web tự tắt các launch con
- `Restart=on-failure`

```bash
sudo cp ~/atlas_c3/src/c3_web/systemd/atlas-web.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now atlas-web
journalctl -u atlas-web -f
```

## Phát triển

```bash
cd ~/atlas_c3 && colcon build --symlink-install --packages-select c3_web c3_bringup
sudo systemctl restart atlas-web          # nap lai code Python
```

- Sửa file trong `web/` (HTML/CSS/JS): chỉ cần tải lại trang, vì `--symlink-install` và route static đi theo symlink. File mới thêm vào thì phải `colcon build`.
- Chạy server tay để xem log trực tiếp: `sudo systemctl stop atlas-web && ros2 run c3_web server`.
- Đừng chạy `ros2 launch c3_bringup …` khi web đang bật đế, vì hai bên sẽ tranh cổng ESP32/lidar.
- Phụ thuộc lấy từ apt: `python3-aiohttp` (3.8), `python3-numpy`, `python3-pil`, `python3-psutil`, `python3-yaml`. Không dùng CDN, nên robot không cần internet.

## Giới hạn hiện tại

- Không có đăng nhập hay HTTPS: chỉ dùng trong LAN tin cậy.
- Chưa hiển thị costmap trên web (xem bằng RViz: `src/c3_bringup/rviz/navigation.rviz`).
- Chưa "vẽ tiếp" bản đồ cũ (slam_toolbox localization / continue mapping).
- Bộ điều khiển Nav2 là DWB holonomic. MPPI không chạy được vì CPU i5-3210M không có AVX2/FMA (controller_server chết với SIGILL).
