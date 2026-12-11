#!/usr/bin/env python3
"""odom_floor_test.py - Hieu chinh odometry tren SAN (robot chay that).

Chay sau khi da launch bringup. Can khoang trong phia truoc >= quang duong test.

  # 1) Chay thang: robot di toi --dist m roi dung. Do quang duong that bang thuoc,
  #    nhap vao -> script tinh wheels_radius moi.
  python3 tools/odom_floor_test.py straight --dist 1.0 --speed 0.15

  # 2) Xoay tai cho --turns vong. So goc odom banh voi goc tich phan tu gyro IMU
  #    -> tinh lx+ly moi (sum_of_robot_center_projection_on_X_Y_axis).
  python3 tools/odom_floor_test.py rotate --turns 2 --wz 0.6

  # 3) Di ngang: do quang duong that -> uoc luong he so truot ngang.
  python3 tools/odom_floor_test.py strafe --dist 0.5 --speed 0.1

Ctrl+C bat ky luc nao -> gui lenh dung.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

R0 = 0.0331  # wheels_radius hien tai trong controllers.yaml
K0 = 0.2765  # lx + ly hien tai


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Floor(Node):
    def __init__(self):
        super().__init__("odom_floor_test")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.odom = None
        self.filt = None
        self.imu_t = None
        self.gyro_yaw = 0.0          # tich phan gyro z
        self.imu_yaw = None          # yaw tuyet doi cua WT901C (co tu ke)
        self.odom_yaw_acc = 0.0      # tich luy goc odom (khong bi cat 2*pi)
        self.filt_yaw_acc = 0.0
        self._last_odom_yaw = None
        self._last_filt_yaw = None
        self.create_subscription(Odometry, "/mecanum_drive_controller/odometry", self.on_odom, 50)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_filt, 50)
        self.create_subscription(Imu, "/imu_sensor_broadcaster/imu", self.on_imu, 50)

    def on_odom(self, m):
        self.odom = m
        y = yaw_of(m.pose.pose.orientation)
        if self._last_odom_yaw is not None:
            self.odom_yaw_acc += wrap(y - self._last_odom_yaw)
        self._last_odom_yaw = y

    def on_filt(self, m):
        self.filt = m
        y = yaw_of(m.pose.pose.orientation)
        if self._last_filt_yaw is not None:
            self.filt_yaw_acc += wrap(y - self._last_filt_yaw)
        self._last_filt_yaw = y

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None and 0 < t - self.imu_t < 0.2:
            self.gyro_yaw += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t
        self.imu_yaw = yaw_of(m.orientation)

    def spin_for(self, dt):
        t_end = time.time() + dt
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def stop(self):
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)

    def run(self, vx, vy, wz, done, timeout):
        """Gui cmd_vel 20 Hz (co ramp 0.5 s) den khi done() tra True."""
        t0 = time.time()
        next_pub = t0
        while not done():
            if time.time() - t0 > timeout:
                print("!! Het thoi gian, dung.")
                break
            if time.time() >= next_pub:
                s = min(1.0, (time.time() - t0) / 0.5)
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = vx * s, vy * s, wz * s
                self.pub.publish(msg)
                next_pub += 0.05
            rclpy.spin_once(self, timeout_sec=0.005)
        self.stop()
        self.spin_for(1.0)  # cho dung han, odom cap nhat xong


def odom_disp(o0, o1):
    """Dich chuyen (tien, ngang) trong khung robot luc bat dau."""
    p0, p1 = o0.pose.pose.position, o1.pose.pose.position
    th0 = yaw_of(o0.pose.pose.orientation)
    dx, dy = p1.x - p0.x, p1.y - p0.y
    return math.cos(th0) * dx + math.sin(th0) * dy, -math.sin(th0) * dx + math.cos(th0) * dy


def ask_float(prompt):
    while True:
        try:
            s = input(prompt).strip()
        except EOFError:
            print("(khong co stdin, bo qua)")
            return None
        if not s:
            return None
        try:
            return float(s.replace(",", "."))
        except ValueError:
            print("Nhap so (m), hoac Enter de bo qua.")


def linear_test(n, a, axis):
    o0 = n.odom
    i = 0 if axis == "x" else 1
    speed = abs(a.speed) * (1 if a.dist > 0 else -1)
    vx, vy = (speed, 0.0) if axis == "x" else (0.0, speed)
    g0 = n.gyro_yaw
    n.run(vx, vy, 0.0, lambda: abs(odom_disp(o0, n.odom)[i]) >= abs(a.dist), abs(a.dist / a.speed) * 3 + 5)
    fx, fy = odom_disp(o0, n.odom)
    d_odom = (fx, fy)[i]
    print(f"\nOdom banh: tien {fx:+.3f} m, ngang {fy:+.3f} m")
    print(f"Lech huong (gyro): {math.degrees(n.gyro_yaw - g0):+.1f} deg")
    real = ask_float("Quang duong THAT do bang thuoc (m, Enter = bo qua): ")
    if real:
        ratio = abs(real) / abs(d_odom)
        print(f"Thuc/odom = {ratio:.4f}  (sai so odom {(1 / ratio - 1) * 100:+.1f} %)")
        if axis == "x":
            print(f"=> wheels_radius moi = {R0 * ratio:.5f}  (hien tai {R0})")
            print("   Sua o 3 cho: controllers.yaml, mecanum.urdf.xacro, tools/base_cli.py")
        else:
            print("=> Di ngang: ty le nay phan anh truot con lan (khong sua R theo bai nay).")
            print("   Neu < 0.9 thi tang covariance vy trong odometry hoac nhan he so trong EKF.")


def rotate_test(n, a):
    target = 2 * math.pi * a.turns * (1 if a.wz > 0 else -1)
    od0, g0, f0 = n.odom_yaw_acc, n.gyro_yaw, n.filt_yaw_acc
    o0 = n.odom
    n.run(0.0, 0.0, a.wz, lambda: abs(n.gyro_yaw - g0) >= abs(target), abs(target / a.wz) * 3 + 5)
    d_odom, d_gyro, d_filt = n.odom_yaw_acc - od0, n.gyro_yaw - g0, n.filt_yaw_acc - f0
    fx, fy = odom_disp(o0, n.odom)
    print(f"\nGoc gyro IMU (tich phan): {math.degrees(d_gyro):+8.1f} deg")
    print(f"Goc odom banh           : {math.degrees(d_odom):+8.1f} deg")
    print(f"Goc /odometry/filtered  : {math.degrees(d_filt):+8.1f} deg")
    print(f"Troi vi tri khi xoay (odom): {math.hypot(fx, fy) * 100:.1f} cm")
    if abs(d_odom) < 1e-3:
        print("Odom khong xoay?!")
        return
    ratio = d_odom / d_gyro
    print(f"Odom/gyro = {ratio:.4f}  (odom {'du' if ratio > 1 else 'thieu'} {abs(ratio - 1) * 100:.1f} %)")
    if ratio < 0:
        print("!! Odom va gyro NGUOC CHIEU: kiem tra huong lap IMU / dau truc z.")
        return
    print(f"=> lx+ly moi = {K0 * ratio:.4f}  (hien tai {K0}); dung khi gyro dang tin (kiem tra bang"
          " cach danh dau vach tren san: robot phai ve dung huong ban dau).")


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="mode", required=True)
    s = sp.add_parser("straight")
    s.add_argument("--dist", type=float, default=1.0)
    s.add_argument("--speed", type=float, default=0.15)
    s = sp.add_parser("strafe")
    s.add_argument("--dist", type=float, default=0.5)
    s.add_argument("--speed", type=float, default=0.1)
    s = sp.add_parser("rotate")
    s.add_argument("--turns", type=float, default=2.0)
    s.add_argument("--wz", type=float, default=0.6)
    a = ap.parse_args()

    rclpy.init()
    n = Floor()
    t_end = time.time() + 10
    while (n.odom is None or n.imu_t is None) and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.odom is None or n.imu_t is None:
        print("Khong nhan duoc odometry hoac IMU. Bringup da chay chua?")
        return 1
    n.spin_for(0.5)
    try:
        if a.mode == "straight":
            linear_test(n, a, "x")
        elif a.mode == "strafe":
            linear_test(n, a, "y")
        else:
            rotate_test(n, a)
    except KeyboardInterrupt:
        print("\nDung.")
    finally:
        n.stop()
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
